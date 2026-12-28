#pragma once
#include "core.h"

namespace rider::trajectory {
// Each orientation stencil spans three consecutive poses. Only the
// parameters that rotate that link couple across the two-knot band.
constexpr int capacity=(maxTime+1)*maxParams;
constexpr int maxJoints=sizeof(tracks[0].joints.data)/sizeof(Param*);
// Eight independent f64x2 accumulators per column update. Unaligned
// groups can straddle the last nonzero, so pad each factor column.
constexpr int lanes=16;
using Block=double __attribute__((vector_size(lanes*sizeof(double))));
static Block load(const double* p) {
    Block v;
    __builtin_memcpy(&v,p,sizeof(v));
    return v;
}
static int n,count,dt,slideStart,span,stride;
static bool coupled;
static double strike,rateScale,accelerationScale;
static double *matrix,*band;
static double rhs[capacity],low[capacity],high[capacity],path[capacity],step[capacity];
static signed char held[capacity];

// Estimate world angular velocity from the short arc between successive
// poses, not by differencing local Euler angles in moving parent frames.
// To first order, a joint increment rotates the link about its current
// world axis. Differentiate that increment with the same time stencil.
struct Rotation {
    V storage[3*maxJoints],*axes[3*maxJoints];
    V previousDirection,lastVelocity;
    Q previousOrientation;
    int offsets[3*maxJoints];
    double rate[3*maxJoints],acceleration[3*maxJoints];
    int size;

    void init(const Track& track) {
        size=track.joints.length;
        for (int j=0;j<3*size;j++) {
            axes[j]=&storage[j];
            offsets[j]=track.joints[j%size]->index+(j/size-2)*n;
            rate[j]=j<size ? 0 : j<2*size ? -1 : 1;
            acceleration[j]=j>=size && j<2*size ? -2 : 1;
        }
    }

    void row(int start,int first,const V& delta,const double* coeff,double w) const {
        for (int j=first;j<3*size;j++) {
            const int x=start+offsets[j];
            if (low[x]==high[x]) continue;
            const V& a=*axes[j];
            const double scale=w*coeff[j];
            rhs[x]-=scale*a.dot(delta);
            const int base=x*stride+offsets[j];
            for (int k=first;k<=j;k++) matrix[base-offsets[k]]+=scale*coeff[k]*a.dot(*axes[k]);
        }
    }

    void rotate(const Track& track,int start) {
        for (int j=0;j<size;j++) {
            V& axis=*axes[2*size+j];
            axis.copy(track.joints[j]->axis);
            if (track.direction) axis.cross(*track.direction);
        }
        // The first two knots seed the history before any stencil reads it.
        if (start) {
            V velocity{};
            if (track.direction) velocity.subVectors(*track.direction,previousDirection);
            else {
                Q turn{};
                turn.multiplyQuaternions(*track.orientation,previousOrientation.invert());
                velocity.set(turn.x,turn.y,turn.z).multiplyScalar(turn.w<0 ? -2 : 2);
            }
            if (track.weight) {
                V change{};
                if (track.speed) {
                    const double limit=track.speed*dt*.001,speed=velocity.length();
                    if (speed>limit) {
                        change.copy(velocity).multiplyScalar(1-limit/speed);
                        row(start,size,change,rate,20*rateScale);
                    }
                }
                row(start,size,velocity,rate,track.weight*rateScale);
                if (start>=2*n) {
                    row(start,0,change.subVectors(velocity,lastVelocity),acceleration,track.weight*accelerationScale);
                }
            }
            lastVelocity=velocity;
        }
        if (track.direction) previousDirection=*track.direction;
        else previousOrientation=*track.orientation;
        for (int j=0;j<size;j++) {
            V* old=axes[j];
            axes[j]=axes[j+size];
            axes[j+size]=axes[j+2*size];
            axes[j+2*size]=old;
        }
    }
};
static Rotation rotations[sizeof(tracks.data)/sizeof(Track)];

void init(int last,int interval,double impact=__builtin_nan("")) {
    n=params.length;
    count=(last+1)*n;
    dt=interval;
    strike=impact;
    // An explicitly supplied -1 (no strike) still uses the coupled solve.
    coupled=strike==strike;
    slideStart=coupled ? n*(int(ceil(strike/dt))+3) : 0;
    // Discrete derivatives scale with knot spacing. Use the same physical
    // response time for the full-body solve and the other native poses.
    rateScale=sq(6.0/dt);
    accelerationScale=12*sq(rateScale);
    span=2*n;
    for (int i=0;i<tracks.length;i++) {
        const auto& joints=tracks[i].joints;
        const int width=2*n+joints[joints.length-1]->index-joints[0]->index;
        if (width>span) span=width;
        rotations[i].init(tracks[i]);
    }
    stride=span+1;
    matrix=trajectoryStorage(count*(2*stride+lanes-1));
    band=matrix+count*stride;
    // linearize overwrites every normal-equation row and its bounds before
    // use. Each active-set sweep replaces band and step in their entirety.
    __builtin_memset(path,0,count*sizeof(double));
    __builtin_memset(held,0,count*sizeof(*held));
}

void linearize(int start,int rows,const double* residual) {
    for (int j=0;j<n;j++) {
        const int i=start+j;
        const Param& p=*params[j];
        path[i]=p.value;
        low[i]=p.low;
        high[i]=p.high;
        // A pinned coordinate is already at its bound. Its zero step
        // contributes nothing, unlike a free joint hitting an active stop.
        double* row=matrix+i*stride;
        if (p.low==p.high) {
            rhs[i]=0;
            __builtin_memset(row,0,stride*sizeof(double));
            continue;
        }
        const double* a=p.jac;
        double b=0;
        for (int r=0;r<rows;r++) b-=a[r]*residual[r];
        rhs[i]=b;
        for (int k=0;k<=j;k++) {
            if (low[start+k]==high[start+k]) { row[j-k]=0; continue; }
            const double* c=params[k]->jac;
            double dot=0;
            for (int r=0;r<rows;r++) dot+=a[r]*c[r];
            row[j-k]=dot;
        }
        __builtin_memset(row+j+1,0,(stride-j-1)*sizeof(double));
    }
    for (int i=0;i<tracks.length;i++) rotations[i].rotate(tracks[i],start);
}

// A vector residual coupling consecutive poses fits inside the same
// band as the acceleration stencils. Its Jacobian spans every chain.
void couple(int start,const V* jac,const V& error,double weight) {
    for (int j=0;j<2*n;j++) {
        const V& a=jac[j];
        const int i=start+j;
        if (!a.lengthSq() || low[i]==high[i]) continue;
        rhs[i]-=weight*a.dot(error);
        const int base=i*stride+j;
        for (int k=0;k<=j;k++) matrix[base-k]+=weight*a.dot(jac[k]);
    }
}

// A scalar inverse-dynamics row on three successive poses of one
// tracked leg. Its joints have the same bandwidth as its thigh track.
void chainRow(int start,int first,int size,const double* jac,double error,double weight) {
    for (int j=0;j<3*size;j++) {
        if (!jac[j]) continue;
        const int i=start+first+(j/size)*n+j%size;
        if (low[i]==high[i]) continue;
        const double a=weight*jac[j];
        rhs[i]-=a*error;
        double* row=matrix+i*stride;
        for (int k=0;k<=j;k++) {
            const int column=start+first+(k/size)*n+k%size;
            row[i-column]+=a*jac[k];
        }
    }
}

// Factor only the free variables. Store L by column so that successive
// rows of the same dot product update can use SIMD. Keep the original
// reduction order: newest first for off-diagonals, oldest first for the
// diagonal and forward substitution.
static void solve() {
    static int freeIndex[capacity],end[capacity];
    const int pitch=stride+lanes-1;
    int size=0;
    for (int i=0;i<count;i++) {
        if (!held[i] && low[i]!=high[i]) {
            freeIndex[size]=i;
            band[size*pitch]=matrix[i*stride];
            ++size;
            continue;
        }
        const double d=(held[i]==1 ? high[i] : low[i])-path[i];
        const double* row=matrix+i*stride;
        if (d) {
            for (int j=1;j<=span && j<=i;j++) step[i-j]-=d*row[j];
            for (int j=1;j<=span && i+j<count;j++) step[i+j]-=d*row[(stride+1)*j];
        }
    }
    for (int i=0;i<count;i++) if (held[i] || low[i]==high[i])
        step[i]=(held[i]==1 ? high[i] : low[i])-path[i];

    int last=0;
    for (int i=0;i<size;i++) {
        const int x=freeIndex[i];
        double* col=band+i*pitch;
        const double inv=1/sqrt(col[0]);
        const double b=step[x]*inv;
        step[x]=b;
        // Fill can extend a column only as far as a previous column
        // reaches. Trim the untouched tail of the two-knot stencil.
        for (int j=i+1;j<size && freeIndex[j]-x<=span;j++) {
            const int y=freeIndex[j];
            col[j-i]=matrix[y*stride+y-x];
            if (col[j-i] && j>last) last=j;
        }
        if (last<i) last=i;
        end[i]=last;
        __builtin_memset(col+(last-i+1),0,(lanes-1)*sizeof(double));
        for (int d=1;d<=last-i;d+=lanes) {
            Block values=load(col+d);
            const double* prev=col;
            for (int k=i-1;k>=0 && end[k]>=i+d;k--) {
                prev-=pitch-1;
                values-=load(prev+d)*prev[0];
            }
            values*=inv;
            __builtin_memcpy(col+d,&values,sizeof(values));
        }
        col[0]=inv;
        for (int j=i+1;j<=last;j++) {
            const double v=col[j-i];
            band[j*pitch]-=v*v;
            step[freeIndex[j]]-=v*b;
        }
    }
    for (int i=size-1;i>=0;i--) {
        const double* col=band+i*pitch;
        double b=step[freeIndex[i]];
        for (int j=end[i];j>i;j--) b-=col[j-i]*step[freeIndex[j]];
        step[freeIndex[i]]=b*col[0];
    }
}

bool advance(double tension,double damping) {
    for (int i=0;i<count;i++) {
        const Param& p=*params[i%n];
        const int base=stride*i;
        const double weight=1/p.weight;
        matrix[base]+=damping*weight;
        if (i<n) continue;
        const double d=path[i]-path[i-n];
        // Penalize fast knee extension before reaching the requested
        // speed. Reweight on the next linearization, not during the solve.
        double k=tension*weight;
        if (p.rate) {
            const double speed=d/(p.rate/1.3);
            k*=coupled ? 1+22*min(3,pow(speed,6)) : 1+9*min(1,pow(speed,4));
        }
        double gradient=k*d;
        // On the final millisecond mesh charge only the overspeed,
        // reserving some of the joint range for contact projection.
        // Don't brake a physically integrated hinge below its actual
        // limit just to reserve room for the free-leg IK.
        const bool driven=model.settings.legPop && &p==&pose.links[1].flex &&
            i/n>=model.snap && i/n<=model.snap+model.popWidth;
        const double limit=driven ? .001*model.settings.kneeSpeed : .84*p.rate;
        if (dt==1 && p.rate && abs(d)>limit) {
            const double stiffness=1000*rateScale;
            gradient+=stiffness*(d-sign(d)*limit);
            k+=stiffness;
        }
        rhs[i]-=gradient;
        rhs[i-n]+=gradient;
        matrix[base]+=k;
        matrix[base-n*stride]+=k;
        matrix[base+n]-=k;
        // Minimum change of slide velocity. A free station has no position
        // target: only loaded neighbours, limb dynamics and the deck bound it.
        if ((p.spatial || p.acceleration) && i>=2*n) {
            // During the snap the deck frame itself accelerates sharply.
            // Let joint rates dominate until the stencil clears the impact.
            const bool released=p.spatial && dt==1 && model.settings.legPop && i/n>model.grips[1].free &&
                p.index>=pose.links[1].station[0]->index;
            const double w=(p.spatial ? (released ? 80 : i<slideStart ? .02 : 10) : p.acceleration)*sq(rateScale);
            const double a=w*(d-path[i-n]+path[i-2*n]);
            rhs[i]-=a;
            rhs[i-n]+=2*a;
            rhs[i-2*n]-=a;
            matrix[base]+=w;
            matrix[base-n*stride]+=4*w;
            matrix[base-2*n*stride]+=w;
            matrix[base+n]-=2*w;
            matrix[base-n*stride+n]-=2*w;
            matrix[base+2*n]+=w;
        }
    }
    for (int sweep=0;sweep<2;sweep++) {
        __builtin_memcpy(step,rhs,count*sizeof(double));
        solve();
        bool changed=false;
        for (int i=0;i<count;i++) {
            if (low[i]==high[i]) continue;
            if (held[i]) {
                const int base=stride*i;
                double g=rhs[i]-matrix[base]*step[i];
                for (int j=1;j<=span && j<=i;j++) g-=matrix[base+j]*step[i-j];
                for (int j=1;j<=span && i+j<count;j++) g-=matrix[base+(stride+1)*j]*step[i+j];
                if (held[i]*g>=0) continue;
                held[i]=0;
            } else {
                const double x=path[i]+step[i];
                if (x>=low[i] && x<=high[i]) continue;
                held[i]=x<low[i] ? -1 : 1;
            }
            changed=true;
        }
        if (!changed) break;
    }
    // Measure the step actually taken after clipping. A metre of shoe
    // motion is not a radian: express it as rotation over a shin length.
    double squared=0,peak=0;
    int active=0;
    for (int i=0;i<count;i++) {
        if (low[i]==high[i]) continue;
        const double x=clamp(path[i]+clamp(.65*step[i],-.3,.3),low[i],high[i]);
        const double change=abs(x-path[i])/(params[i%n]->spatial ? shin : 1);
        path[i]=x;
        squared+=sq(change);
        peak=max(peak,change);
        active++;
    }
    // Require small changes over the whole path AND at isolated impacts.
    const double tolerance=dt==1 ? .0025 : .0065;
    return squared<=active*sq(tolerance) && peak<=.03*dt;
}
}
