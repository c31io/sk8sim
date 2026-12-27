#pragma once
#include "body/core.h"

// One free pelvis/trunk carrying the rest of the rider, one articulated
// thigh, shank and foot. Work in the translating whole-rider COM frame.
// Generalized speeds are absolute pelvis and thigh angular velocities,
// knee extension and ankle plantarflexion. Angular axes are world axes.
namespace rider::rear {
constexpr double dt=.0005;
constexpr int n=8, maxSteps=320;
struct Motor { V hip; double knee,ankle; };
struct Command {
    double scale,travel,shoe,yaw,mass,kneeLimit,ankleLimit;
    Motor knots[3];
    V socket;
    double pitch,bank,plane;
};
static Command command;
static_assert(sizeof(Command)==28*sizeof(double));
extern "C" __attribute__((export_name("legDrive"))) Command* legDrive() { return &command; }

struct Sample {
    V hip,knee,ankle,ball;
    Q shoe;
    double flex,bend,bank,twist;
    Motor torque;
    double kneeRate,ankleRate;
};
struct Trace {
    double off,peakHip,peakKnee,peakAnkle,maxKneeRate,maxAnkleRate,shearSquared;
    Sample samples[maxSteps+1];
    V startPad,releasePad;
};
static Trace trace;
extern "C" __attribute__((export_name("legResult"))) const Trace* legResult() { return &trace; }
static_assert(sizeof(Sample)==27*sizeof(double));

struct State {
    V pelvisArm;
    Q thigh,ankleFrame;
    double flex,bend,bank,twist;
    double velocity[n];
    Motor active;
    V previousForce,previousNormal;
};
static State state;

// Each column gives a point velocity per unit generalized speed. The
// final column is its convective acceleration at fixed speeds.
struct Point {
    V j[n+1];
    void extend(const Point& parent,const V& arm,int first,const V& omega,const V& bias,
                const V& knee={},const V& ankle={}) {
        *this=parent;
        for (int i=0;i<3;i++) {
            V unit{}; unit[i]=1;
            j[first+i].add(unit.cross(arm));
        }
        j[6].add(V(knee).cross(arm));
        j[7].add(V(ankle).cross(arm));
        j[n].add(V(omega).cross(V(omega).cross(arm))).add(V(bias).cross(arm));
    }
    V velocity(const double* speed) const {
        V v{};
        for (int i=0;i<n;i++) v.addScaledVector(j[i],speed[i]);
        return v;
    }
};
struct Inertia {
    double a[n][n+1]{};
    Point center{};
    V momentum[n];
    // Exact mass integral along a uniform segment, including its spin.
    void rod(const Point& p,const Point& q,double share) {
        const double scale=command.mass*share/6;
        for (int i=0;i<=n;i++) {
            center.j[i].addScaledVector(V(p.j[i]).add(q.j[i]),share*.5);
            if (i==n) break;
            V u=V(p.j[i]).multiplyScalar(2).add(q.j[i]),v=V(q.j[i]).multiplyScalar(2).add(p.j[i]);
            for (int k=i;k<=n;k++) a[i][k]+=scale*(u.dot(p.j[k])+v.dot(q.j[k]));
        }
    }
    void factor() {
        // Translate to the rider COM, then add the remaining body inertia
        // and the finite cross sections missing from the thin rods.
        const double spin[n]={4.2,1.1,4.2,.008,.008,.008,.004,.002};
        for (int i=0;i<n;i++) {
            a[i][i]+=spin[i];
            for (int k=i;k<=n;k++) a[i][k]-=command.mass*center.j[i].dot(center.j[k]);
        }
        // Common rotation of base and thigh rotates the entire system.
        // These three rows give total angular momentum about its COM.
        for (int i=0;i<6;i++) for (int k=0;k<n;k++)
            momentum[k][i%3]+=i<k ? a[i][k] : a[k][i];
        for (int i=0;i<n;i++) {
            for (int k=i+1;k<n;k++) {
                const double b=a[i][k]/a[i][i];
                for (int l=k;l<n;l++) a[k][l]-=b*a[i][l];
                a[k][i]=b;
            }
        }
    }
    void solve(double* b) const {
        for (int i=0;i<n;i++) for (int k=0;k<i;k++) b[i]-=a[i][k]*b[k];
        for (int i=n-1;i>=0;i--) {
            for (int k=i+1;k<n;k++) b[i]-=a[i][k]*b[k];
            b[i]/=a[i][i];
        }
    }
};

static V solve3(const V* a,const V& b) {
    V yz=V(a[1]).cross(a[2]);
    return V(yz.dot(b),V(a[2]).cross(a[0]).dot(b),V(a[0]).cross(a[1]).dot(b)).divideScalar(a[0].dot(yz));
}
static void turn(Q& q,const V& w) {
    Q d(w.x*dt/2,w.y*dt/2,w.z*dt/2,1);
    q.premultiply(d).normalize();
}
static V boardInertia(const Q& q,const V& v) {
    V u=V(v).applyQuaternion(Q(q).invert());
    return u.set(u.x/.012,u.y/.124,u.z/.115).applyQuaternion(q);
}

struct Chain {
    V upper,lower,tip,ball,kneeAxis,ankleAxis,center;
    Q foot;
    Point pad;
    Inertia mass;
    void geometry(const State& s) {
        const Rig& leg=pose.links[1].rig;
        const Q shank=Q(s.thigh).multiply(Q().setFromAxisAngle(X,s.flex));
        foot=Q(shank).multiply(s.ankleFrame).multiply(Q().setFromAxisAngle(X,-s.bend));
        upper=V(Y).multiplyScalar(-leg.upper).applyQuaternion(s.thigh);
        lower=V(Y).multiplyScalar(-leg.lower).applyQuaternion(shank);
        tip=V(leg.toe).applyQuaternion(foot);
        ball=V(leg.offset).negate().applyQuaternion(foot);
        kneeAxis=V(X).negate().applyQuaternion(s.thigh);
        ankleAxis=V(X).applyQuaternion(foot);
        center=V(s.pelvisArm).multiplyScalar(thighShare+shinShare+footShare)
            .addScaledVector(upper,thighShare/2+shinShare+footShare)
            .addScaledVector(lower,shinShare/2+footShare).addScaledVector(tip,footShare/2);
    }
    void assemble(const State& s,const V& tread) {
        const V pelvis=V().fromArray(s.velocity),w=V().fromArray(s.velocity,3);
        const V dk=V(kneeAxis).multiplyScalar(s.velocity[6]),da=V(ankleAxis).multiplyScalar(s.velocity[7]);
        const V shank=V(w).add(dk),shoe=V(shank).add(da);
        const V bk=V(w).cross(dk),ba=V(bk).add(V(shank).cross(da));
        Point origin{},hip,knee,ankle,toe;
        hip.extend(origin,s.pelvisArm,0,pelvis,{});
        knee.extend(hip,upper,3,w,{});
        ankle.extend(knee,lower,3,shank,bk,kneeAxis);
        toe.extend(ankle,tip,3,shoe,ba,kneeAxis,ankleAxis);
        pad.extend(ankle,V(ball).add(tread),3,shoe,ba,kneeAxis,ankleAxis);
        mass.rod(hip,knee,thighShare);
        mass.rod(knee,ankle,shinShare);
        mass.rod(ankle,toe,footShare);
        mass.factor();
        for (int i=0;i<=n;i++) pad.j[i].sub(mass.center.j[i]);
    }
};

// Find the rolling toe patch on the actual sole. Average the compressed
// tread just around the lowest edge, not distant points on the same shoe.
static V tread(const Q& foot,const V& normal) {
    const V up=V(normal).applyQuaternion(Q(foot).invert());
    double low=inf;
    for (const auto& p:rim) low=min(low,p.z*up.z-p.x*up.x);
    V point{};
    double sum=0;
    for (const auto& p:rim) {
        const double w=max(0,.0015-(p.z*up.z-p.x*up.x-low)*command.shoe);
        sum+=w*w;
        point.x-=p.x*w*w; point.z+=p.z*w*w;
    }
    return point.multiplyScalar(command.shoe/sum).applyQuaternion(foot);
}
extern "C" void gripSlope(double x,double z,double* slope);
static V normalAt(const V& local,const Q& board) {
    double slope[2];
    gripSlope(local.x,local.z,slope);
    return V(slope[0],1,slope[1]).normalize().applyQuaternion(board);
}

// Only the loaded boundary pose and rates enter here. No future board,
// pelvis, leg, pressure or toe-off samples are available to the integrator.
static void start(State& s,const Q& board,const V& station,const V& relative,double preload) {
    s={};
    trace.off=trace.peakHip=trace.peakKnee=trace.peakAnkle=trace.maxKneeRate=trace.maxAnkleRate=trace.shearSquared=0;
    const Q boot=Q(board).multiply(Q().setFromEulerYXZ(command.pitch,-command.yaw,command.bank));
    const Rig& rig=pose.links[1].rig;
    V anchor=tread(boot,normalAt(station,board));
    trace.startPad=V(anchor).applyQuaternion(Q(boot).invert());
    V ankle=V(station).applyQuaternion(board).sub(relative).sub(anchor).add(V(rig.offset).applyQuaternion(boot));
    // Rear socket relative to the mass centre in the loaded crouch.
    const V hip=V(command.socket).applyQuaternion(board);
    V axis=V(ankle).sub(hip);
    const double length=clamp(axis.length(),abs(rig.upper-rig.lower)+.001,rig.upper+rig.lower-.001);
    axis.normalize();
    const double a=(sq(rig.upper)-sq(rig.lower)+sq(length))/(2*length);
    V plane=V(Z).applyAxisAngle(Y,command.plane).applyQuaternion(board);
    plane.addScaledVector(axis,-plane.dot(axis)).normalize();
    const V thigh=V(axis).multiplyScalar(a).addScaledVector(plane,sqrt(max(0,sq(rig.upper)-a*a)));
    V y=V(thigh).negate().normalize(),x=V(thigh).cross(axis).normalize();
    s.thigh.setFromBasis(x,y,V(x).cross(y));
    s.flex=acos(clamp((sq(length)-sq(rig.upper)-sq(rig.lower))/(2*rig.upper*rig.lower),-1,1));
    Q shank=Q(s.thigh).multiply(Q().setFromAxisAngle(X,s.flex));
    const Q ankleJoint=Q(boot).invert().multiply(shank);
    const V shin=V(Y).applyQuaternion(ankleJoint);
    s.bend=atan2(shin.z,shin.y);
    s.bank=asin(clamp(shin.x,-1,1));
    s.ankleFrame=Q(shank).invert().multiply(boot).multiply(Q().setFromAxisAngle(X,s.bend));
    const V across=V(X).applyQuaternion(Q(s.ankleFrame).invert());
    s.twist=atan2(-across.z,across.x/cos(s.bank));
    Chain c{}; c.geometry(s);
    s.pelvisArm.copy(ankle).sub(c.upper).sub(c.lower).add(c.center).divideScalar(1-thighShare-shinShare-footShare);
    // Precompression of the same spring that supported the approaching toe.
    s.pelvisArm.addScaledVector(normalAt(station,board),-preload/1e6/(1-thighShare-shinShare-footShare));
    // Incoming hinge rates before projecting no slip and angular momentum.
    s.velocity[6]=10; s.velocity[7]=8;
}

static Motor recruit(State& s,double u) {
    const auto* k=command.knots;
    const double first=1-ease(2*u),last=ease(2*u-1),weights[]={first,1-first-last,last};
    Motor target{};
    for (int i=0;i<3;i++) {
        target.hip.addScaledVector(k[i].hip,weights[i]);
        target.knee+=weights[i]*k[i].knee;
        target.ankle+=weights[i]*k[i].ankle;
    }
    target.hip.z*=command.travel;
    const double gain=command.scale*(1-ease((u-1)*2));
    target.hip.multiplyScalar(gain);
    if (target.hip.lengthSq()>sq(180.)) target.hip.setLength(180);
    target.knee=clamp(gain*target.knee,-.6*command.kneeLimit,command.kneeLimit);
    target.ankle=clamp(gain*target.ankle,-.45*command.ankleLimit,command.ankleLimit);
    // Activation is already present under the double-support load.
    Motor& m=s.active;
    const double f=u==0 ? 1 : dt/(.008+dt);
    m.hip.lerp(target.hip,f);
    m.knee=mix(m.knee,target.knee,f);
    m.ankle=mix(m.ankle,target.ankle,f);
    // Shortening speed reduces the moment available at the joint. The
    // antagonist and the elastic end stop resist over-extension even
    // when the agonist is no longer being recruited.
    Motor net=m;
    const double knee=s.velocity[6],ankle=s.velocity[7];
    net.knee-=1.1*knee+max(0,knee-18)*8+max(0,.28-s.flex)*700;
    net.ankle-=.65*ankle+max(0,ankle-16)*3+max(0,-s.bend-.63)*190;
    net.knee=clamp(net.knee,-.6*command.kneeLimit,command.kneeLimit);
    net.ankle=clamp(net.ankle,-.45*command.ankleLimit,command.ankleLimit);
    return net;
}

extern "C" double legDuration() { return trace.off; }

extern "C" int legStep(int step,double width,const Q* rotation,const V* com,const V* velocity,
        const V* boardOmega,const V* angular,const V* guide,const V* guideArm,double preload,
        V* point,V* force,V* recorded) {
    State& s=state;
    const Q board=*rotation,inverse=Q(board).invert();
    if (!step) start(s,board,*point,*com,preload);
    if (step>=maxSteps) return -1;
    Chain c{}; c.geometry(s);
    Sample& out=trace.samples[step];
    out.hip=V(s.pelvisArm).sub(c.center);
    out.knee=V(out.hip).add(c.upper);
    out.ankle=V(out.knee).add(c.lower);
    out.ball=V(out.ankle).add(c.ball);
    out.shoe=c.foot; out.flex=s.flex; out.bend=s.bend; out.bank=s.bank; out.twist=s.twist;
    V local=*point,patch,normal;
    for (int i=0;i<2;i++) {
        normal=normalAt(local,board);
        patch=tread(c.foot,normal);
        local=V(*com).add(out.ball).add(patch).applyQuaternion(inverse);
    }
    normal=normalAt(local,board);
    const double height=.024+profile(local.x,local.z);
    const double gap=(local.y-height)*V(normal).applyQuaternion(inverse).y;
    local.y=height;
    *point=V(local).applyQuaternion(board);
    c.assemble(s,patch);
    auto& v=s.velocity;
    // The guide may already have pushed in this substep. Apply its
    // angular impulse once, below, not again in the base reconstruction.
    const V incoming=V(*angular).addScaledVector(V(*guideArm).cross(*guide),dt);
    const V* momentum=c.mass.momentum;
    auto closeMomentum=[&]() {
        V target=incoming;
        for (int i=3;i<n;i++) target.addScaledVector(momentum[i],-v[i]);
        solve3(momentum,target).toArray(v);
    };
    closeMomentum();
    if (!step) {
        // Project the incoming rates into no slip at fixed total momentum.
        const V slip=c.pad.velocity(v).add(*velocity).sub(V(*boardOmega).cross(*point));
        V gram[3]{},column[n];
        for (int k=3;k<n;k++) {
            V base=solve3(momentum,momentum[k]);
            column[k]=c.pad.j[k];
            for (int i=0;i<3;i++) column[k].addScaledVector(c.pad.j[i],-base[i]);
            for (int i=0;i<3;i++) gram[i].addScaledVector(column[k],column[k][i]);
        }
        const V change=solve3(gram,slip);
        for (int k=3;k<n;k++) v[k]-=change.dot(column[k]);
        closeMomentum();
        c.mass={};
        c.assemble(s,patch);
    }
    const Motor m=recruit(s,step*.5/width);
    out.torque=m;
    out.kneeRate=v[6]; out.ankleRate=v[7];
    // Net internal torque at the hip is zero. The other shoe acts on the
    // floating base; the outer solver handles the common translation.
    double rhs[n]{};
    for (int i=0;i<3;i++) {
        rhs[i+3]=m.hip[i];
        rhs[i]=-rhs[i+3];
    }
    rhs[6]=m.knee; rhs[7]=m.ankle;
    const V moment=V(*guideArm).add(c.center).cross(*guide);
    for (int i=0;i<n;i++) {
        rhs[i]+=c.mass.center.j[i].dot(*guide)-c.mass.a[i][n];
        if (i<3) rhs[i]-=moment[i];
    }
    c.mass.solve(rhs);
    for (int i=0;i<n;i++) v[i]+=dt*rhs[i];
    // Relative effective mass includes the free board and both sides of
    // the hip. The three solves also give the response to the final grip impulse.
    V w[3]; double columns[3][n];
    for (int i=0;i<3;i++) {
        V d{}; d[i]=1;
        for (int k=0;k<n;k++) columns[i][k]=c.pad.j[k][i];
        c.mass.solve(columns[i]);
        w[i]=c.pad.velocity(columns[i]).addScaledVector(d,1/command.mass+1/2.25)
            .add(boardInertia(board,V(*point).cross(d)).cross(*point));
    }
    V rel=c.pad.velocity(v).add(*velocity).sub(V(*boardOmega).cross(*point));
    // An implicit spring/damper resists compression, never separation.
    constexpr double spring=1000000,damping=700;
    const double soft=1/(dt*(damping+dt*spring));
    V d=V(rel).addScaledVector(normal,soft*spring*dt*gap);
    for (int i=0;i<3;i++) w[i].addScaledVector(normal,soft*normal[i]);
    auto release=[&]() {
        trace.releasePad=V(patch).applyQuaternion(Q(c.foot).invert());
        return 0;
    };
    if ((gap>0 && gap+dt*rel.dot(normal)>0) || abs(local.z)>halfWidth(local.x) ||
        local.x<-.39 || local.x>.415) return release();
    V impulse=solve3(w,d);
    auto outsideGrip=[&](const V& j) {
        const double pressure=-j.dot(normal);
        return pressure<=0 || V(j).addScaledVector(normal,pressure).lengthSq()>sq(.8*pressure);
    };
    if (outsideGrip(impulse)) {
        // Slip follows the residual tangential velocity, not the direction
        // of the discarded no-slip impulse. Add compliance only along the
        // tangent plane, leaving the normal contact equation unchanged.
        const double inward=d.dot(normal);
        if (inward>=0) return release();
        // Bracket from sticking to frictionless. Mapping compliance to
        // [0,1] keeps the search finite even at vanishing compression.
        double lo=0,hi=1;
        V response{};
        for (int i=0;i<3;i++) response.addScaledVector(w[i],normal[i]);
        impulse=V(normal).multiplyScalar(inward/normal.dot(response));
        for (int k=0;k<20;k++) {
            const double mid=(lo+hi)/2,compliance=mid/(1-mid);
            V a[3];
            for (int i=0;i<3;i++) {
                a[i]=V(w[i]).addScaledVector(normal,-compliance*normal[i]);
                a[i][i]+=compliance;
            }
            const V candidate=solve3(a,d);
            if (outsideGrip(candidate)) lo=mid;
            else { hi=mid; impulse=candidate; }
        }
    }
    trace.peakHip=max(trace.peakHip,m.hip.length());
    trace.peakKnee=max(trace.peakKnee,abs(m.knee));
    trace.peakAnkle=max(trace.peakAnkle,abs(m.ankle));
    force->copy(impulse).divideScalar(dt);
    // Resolve both half-step loads in the same moving contact frame.
    // Averaging in world space can report a fictitious grip violation
    // as the patch rolls. Only the original impulse advances the state.
    if (step%2) {
        s.previousForce=*force;
        s.previousNormal=normal;
    } else if (step) {
        recorded->copy(s.previousForce).applyQuaternion(Q().setFromUnitVectors(s.previousNormal,normal)).lerp(*force,.5);
    } else *recorded=*force;
    for (int i=0;i<n;i++) for (int j=0;j<3;j++) v[i]-=columns[j][i]*impulse[j];
    out.kneeRate=v[6]; out.ankleRate=v[7];
    trace.maxKneeRate=max(trace.maxKneeRate,abs(v[6]));
    trace.maxAnkleRate=max(trace.maxAnkleRate,abs(v[7]));
    // Integrate transverse demand on the actual shank at contact rate,
    // not from the display's decimated load or a previous body solve.
    trace.shearSquared+=V(*force).cross(c.lower).lengthSq()/c.lower.lengthSq();
    trace.off=(step+1)*.5;
    const V base=V().fromArray(v),upper=V().fromArray(v,3);
    Q turnBase{}; turn(turnBase,base);
    s.pelvisArm.applyQuaternion(turnBase);
    turn(s.thigh,upper);
    s.flex-=dt*v[6]; s.bend-=dt*v[7];
    return 1;
}
} // namespace rider::rear
