#pragma once
#include "trajectory.h"

namespace rider {
// Coordinates relative to the rider COM. A uniform rod from 8% to 100%
// of the hip-neck line has the same 54% centroid as the mass constraint.
// Arms use the bind lengths, not a guessed arm span. Head = point mass.
void upperPositions(const Pose& p,const V& center,V* x) {
    x[0].subVectors(p.root,center);
    x[1].copy(p.neckOffset).applyQuaternion(p.chest).add(p.waistArm).add(x[0]);
    x[2].copy(p.headOffset).applyQuaternion(p.neck).add(x[1]);
    for (int i=0;i<2;i++) {
        const int j=3+3*i;
        const Arm& arm=p.arms[i];
        x[j].copy(x[0]).add(p.waistArm).add(arm.socket);
        x[j+1].copy(x[j]).addScaledVector(arm.upper,p.humerus);
        x[j+2].copy(x[j+1]).addScaledVector(arm.fore,p.forearm);
    }
    x[0].lerp(x[1],.08);
}

namespace centroid_detail {
// ∫ x(s) × v(s) dm = Σ (M x)ᵢ × vᵢ. The consistent mass matrix
// retains link spin; replacing a link by its midpoint loses that term.
static void rod(V* w,const V* x,int a,int b,double m) {
    w[a].addScaledVector(x[a],m/3).addScaledVector(x[b],m/6);
    w[b].addScaledVector(x[b],m/3).addScaledVector(x[a],m/6);
}
}

void massArms(V* w,const V* x,double ratio) {
    for (int i=0;i<9;i++) w[i].set(0,0,0);
    centroid_detail::rod(w,x,0,1,.497);
    w[2].copy(x[2]).multiplyScalar(.081);
    for (int j=3;j<=6;j+=3) {
        centroid_detail::rod(w,x,j,j+1,armShare*ratio);
        centroid_detail::rod(w,x,j+1,j+2,armShare*(1-ratio));
    }
}

namespace centroid_detail {
// Only visit the affected endpoints of each revolute joint. Shared arm
// controls can contribute two disjoint ranges to a single column.
struct Column {
    V entries[17];
    unsigned mask;
    V& endpoint(int k) {
        mask|=1u<<k;
        return entries[k];
    }
};
struct Knot {
    V x[17],w[17],target;
    double time;
    Column columns[maxParams];

    void rotate(const Param& j,const V& base,int first,int last) {
        Column& col=columns[j.index];
        V delta{};
        for (int k=first;k<=last;k++) col.endpoint(k).crossVectors(j.axis,delta.subVectors(x[k],base));
    }
    void shift(const Param& j,const V& v,int first,int last,double factor=1) {
        Column& col=columns[j.index];
        for (int k=first;k<=last;k++) col.endpoint(k).copy(v).multiplyScalar(factor);
    }

    void capture(const V& center,double ratio) {
        for (int j=0;j<params.length;j++) columns[j].mask=0;
        upperPositions(pose,center,x);
        massArms(w,x,ratio);
        for (int k=9;k<17;k++) w[k].set(0,0,0);
        V root{},pivot{},delta{},cross{};
        root.subVectors(pose.root,center);
        pivot.addVectors(root,pose.waistArm);
        const Param* chest[]={&controls.swivel,&controls.hinge,&controls.bank};
        for (const Param* j:chest) {
            delta.subVectors(x[1],pivot).cross(j->axis).negate();
            shift(*j,delta,0,0,.08);
            shift(*j,delta,1,2);
            // The neck carries about half of a change in chest orientation.
            columns[j->index].entries[2].addScaledVector(cross.crossVectors(j->axis,delta.subVectors(x[2],x[1])),.5);
            for (int k=3;k<=6;k+=3) shift(*j,cross.crossVectors(j->axis,delta.subVectors(x[k],pivot)),k,k+2);
        }
        const Param* pelvis[]={&controls.tuck,&controls.open,&controls.hike};
        for (const Param* j:pelvis) {
            cross.crossVectors(j->axis,pose.waistArm);
            shift(*j,cross,0,0,.08);
            shift(*j,cross,1,8);
        }
        for (int i=0;i<2;i++) {
            const Arm& arm=pose.arms[i];
            const int k=3+i*3;
            shift(arm.raise,cross.crossVectors(arm.raise.axis,arm.lever),k,k+2);
            shift(arm.retract,cross.crossVectors(arm.retract.axis,arm.lever),k,k+2);
            rotate(arm.swing,x[k],k+1,k+2);
            rotate(arm.reach,x[k],k+1,k+2);
            for (const Param& j:controls.steer[i]) rotate(j,x[k],k+1,k+2);
            const Link& l=pose.links[i];
            const int h=9+i*4;
            x[h].addVectors(root,l.offset);
            x[h+1].addVectors(x[h],l.thigh);
            x[h+2].addVectors(x[h+1],l.shin);
            x[h+3].copy(l.rig.toe).applyQuaternion(l.foot).add(x[h+2]);
            rod(w,x,h,h+1,thighShare);
            rod(w,x,h+1,h+2,shinShare);
            rod(w,x,h+2,h+3,footShare);
            shift(controls.open,cross.crossVectors(controls.open.axis,l.offset),h,h+3);
            shift(controls.hike,cross.crossVectors(controls.hike.axis,l.offset),h,h+3);
            for (const Param* j:l.boot) rotate(*j,x[h],h+1,h+3);
            const Param* ankle[]={&l.bend,&l.tilt,&l.twist};
            for (const Param* j:ankle) {
                rotate(*j,x[h],h+1,h+2);
                shift(*j,columns[j->index].entries[h+2],h+3,h+3);
            }
            shift(l.flex,cross.crossVectors(l.flex.axis,l.thigh),h+1,h+3);
        }
    }

    void derivative(const Knot& other,V* jac,double scale) const {
        V cross{};
        for (int j=0;j<params.length;j++) {
            const Column& col=columns[j];
            V& v=jac[j].set(0,0,0);
            for (unsigned bits=col.mask;bits;bits&=bits-1) {
                const int k=__builtin_ctz(bits);
                v.add(cross.crossVectors(col.entries[k],other.w[k]));
            }
            v.multiplyScalar(scale);
        }
    }
};
static Knot knots[2];
static V jac[2*maxParams];
static int next;
static double ratio;
}

// Constrain the angular impulse in configuration space. For adjacent
// knots A,B the midpoint angular momentum is m Σ (M A) × B / Δt.
// Differentiate BOTH ends. Uniform root translation cancels exactly,
// since the first moment about the solved center is zero at each knot.
void centroid(int start,const Frame& frame,const V& center,double t,double weight) {
    using namespace centroid_detail;
    if (!weight) return;
    if (!start) {
        next=0;
        ratio=pose.humerus/(pose.humerus+pose.forearm);
    }
    Knot& b=knots[next];
    b.capture(center,ratio);
    b.target.set(frame.riderLx,frame.riderLy,frame.riderLz);
    b.time=t;
    if (start) {
        const Knot& a=knots[1-next];
        const int n=params.length;
        const double scale=1000*model.riderMass/(t-a.time);
        V error{},cross{};
        for (int k=0;k<17;k++) error.add(cross.crossVectors(a.w[k],b.x[k]));
        error.multiplyScalar(scale).addScaledVector(a.target,-.5).addScaledVector(b.target,-.5);
        a.derivative(b,jac,scale);
        b.derivative(a,jac+n,-scale);
        trajectory::couple(start-n,jac,error,weight);
    }
    next=1-next;
}
}
