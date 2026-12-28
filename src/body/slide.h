#pragma once
#include "geometry.h"

namespace rider::slide {
// The planted origin is in deck coordinates. Subsequent free velocities
// are in the translating rider frame; rotations use world axes.
constexpr int capacity=401; // 200 ms plus the last orientation
struct Sample { V velocity; Q rotation; };
struct Drive {
    V origin;
    double length;
    Sample path[capacity];
};
static_assert(sizeof(Sample)==7*sizeof(double));
static Drive drive;
static V center;
struct Trace { Sole sole; V anchor; };
static Trace path[capacity];
static int start;
extern "C" __attribute__((export_name("slideDrive"))) Drive* slideDrive() { return &drive; }

// A massless, translating sole driven through a velocity impedance. Find
// contact on the finite outline, not along a pressure chord. The sole's
// angular motion changes the speed of the material at the touching pad.
// Translational yield is integrated, never reset at impact or at the nose.
extern "C" void slideStep(int step,int ms,const Q* rotation,const V* com,const V* relative,
                         const V* omega,double stiffness,double grip,V* point,V* force,V* normal) {
    if (!step) {
        start=ms;
        center.copy(drive.origin).applyQuaternion(*rotation).sub(*com);
    }
    const Sample& sample=drive.path[step];
    const Q& q=sample.rotation;
    const Q& next=drive.path[step+1].rotation;
    const Q inverse=Q(*rotation).invert();
    const V ball=V(center).add(*com);
    V lever;
    const double gap=rimClearance(ball,q,inverse,0,1,drive.length,&lever,true,.00035)-.0016;
    V local=V(ball).applyQuaternion(inverse).add(lever);
    const V arm=V(lever).applyQuaternion(*rotation);
    const V pad=V(arm).applyQuaternion(Q(q).invert());
    V velocity=sample.velocity;
    *force=V();
    *normal=V();
    if (gap<inf) {
        local.y=.006+profile(local.x,local.z);
        *point=V(local).applyQuaternion(*rotation);
        constexpr double h=.0001;
        const double x=local.x,z=local.z;
        normal->set(profile(x-h,z)-profile(x+h,z),2*h,profile(x,z-h)-profile(x,z+h))
            .normalize().applyQuaternion(*rotation);
        V slip=V(pad).applyQuaternion(next).sub(arm).multiplyScalar(2000).add(velocity)
            .add(*relative).sub(V(*omega).cross(*point));
        const double speed=normal->dot(slip);
        // A thin compliant tread in series with the velocity drive. Solve
        // implicitly for compression at the end of this half millisecond.
        // The tread unloads as it expands; it never acts across an air gap.
        constexpr double dt=.0005,complianceTime=.00015;
        const double closing=(-speed*dt-gap*normal->dot(V(Y).applyQuaternion(*rotation)))/(dt+complianceTime);
        if (closing>0 && stiffness>0) {
            slip.addScaledVector(*normal,-speed);
            const double shear=slip.length();
            const double fraction=shear ? min(1,grip*closing/shear) : 0;
            const V yield=V(slip).multiplyScalar(fraction).addScaledVector(*normal,-closing);
            force->copy(yield).multiplyScalar(stiffness);
            velocity.sub(yield);
        }
    } else *point=ball;
    path[step]={{ball,q},pad};
    center.addScaledVector(velocity,.0005);
    path[step+1]={{V(ball).addScaledVector(velocity,.0005),next},pad};
}

// The trajectory solver is in deck-center tracking coordinates. Preserve
// the material lever when the articulated ankle moves about this contact.
inline void shoe(Sole& out,V& anchor,const Frame& f,double t) {
    const Trace& sample=path[round(2*(t-start))];
    out=sample.sole;
    out.position.y+=f.y;
    anchor=sample.anchor;
}
}
