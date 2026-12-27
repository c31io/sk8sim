#pragma once
#include "core.h"
#include "motion.h"

namespace rider {
// Equal and opposite traction along the pressure span has zero net
// force and moment on both bodies. Minimize loaded joint moments within
// the friction remaining at the more lightly loaded shoe.
static void distribute(Frame& f,int t,bool landing) {
    if (!f.left || !f.right) return;
    Body b{}; Sole feet[2];
    sampleAt(b,feet,f,t);
    V span(f.leftPointX-f.rightPointX,f.leftPointY-f.rightPointY,f.leftPointZ-f.rightPointZ);
    double moment=0,stiffness=0,room=inf;
    for (int i=0;i<2;++i) {
        const V point=i ? V(f.rightPointX,f.y+f.rightPointY,f.rightPointZ) : V(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
        const V force=i ? V(f.rightForceX,-f.right,f.rightForceZ) : V(f.leftForceX,-f.left,f.leftForceZ);
        room=min(room,-.8*force.y-hypot(force.x,force.z));
        auto joint=[&](const V& center) {
            const V arm=V().subVectors(point,center),slope=V().crossVectors(arm,span);
            moment+=(i ? 1 : -1)*slope.dot(V().crossVectors(arm,force));
            stiffness+=slope.lengthSq();
        };
        const Leg& l=b.legs[i];
        joint(l.hip);
        if (landing) { joint(l.knee); joint(l.ankle); }
    }
    if (room<=0 || !stiffness) return;
    const double cap=room/(hypot(span.x,span.z)+.8*abs(span.y));
    // Hand over to the toe motor without overriding its fitted traction.
    const double u=!landing && (model.trick>=4 || model.settings.legPop) ? ease((model.snap-t)/80) : 1;
    span.multiplyScalar(u*clamp(moment/stiffness,-cap,cap));
    f.left-=span.y; f.right+=span.y;
    f.leftForceX+=span.x; f.leftForceZ+=span.z;
    f.rightForceX-=span.x; f.rightForceZ-=span.z;
}

// Flat, double-only worker record. The UI only interpolates/reflects
// recorded outputs; it never re-solves the body for a camera or frame.
struct RecordedSide {
    Leg leg;
    V ball,arm,fore;
    Q clavicle,upper,lower,foot;
};
struct RecordedPose {
    V center,pelvis,upper,legP,upperP,legL,upperL,upperSpin;
    Q chest,hips,neck;
    RecordedSide side[2];
    void exchange(const Body& b) {
        legP=b.legP; upperP=b.upperP; legL=b.legL; upperL=b.upperL; upperSpin=b.upperSpin;
    }
    void store(const Body& b,const Sole* feet) {
        center=b.center; pelvis=b.pelvis; upper=b.upper;
        chest=pose.chest; hips=pose.pelvis; neck=pose.neck;
        for (int i=0;i<2;++i) {
            const Arm& a=pose.arms[i]; const Link& l=pose.links[i];
            side[i]={b.legs[i],feet[i].position,a.upper,a.fore,a.clavicle,l.upper,l.lower,l.foot};
        }
    }
};
static_assert(sizeof(RecordedPose)==122*sizeof(double));
static RecordedPose recording[maxTime+1];
static bool recordingEnabled;
void recordPose(const Body& b,const Sole* feet,int t) {
    if (!recordingEnabled) return;
    recording[t].store(b,feet);
    // Delay momentum by one sample to reuse the exact inverse dynamics
    // stencil endpoints instead of projecting the same poses twice more.
    static Body ring[3];
    Body& current=ring[t%3];
    current=b;
    upperPositions(pose,b.center,current.points);
    if (!t) return;
    auto measureAt=[&](int i,int a,int c) {
        Body& center=ring[i%3];
        momentum(center,ring[a%3],ring[c%3],(c-a)/1000.,model.at(i),true);
        recording[i].exchange(center);
    };
    measureAt(t-1,t>1 ? t-2 : 0,t);
    if (t==model.finish) measureAt(t,t-1,t);
}
}
