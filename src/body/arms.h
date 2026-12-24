#pragma once
#include "core.h"

namespace rider {
namespace arms {
constexpr int step=8;
constexpr double swing=1.6;
// Keep the integrated samples at Float32 precision, including feedback
// into each subsequent step. All intermediate arithmetic is in doubles.
struct Sample { float x,y,z,dx,dz; };
static Sample history[(maxTime+step-1)/step+1];
static int count;

// Let the momentum response die away with the landing impulse, not
// the reach that counterbalances the folded torso.
static double absorption(double t) {
    return model.landing ? ease((t-model.land)/(model.landing->rolling-model.land)) : 0;
}
// Start on the upward drive, not wheel release: in a hippie jump the
// deck never leaves the ground.
static double opening(double t) { return ease((t-model.snap+150)/220); }
static double spread(double t,double opened,double fold) {
    // Sweep out from a low backswing, then soften on descent. Keep the
    // elbows up beside the chest until the legs start to rise.
    const double descend=model.landing ? ease((t-model.land+120)/120) : 0;
    return .20+1.21*opened-.33*descend+.47*fold;
}
// Each shoulder turns through q while its straight arm sweeps through
// swing*q in space. Integrate r × v along a uniform arm: a is the signed
// shoulder offset and b the projected shoulder-to-hand length, in metres.
static double moment(double a,double b) { return a*a+(1+swing)*a*b/2+swing*b*b/3; }

static void counterbalance(const Upper& upper,V& arm,int side,const V& correction) {
    // Sweep each arm according to its own lever about the upper COM.
    // Moving the arms into a fall lets the trunk react the other way.
    V lever=upper.up;
    lever.multiplyScalar(.20).addScaledVector(upper.across,side*.18).addScaledVector(arm,.34);
    arm.addScaledVector(lever.crossVectors(correction,lever),1/.34).normalize();
}
static void bend(V& arm,V& fore,const V& pole,double flex,double lift) {
    // Let the elbow trail the reach. A hanging hand comes forward;
    // with the arm spread it also drops below the raised elbow.
    const double angle=.20+.13*flex+lift*(.26-.18*arm.y);
    V axis;
    axis.crossVectors(arm,pole).normalize();
    // Preserve the planned direction of the two links' first moment.
    const double distal=sq(1-upperFraction);
    const double back=atan2(distal*sin(angle),1-distal+distal*cos(angle));
    fore.copy(arm).applyAxisAngle(axis,angle-back);
    arm.applyAxisAngle(axis,-back);
}
static void articulate(Upper& upper,const Leg& a,const Leg& b,double lift) {
    // Hanging forearms carry the hands out past the flared hem.
    const V& across=upper.across;
    const double outward=1.5*(1-lift);
    V pole(-across.z,-.85*lift,across.x);
    pole.addScaledVector(across,outward);
    bend(upper.left,upper.leftFore,pole,a.flex,lift);
    pole.addScaledVector(across,-2*outward);
    bend(upper.right,upper.rightFore,pole,b.flex,lift);
}
} // namespace arms

void initArms() {
    using namespace arms;
    const double stop=model.landing ? model.landing->rolling : model.finish;
    count=int(ceil(stop/step));
    history[0]={};
    Body body{};
    Sole feet[2]{};
    // Scale all reference moments by stature²: a .34 × .73 × .22 m
    // trunk/head box and two .68 m arms at 1.70 m, each arm 5% of mass.
    const double inertia=model.riderMass*sq(height/1.70);
    const double armInertia=.10*inertia, core=.578*inertia/12;
    const double pitch=core*(sq(.73)+sq(.22)), yaw=core*(sq(.34)+sq(.22)), bank=core*(sq(.34)+sq(.73));
    // Integrate L/I with postural return (220 ms). Limit angular speed
    // smoothly so a brief contact spike can't whip the arms around.
    const double memory=exp(-step/220.0);
    auto advance=[memory](double previous,double L,double I) {
        return memory*previous+(1-memory)*.22*4*tanh(L/(4*I));
    };
    // Anticipate board motion one response time ahead. Filter the error
    // so hands don't snap on a contact impulse or chase deck spin.
    const double response=.11, blend=1-exp(-step/(1000*response));
    for (int i=1;i<=count;i++) {
        const double t=min(stop,(i-.5)*step);
        const Frame& f=model.at(t);
        seedAt(body,feet,f,t,true);
        const Sample& prev=history[i-1];
        Sample& sample=history[i];
        const double dx=f.riderX-f.x+response*(f.riderVx-f.vx);
        const double dz=f.riderZ-f.z+response*(f.riderVz-f.vz);
        sample.dx=prev.dx+blend*(dx-prev.dx);
        sample.dz=prev.dz+blend*(dz-prev.dz);
        const double open=spread(t,opening(t),absorption(t));
        const double down=-.68*cos(open), out=.68*sin(open);
        // The two lateral offsets cancel in the centroid. Remove the shared
        // vertical offset's orbital term to match spin about the upper COM.
        const double x=armInertia*(moment(.20,down)-.10/.678*(.20+down/2)*(.20+swing*down/2));
        const double y=armInertia*moment(.18,out);
        sample.x=advance(prev.x,body.upperSpin.x,pitch+x);
        sample.y=advance(prev.y,body.upperSpin.y,yaw+y);
        sample.z=advance(prev.z,body.upperSpin.z,bank+x+y);
    }
}

Upper armMotion(double time,const Body& body) {
    using namespace arms;
    Upper upper{};
    V& across=upper.across;
    V& up=upper.up;
    V& left=upper.left;
    V& right=upper.right;
    // The upper mass includes both arms; it isn't a point on the spine.
    // Hinge a fifth of the mean knee bend (up to 30° at full tuck).
    // Use level hip heading so hiking one hip doesn't tip the chest.
    const Leg& a=body.legs[0];
    const Leg& b=body.legs[1];
    across.subVectors(a.hip,b.hip).setY(0).normalize();
    // Approach with the chest open to the obstacle. Turn before hinging
    // so shoulders stay level, then unwind into the smaller riding twist.
    const double heading=atan2(model.direction*across.x,-model.direction*across.z);
    const double opened=opening(time);
    const double turnShare=model.trick==2 ? .54 : .46;
    across.applyAxisAngle(Y,(1-opened)*clamp(turnShare*heading,-.76,.76));
    // The bent scoop knee doesn't imply the torso is still crouching.
    const double hinge=.10*(a.flex+b.flex)*(model.trick>=4 ? 1-.25*opened : 1);
    const double forward=sin(hinge);
    up.set(-across.z*forward,cos(hinge),across.x*forward);
    const double fold=absorption(time), weight=1-fold;
    const double relax=model.landing ? ease((time-model.landing->rolling)/model.landing->rise) : 0;
    const double open=(1-relax)*spread(time,opened,fold)+.32*relax;
    const double out=sin(open), down=-cos(open);
    left.copy(across).multiplyScalar(out).setY(down);
    right.copy(across).multiplyScalar(-out).setY(down);
    if (model.trick<4 && opened<1) {
        // Sweep behind the shoulder and outside the knee, not across the
        // lap. Rear means trailing in travel, not necessarily popping.
        const double rear=-model.direction*model.settings.hand;
        V& trailing=rear==1 ? left : right;
        const V facing(-across.z,0,across.x);
        trailing.addScaledVector(across,rear*.32*(1-opened)).addScaledVector(facing,-.36*(1-opened)).normalize();
    }
    Q rotation;
    // Counter the outward heel stroke with the shoulders rather than
    // reaching both hands across the guide knee. Unwind as the hips rise.
    const double turn=model.trick==3 ? mix(-.35,.25,relax) : .25;
    rotation.setFromAxisAngle(up,opened*turn*heading);
    across.applyQuaternion(rotation);
    left.applyQuaternion(rotation);
    right.applyQuaternion(rotation);

    // World-axis turns already have the correct sign in either stance.
    // Recover through knee absorption; no integrated history is needed
    // after roll-away or carried across playback seeks.
    if (!weight) {
        articulate(upper,a,b,1-relax);
        return upper;
    }
    const double u=time/step;
    const int index=int(floor(u));
    const double f=u-index;
    const Sample& first=history[index];
    const Sample& next=history[index<count ? index+1 : count];
    auto angle=[f](double a,double b,double limit) {
        return limit*tanh(((1-f)*a+f*b)/limit);
    };
    const double x=weight*angle(first.x,next.x,.23);
    const double y=weight*angle(first.y,next.y,.49);
    const double z=weight*angle(first.z,next.z,.32);
    rotation.setFromEulerYXZ(x,y,z);
    across.applyQuaternion(rotation); up.applyQuaternion(rotation);
    rotation.setFromEulerYXZ(swing*x,swing*y,swing*z);
    left.applyQuaternion(rotation); right.applyQuaternion(rotation);
    const double dx=(1-f)*first.dx+f*next.dx, dz=(1-f)*first.dz+f*next.dz;
    // Bound the extra swing and fade it with the landing reaction.
    V correction(dz,0,-dx);
    correction.multiplyScalar(opened*weight*.55/hypot(.23,dx,dz));
    counterbalance(upper,left,1,correction);
    counterbalance(upper,right,-1,correction);
    articulate(upper,a,b,opened);
    return upper;
}
} // namespace rider
