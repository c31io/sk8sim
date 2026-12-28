#pragma once
#include "core.h"

namespace rider {
// Adapted Kim–Roberts model (Koelewijn et al., Eqs 6–8):
// https://pmc.ncbi.nlm.nih.gov/articles/PMC6750598/
// Joules per interval. Eccentric braking costs energy; it cannot cancel
// effort at a different joint. No basal cost or unobservable co-contraction.
// Fixed UR extension speeds (rad/s) from Tables 2–3 of
// https://pmc.ncbi.nlm.nih.gov/articles/PMC5260637/ replace gait-cycle
// maxima so pausing a trial can't change the cost of a hold.
extern "C" __attribute__((export_name("activeEnergy")))
double activeEnergy(double moment,double work,double speed,double seconds) {
    return .054*speed*moment*seconds+(work>=0 ? 1.283*work : -.423*work);
}

namespace actuation {
struct Joint { V local; Q rotation; V moment; };
struct Motion {
    double flex,extension,elbow,flexion;
    Joint hip,ankle,shoulder;
};
struct Limb {
    V hip,knee,ankle,heel,toe,pressure,push,couple;
    double flex,bend,bank;
};
// The shin is built from the boot by bend, tilt, twist (X, Z, Y).
// Reverse the relative rotation for the moment on the foot. Positive
// coordinates are plantarflexion, inversion and toe-in on either side.
// These instantaneous axes need not be orthogonal: M·axis is the
// generalized torque conjugate to that coordinate, not a basis change.
struct Ankle {
    V angle,axis[3];
    void capture(const Link& l) {
        const double side=l.i ? -1 : 1;
        angle.set(-l.bend.value,side*l.tilt.value,side*l.twist.value);
        axis[0]=l.bend.axis;
        axis[1]=V(l.tilt.axis).multiplyScalar(-side);
        axis[2]=V(l.twist.axis).multiplyScalar(-side);
    }
    V resolve(const V& moment) const {
        return V(axis[0].dot(moment),axis[1].dot(moment),axis[2].dot(moment));
    }
};
struct Sample: Limb {
    V shoulder,elbow,wrist;
    Motion motion;
    Ankle joint;
};

// Express each link in its moving parent's frame. Rigid travel and rotation
// of the entire skater do not constitute joint motion.
void relative(Joint& joint,const Q& rotation) {
    joint.rotation=rotation;
    joint.local.applyQuaternion(Q(rotation).invert());
}
void bodyMotion(const Pose& rig,const Sole* feet,Sample* pair,const V& origin) {
    const V center=V(rig.root).add(rig.waistArm).add(origin);
    for (int i=0;i<2;i++) {
        const Arm& arm=rig.arms[i];
        Sample& p=pair[i];
        Motion& m=p.motion;
        p.shoulder=V(center).add(arm.socket);
        p.elbow=V(p.shoulder).addScaledVector(arm.upper,rig.humerus);
        p.wrist=V(p.elbow).addScaledVector(arm.fore,rig.forearm);
        p.joint.capture(rig.links[i]);
        m.flex=p.flex;
        m.elbow=arm.upper.angleTo(arm.fore);
        m.shoulder.local=arm.upper;
        relative(m.shoulder,rig.chest);
        m.hip.local.subVectors(p.knee,p.hip).normalize();
        relative(m.hip,rig.pelvis);
        m.ankle.local.subVectors(p.knee,p.ankle).normalize();
        relative(m.ankle,feet[i].quaternion);
    }
}

// Trapezoidal moment times angular displacement. The relative shin
// direction in the shoe gives the opposite sign for ankle rotation.
double cost(const Joint& a,const Joint& b,double speed,double direction=1) {
    V turn=V(a.local).cross(b.local);
    const double s=turn.length();
    if (s) turn.multiplyScalar(atan2(s,a.local.dot(b.local))/s).applyQuaternion(b.rotation);
    const V average=V(a.moment).add(b.moment).multiplyScalar(.5);
    const double load=(a.moment.length()+b.moment.length())*.5;
    return activeEnergy(load,direction*average.dot(turn),speed,.001);
}
constexpr double hipRate=14.1, kneeRate=28.4, ankleRate=12.6, armRate=18.7;
double integrate(const Motion& a,const Motion& b) {
    const double knee=.5*(a.extension+b.extension)*(a.flex-b.flex);
    const double elbow=.5*(a.flexion+b.flexion)*(b.elbow-a.elbow);
    return activeEnergy(.5*(abs(a.extension)+abs(b.extension)),knee,kneeRate,.001)+
        activeEnergy(.5*(abs(a.flexion)+abs(b.flexion)),elbow,armRate,.001)+
        cost(a.ankle,b.ankle,ankleRate,-1)+cost(a.hip,b.hip,hipRate)+cost(a.shoulder,b.shoulder,armRate);
}

void absolute(Limb& p,const Leg& leg,const V& origin) {
    p.hip=V(leg.hip).add(origin);
    p.knee=V(leg.knee).add(origin);
    p.ankle=V(leg.ankle).add(origin);
    p.heel=V(leg.heel).add(origin);
    p.toe=V(leg.toe).add(origin);
    p.flex=leg.flex; p.bend=leg.bend; p.bank=leg.bank;
}
V pressure(const Frame& f,int i) {
    return i ? V(f.rightPointX,f.y+f.rightPointY,f.rightPointZ) : V(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
}
void contact(Limb& p,const Frame& f,int i,const V& origin) {
    p.pressure=pressure(f,i).add(origin);
    if (i) p.push.set(f.rightForceX,-f.right,f.rightForceZ);
    else p.push.set(f.leftForceX,-f.left,f.leftForceZ);
    const double twist=i ? f.rightTwist : f.leftTwist;
    if (twist) {
        const double x=f.qx,y=f.qy,z=f.qz,w=f.qw;
        p.couple.set(2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)).multiplyScalar(twist);
    } else p.couple.set(0,0,0);
}
V hinge(const V& hip,const V& knee,const V& ankle) {
    return V(hip).sub(knee).cross(V(ankle).sub(knee)).normalize();
}

struct Moments {
    V ankle,knee,hip,force,axis;
    double extension;
    void measure(const Limb& leg,const Limb& prev,double* out) const {
        out[0]=abs(extension);
        out[1]=ankle.length();
        // Great-circle angle of the shin in sole coordinates includes banking.
        out[2]=1000*abs(leg.flex-prev.flex);
        const double h=sq(sin((leg.bank-prev.bank)/2))+
            cos(leg.bank)*cos(prev.bank)*sq(sin((leg.bend-prev.bend)/2));
        out[3]=2000*asin(sqrt(min(1,h)));
        const V shin=V(leg.ankle).sub(leg.knee);
        const double length=shin.length();
        out[4]=force.length();
        out[5]=force.dot(shin)/length;
        out[6]=V(shin).cross(force).length()/length;
    }
};
struct Dynamics {
    double mass,scale;
    Dynamics(double mass,double step):mass(mass),scale(sq(1000/step)) {}

    // Absolute endpoint accelerations, including motion of the tracking
    // origin. Recruiting the hip uses the same distal wrench as playback
    // without having to capture shoulders and arms on the planning mesh.
    template<bool fullLeg=false,class State>
    Moments solve(const State& a,const State& b,const State& c,auto& leg) const {
        auto accelerate=[&](auto k) {
            V acc=V(a.*k).sub(b.*k).add(V(c.*k).sub(b.*k)).multiplyScalar(scale);
            acc.y+=9.81;
            return acc;
        };
        const V ak=accelerate(&Limb::knee),aa=accelerate(&Limb::ankle);
        const V ah=accelerate(&Limb::heel),at=accelerate(&Limb::toe);
        // Stored push is shoe on board. Subtracting board on shoe therefore
        // ADDS the stored moment, including the tangential grip impulse.
        V moment=V(leg.pressure).sub(leg.ankle).cross(leg.push).add(leg.couple);
        // Integrate (r-joint) × (a-g) along a uniform rod. Both r and a
        // vary linearly; the cross terms carry its spin inertia.
        auto rod=[&](const V& joint,const V& x,const V& y,const V& ax,const V& ay,double share) {
            const double m=mass*share/6;
            moment.addScaledVector(V(x).sub(joint).cross(V(ax).multiplyScalar(2).add(ay)),m);
            moment.addScaledVector(V(y).sub(joint).cross(V(ay).multiplyScalar(2).add(ax)),m);
        };
        rod(leg.ankle,leg.heel,leg.toe,ah,at,footShare);
        Moments result{};
        result.ankle=moment;

        // Shank on foot = m(a_COM - g) - board on foot. Resolve in the
        // moving shin frame: positive toward the ankle means compression.
        const V force=V(ah).add(at).multiplyScalar(mass*footShare/2).add(leg.push);
        result.force=force;
        const V shinArm=V(leg.ankle).sub(leg.knee);
        moment.add(V(shinArm).cross(force));
        rod(leg.knee,leg.knee,leg.ankle,ak,aa,shinShare);
        result.axis=hinge(leg.hip,leg.knee,leg.ankle);
        result.extension=moment.dot(result.axis);
        result.knee=moment;
        if constexpr (fullLeg) {
            // Carry the full distal wrench to the hip before adding thigh
            // inertia. Only the knee itself is a one-axis hinge.
            const V reaction=V(force).addScaledVector(ak,mass*shinShare/2).addScaledVector(aa,mass*shinShare/2);
            const V hip=accelerate(&Limb::hip);
            moment.add(V(leg.knee).sub(leg.hip).cross(reaction));
            rod(leg.hip,leg.hip,leg.knee,hip,ak,thighShare);
            result.hip=moment;
        }
        if constexpr (requires { leg.motion; }) {
            Motion& m=leg.motion;
            const V shoulder=accelerate(&Sample::shoulder),elbow=accelerate(&Sample::elbow),wrist=accelerate(&Sample::wrist);
            constexpr double forearm=armShare*(1-upperFraction);
            moment.set(0,0,0);
            rod(leg.elbow,leg.elbow,leg.wrist,elbow,wrist,forearm);
            const V upper=V(leg.elbow).sub(leg.shoulder);
            m.flexion=moment.dot(V(upper).cross(V(leg.wrist).sub(leg.elbow)).normalize());
            const V distal=V(elbow).add(wrist).multiplyScalar(mass*forearm/2);
            moment.add(V(upper).cross(distal));
            rod(leg.shoulder,leg.shoulder,leg.elbow,shoulder,elbow,armShare*upperFraction);
            m.shoulder.moment=moment;
        }
        return result;
    }
};

// Opposite forces along the pressure span change neither resultant nor
// moment. The full inverse moments (including inertia) are affine in
// this one scalar. Use the nominal 2:1 knee/ankle strength ratio; a
// weaker user limit must still be able to stop the requested motion.
static double shareGrip(int t,auto* legs,Moments* loads,double previous,double response) {
    const bool landing=model.landing && t>model.land;
    if (!landing && t>=model.snap) return 0;
    const V span=V(legs[0].pressure).sub(legs[1].pressure);
    struct Slope { V hip,ankle; double knee; } slope[2];
    double gradient=0,curvature=0,room=inf;
    for (int i=0;i<2;i++) {
        const Limb& l=legs[i];
        const Moments& m=loads[i];
        room=min(room,-.8*l.push.y-hypot(l.push.x,l.push.z));
        if (room<=0) return 0;
        auto lever=[&](const V& joint) { return V(l.pressure).sub(joint).cross(span); };
        Slope& d=slope[i];
        d={lever(l.hip),lever(l.ankle),lever(l.knee).dot(m.axis)};
        gradient+=(i ? -1 : 1)*(d.hip.dot(m.hip)+d.knee*m.extension+4*d.ankle.dot(m.ankle));
        curvature+=d.hip.lengthSq()+sq(d.knee)+4*d.ankle.lengthSq();
    }
    if (!curvature) return 0;
    // Unload before the commanded snap. An 8 ms response resists abrupt
    // changes of effort, but shrinking friction bounds apply immediately.
    const double u=landing ? 1 : ease((model.snap-t)/80);
    const double cap=room/(hypot(span.x,span.z)+.8*abs(span.y));
    const double target=u*clamp(-gradient/curvature,-cap,cap);
    const double pull=t ? clamp(mix(previous,target,response),-u*cap,u*cap) : target;
    for (int i=0;i<2;i++) {
        const double k=i ? -pull : pull;
        const Slope& d=slope[i];
        legs[i].push.addScaledVector(span,k);
        loads[i].hip.addScaledVector(d.hip,k);
        loads[i].force.addScaledVector(span,k);
        loads[i].ankle.addScaledVector(d.ankle,k);
        loads[i].extension+=d.knee*k;
    }
    return pull;
}

// Anderson et al. (2007), Eq. 9 and Table 3, 18–25 F active curves.
// https://pmc.ncbi.nlm.nih.gov/articles/PMC6820133/  Use the shape and
// opposing strength ratio, not an unscaled population torque as a stop.
struct Curve { double ratio,k,optimum,a,b,e; };
constexpr Curve hipExtension{1,.697,1.242,1.567,3.164,.164};
constexpr Curve hipFlexion{.127/.181,.650,-.350,2.136,4.349,.156};
constexpr Curve extension{1,1.187,1.274,1.393,3.623,.173};
constexpr Curve flexion{.080/.159,.873,.635,1.698,4.412,.175};
constexpr Curve plantar{1,1.399,.424,.862,3.109,.189};
constexpr Curve dorsal{.027/.104,1.079,-.302,.864,2.399,.771};

// Descent step on log(1 + (moment / available torque)²) at fixed load
// and speed. Restrict the strength estimate to the dynamometer range;
// a tuck outside it is not evidence that the joint has zero capacity.
double strength(double q,double velocity,double peak,const Curve& curve,double low,double high) {
    const auto& [ratio,k,optimum,a,b,e]=curve;
    const double x=k*(clamp(q,low,high)-optimum);
    const double v=min(8.73,abs(velocity));
    const double hill=(2*a*b+v*(b-3*a))/(2*a*b+v*(2*b-4*a));
    return peak*ratio*cos(x)*hill*(velocity<0 ? 1+e*v : 1);
}
double adjust(double q,double velocity,double moment,double peak,const Curve& curve,double low,double high) {
    const double capacity=strength(q,velocity,peak,curve,low,high);
    const double effort=sq(moment)/(sq(moment)+sq(capacity));
    return -.025*effort*curve.k*tan(curve.k*(clamp(q,low,high)-curve.optimum));
}

// Maciel et al. (2022), mean inversion/eversion relative to plantar
// torque. For the unmeasured axial reserve assume 15% in either direction.
// Reuse the shortening/braking curve shape; side and twist moments peak
// at neutral and fall with excursion, not with world-space shoe heading.
constexpr Curve invertor{34.8/140.2,1.399,0,.862,3.109,.189};
constexpr Curve evertor{29.9/140.2,1.399,0,.862,3.109,.189};
constexpr Curve rotator{.15,.862,0,.862,3.109,.189};
struct AnkleLoad {
    V preload,positive,negative;
    // Restoring torque is -dU/dq. Add the gradient to inverse dynamics
    // to get the active demand. Roy et al. (2011), Fig. 4, young healthy
    // slopes in N m/rad. Assume weak reciprocal coupling: add
    // 3 (toe-in - inversion/2)^2 - 2 plantar inversion to the energy.
    static V elastic(const V& q,const V& delta) {
        const double twist=6*(delta.z-.5*delta.y);
        return V((q.x>0 ? 18.14 : 30.13)*delta.x-2*delta.y,
            (q.y>0 ? 19.7 : 28.19)*delta.y-2*delta.x-.5*twist,twist);
    }
    AnkleLoad(const V& q,const V& v,double peak) {
        preload=elastic(q,q);
        positive.set(strength(-q.x,v.x,peak,plantar,-.6,.5),
            strength(q.y,v.y,peak,invertor,-pi/6,pi/6),strength(q.z,v.z,peak,rotator,-pi/3,pi/3));
        negative.set(strength(-q.x,-v.x,peak,dorsal,-.6,.5),
            strength(q.y,-v.y,peak,evertor,-pi/6,pi/6),strength(q.z,-v.z,peak,rotator,-pi/3,pi/3));
    }
    double capacity(int j,double sign) const { return sign>=0 ? positive[j] : negative[j]; }
    V fractions(V moment) const {
        moment.add(preload);
        for (int j=0;j<3;j++) moment[j]/=capacity(j,moment[j]);
        return moment;
    }
    // Jacobian of one fraction wrt the three anatomical coordinates at
    // fixed world moment and contraction rates. Rotating a proximal axis
    // changes all downstream projections; q is foot relative to shin.
    V derivative(const Ankle& joint,const V& turn,int j,double e) const {
        const V& q=joint.angle;
        V slope{};
        slope[j]=1;
        slope=elastic(q,slope);
        for (int a=0;a<j;a++) slope[a]-=joint.axis[a].dot(turn);
        slope.divideScalar(capacity(j,e));
        const Curve& curve=j==0 ? (e>=0 ? plantar : dorsal) : j==1 ? invertor : rotator;
        const double angle=j ? q[j] : -q.x;
        if (j || (angle>-.6 && angle<.5))
            slope[j]+=(j ? e : -e)*curve.k*tan(curve.k*(angle-curve.optimum));
        return slope;
    }
};
// Freeze the reference motion, not its effort. Each shooting trial changes
// both the pressure lever and the force acting on it, including before pop.
struct Support {
    V knee,ankle,axis,lateral;
    double kneeInertia,ankleInertia,extend,flex,point,raise;

    void capture(const Sample& leg,const Limb& prev,const Frame& f) {
        const auto& s=model.settings;
        axis=hinge(leg.hip,leg.knee,leg.ankle);
        lateral.set(1,0,0).applyQuaternion(leg.motion.ankle.rotation);
        kneeInertia=leg.motion.extension-V(leg.pressure).sub(leg.knee).cross(leg.push).dot(axis);
        ankleInertia=V(leg.motion.ankle.moment).sub(V(leg.pressure).sub(leg.ankle).cross(leg.push)).dot(lateral);
        const V com(f.riderX,f.riderY,f.riderZ);
        knee.subVectors(leg.knee,com);
        ankle.subVectors(leg.ankle,com);
        const double k=1000*(prev.flex-leg.flex),a=1000*(prev.bend-leg.bend);
        extend=strength(leg.flex,k,s.kneeTorque,extension,0,1.8);
        flex=strength(leg.flex,-k,s.kneeTorque,flexion,0,1.8);
        point=strength(leg.bend,a,s.ankleTorque,plantar,-.6,.5);
        raise=strength(leg.bend,-a,s.ankleTorque,dorsal,-.6,.5);
    }
    void effort(const Frame& f,double* out) const {
        V pad=pressure(f,1).add(V(f.x-f.riderX,-f.riderY,f.z-f.riderZ));
        V force(f.rightForceX,-f.right,f.rightForceZ);
        const double k=kneeInertia+V(pad).sub(knee).cross(force).dot(axis);
        const double a=ankleInertia+pad.sub(ankle).cross(force).dot(lateral);
        out[0]=k/(k>=0 ? extend : flex);
        out[1]=a/(a>=0 ? point : raise);
    }
};
static Support drive[maxTime+1];
} // namespace actuation

// Direct entry points use the same rods and interval work as playback.
extern "C" __attribute__((export_name("ankleResponse")))
void ankleResponse(double peak,const V* input,V* out) {
    const actuation::AnkleLoad load(input[0],input[1],peak);
    out[0]=load.fractions(input[2]);
    out[1]=V(load.preload).negate();
    out[2]=load.positive;
    out[3]=load.negative;
}
static_assert(sizeof(actuation::Motion)==34*sizeof(double));
static_assert(sizeof(actuation::Limb)==27*sizeof(double));
extern "C" __attribute__((export_name("energyIntegrator")))
double energyIntegrator(const actuation::Motion* pair) {
    return actuation::integrate(pair[0],pair[1]);
}
extern "C" __attribute__((export_name("inverseDynamics")))
void inverseDynamics(double mass,double step,const actuation::Limb* states,double* out) {
    const auto load=actuation::Dynamics(mass,step).solve(states[0],states[1],states[2],states[3]);
    load.measure(states[3],states[4],out);
}

// Sagittal preconditioner for the first coarse passes. Evaluate projected
// links with the same ankle-to-toe mass rod as the centroid constraint.
// The loaded flick itself has three task-space rows on both meshes.
void poseEffort(const Pose& rig,const Frame& frame,int knot,double* path,int start,double dt,const V& footOffset) {
    using namespace actuation;
    struct Projected: Limb { V lateral; };
    static Projected ring[3][2]{};
    const Dynamics dynamics(model.riderMass,dt);
    const V origin(frame.x,0,frame.z);
    const Settings& settings=model.settings;
    for (const Link& l:rig.links) {
        const int i=l.i;
        Projected& p=ring[knot%3][i];
        p.hip=V(rig.root).add(l.offset).add(origin);
        p.knee=V(p.hip).add(l.thigh);
        p.ankle=V(p.knee).add(l.shin);
        p.heel=p.ankle;
        p.toe=footOffset;
        if (i) p.toe.x*=-1;
        p.toe.applyQuaternion(l.foot).add(p.ankle);
        p.lateral.set(1,0,0).applyQuaternion(l.foot);
        p.flex=l.flex.value; p.bend=l.bend.value; p.bank=l.tilt.value;
        actuation::contact(p,frame,i,origin);
        if (knot<2) continue;
        const Projected& a=ring[(knot+1)%3][i];
        const Projected& b=ring[(knot+2)%3][i];
        const Moments demand=dynamics.solve(a,b,p,b);
        const double m=demand.extension,n=demand.ankle.dot(b.lateral);
        const double knee=(a.flex-p.flex)*500/dt,ankle=(a.bend-p.bend)*500/dt;
        path[start+l.flex.index]+=adjust(b.flex,m>=0 ? knee : -knee,m,settings.kneeTorque,
            m>=0 ? extension : flexion,0,1.8);
        path[start+l.bend.index]+=adjust(b.bend,n>=0 ? ankle : -ankle,n,settings.ankleTorque,
            n>=0 ? plantar : dorsal,-.6,.5);
    }
}

// Condense the solved skeleton, not a second IK chain. Moving the pressure
// in the COM frame is equivalent to shifting the rider the other way.
// Project both feet, trunk and arms for each column; a blocked joint can
// move the pelvis or leave a gap.
void collocate(int foot,int t,double* supports) {
    using namespace actuation;
    constexpr double h=.002;
    Body body{};
    Sole feet[2]{};
    Limb states[3]{};
    Frame f{};
    // Sample the center last, so its projection supplies the nominal
    // posture as well as the center of the acceleration stencil.
    V rate{};
    Ankle joint{};
    constexpr int order[]={0,2,1};
    for (int j:order) {
        const int ms=t+10*(j-1);
        const Frame& frame=model.at(ms);
        sampleAt(body,feet,frame,ms);
        absolute(states[j],body.legs[foot],V(frame.x,0,frame.z));
        joint.capture(pose.links[foot]);
        if (j==1) f=frame;
        else rate.addScaledVector(joint.angle,j ? 50 : -50);
    }
    // Leave push and couple zero: playback's inverse dynamics then gives
    // the inertial part of the moment. Shooting adds the trial wrenches.
    const Moments out=Dynamics(model.riderMass,10).solve(states[0],states[1],states[2],states[1]);
    out.knee.toArray(supports);
    out.ankle.toArray(supports,3);
    // Keep axes and force-length-velocity curves local to this support.
    // Trial impulses still change the sign and magnitude on every axis.
    const AnkleLoad load(joint.angle,rate,model.settings.ankleTorque);
    for (int j=0;j<3;j++) joint.axis[j].toArray(supports,72+3*j);
    load.preload.toArray(supports,81);
    load.positive.toArray(supports,84);
    load.negative.toArray(supports,87);
    const V pad=pressure(f,foot);
    const Link& link=pose.links[foot];
    V(link.flex.low,link.bend.low,-link.tilt.high).toArray(supports,6);
    V(link.flex.high,link.bend.high,-link.tilt.low).toArray(supports,9);
    double* base=supports+12;
    double* axes[]={nullptr,&f.riderX,&f.riderY,&f.riderZ};
    double* column=base;
    for (double* axis:axes) {
        if (axis) {
            *axis-=h;
            sampleAt(body,feet,f,t);
            *axis+=h;
        }
        const Leg& leg=body.legs[foot];
        // Posture in shooting.h: closure, angles, pressure levers and
        // the actual hinge direction used by inverse dynamics.
        V(leg.ankle).sub(link.rig.ankle).toArray(column);
        V(leg.flex,leg.bend,leg.bank).toArray(column,3);
        V(pad).sub(leg.knee).toArray(column,6);
        V(pad).sub(leg.ankle).toArray(column,9);
        hinge(leg.hip,leg.knee,leg.ankle).toArray(column,12);
        if (axis) for (int k=0;k<15;k++) column[k]=(column[k]-base[k])/h;
        column+=15;
    }
}

// Test every 1 ms interval. The 10 ms acceleration stencil keeps substep
// contact chatter out of the second derivative. Do not filter the shoe
// load or angular displacement. Endpoints use one-sided stencils.
constexpr int jointStride=12,accelerationStep=10;
void jointDemand(double* values) {
    using namespace actuation;
    constexpr int maxStep=accelerationStep,stride=jointStride;
    static const double response=1-exp(-1./8);
    static Sample ring[2*maxStep+1][2]{};
    const int finish=model.finish,step=finish/2<maxStep ? finish/2 : maxStep;
    const int size=2*step+1;
    const Dynamics dynamics(model.riderMass,step);
    Sole feet[2]{};
    Body body{};
    int next=0;
    double pull=0;
    for (int t=0;t<=finish;t++) {
        const int mid=t<step ? step : t>finish-step ? finish-step : t;
        for (;next<=mid+step;next++) {
            const Frame& f=model.at(next);
            sampleAt(body,feet,f,next);
            recordPose(body,feet,next);
            const V origin(f.x,0,f.z);
            Sample* pair=ring[next%size];
            for (int i=0;i<2;i++) {
                absolute(pair[i],body.legs[i],origin);
                actuation::contact(pair[i],f,i,origin);
            }
            bodyMotion(pose,feet,pair,origin);
        }
        Sample* pair=ring[t%size];
        Moments loads[2];
        for (int i=0;i<2;i++)
            loads[i]=dynamics.solve<true>(ring[(mid-step)%size][i],ring[mid%size][i],ring[(mid+step)%size][i],pair[i]);
        if (model.refine) {
            pull=shareGrip(t,pair,loads,pull,response);
            if (pull) storeGrip(t,pair[0].push,pair[1].push);
        }
        for (int i=0;i<2;i++) {
            Sample& leg=pair[i];
            const Sample& prev=ring[(t ? t-1 : 0)%size][i];
            double* out=values+(2*t+i)*stride;
            loads[i].measure(leg,prev,out);
            leg.motion.hip.moment=loads[i].hip;
            leg.motion.ankle.moment=loads[i].ankle;
            leg.motion.extension=loads[i].extension;
            const Ankle& joint=leg.joint;
            const V rate=V(joint.angle).sub(prev.joint.angle).multiplyScalar(1000);
            const AnkleLoad load(joint.angle,rate,model.settings.ankleTorque);
            load.fractions(joint.resolve(leg.motion.ankle.moment)).toArray(out,7);
            out[10]=leg.motion.hip.moment.length();
            out[11]=t ? out[11-2*stride]+integrate(prev.motion,leg.motion) : 0;
            if (!model.refine && !model.settings.legPop && model.end && i==1 && t>=model.snap && t<=model.grips[i].free)
                drive[t].capture(leg,prev,model.at(t));
        }
    }
}
} // namespace rider
