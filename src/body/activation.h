#pragma once
#include "actuation.h"
#include "trajectory.h"

namespace rider::activation {
// Exact constant-excitation steps for da/dt=(u-a)/tau. Time scales:
// https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/53090590/First-Order+Activation+Dynamics
constexpr double recruit=10,relax=40,effort=.01;
struct Rates {
    double on,off;
    Rates(double dt):on(1-exp(-dt/recruit)),off(1-exp(-dt/relax)) {}
};
struct Muscle {
    double excitation,activity;
    void advance(double old,const Rates& rates) {
        activity=mix(old,excitation,excitation>old ? rates.on : rates.off);
    }
};
struct Pair {
    Muscle agonist,antagonist;
    double required,positive,negative;
    double error() const {
        return required-positive*agonist.activity+negative*antagonist.activity;
    }
};
// One signed knee hinge, three ankle and three hip coordinates per leg.
// Keep excitations between linearizations, never between meshes or trials.
constexpr int channels=7,first=1;
constexpr double hipPeak=180;
static double peak[channels];
static Pair groups[2*channels][maxTime+1];
static int last;

// Backpropagate both the gradient and a curvature bound. Each activity
// is a convex combination of earlier excitations, so the absolute row
// sum of the moment Jacobian is at most positive + negative. Applying
// |J|^T to that bound scales the step even as dt and capacity change.
struct Adjoint {
    double gradient,curvature;
    double descend(Muscle& m,double slope,double error,double bound,const Rates& rates) {
        gradient+=slope*error;
        curvature+=abs(slope)*bound;
        const double gain=m.excitation>m.activity ? rates.on : rates.off;
        const double step=(gain*gradient+effort*m.excitation)/(gain*curvature+effort);
        gradient*=1-gain;
        curvature*=1-gain;
        const double old=m.excitation;
        m.excitation=clamp(old-.7*step,0,1);
        return abs(m.excitation-old);
    }
};
static void fit(int pass) {
    if (first>last) return;
    const Rates rates(trajectory::dt);
    for (auto& axis:groups) {
        // The rider is supporting a load before the first stencil. Seed
        // with the minimum-cost steady hold, not a fictitious toe-off.
        auto hold=[](double demand,double capacity) {
            return clamp(demand*capacity/(sq(capacity)+effort),0,1);
        };
        if (!pass) for (int i=first;i<=last;i++) {
            Pair& p=axis[i];
            p.agonist.excitation=hold(p.required,p.positive);
            p.antagonist.excitation=hold(-p.required,p.negative);
        }
        const Pair& start=axis[first];
        const double initialA=hold(start.required,start.positive),initialB=hold(-start.required,start.negative);
        // The interval factor dt multiplies both squared costs and cancels
        // in the step. Relaxation and recruitment still run in real time.
        int remaining=pass ? 4 : 12;
        for (;;) {
            double a=initialA,b=initialB;
            for (int i=first;i<=last;i++) {
                Pair& p=axis[i];
                p.agonist.advance(a,rates);
                p.antagonist.advance(b,rates);
                a=p.agonist.activity;
                b=p.antagonist.activity;
            }
            if (!remaining--) break;
            Adjoint da{},db{};
            double change=0;
            for (int i=last;i>=first;i--) {
                Pair& p=axis[i];
                const double error=p.error(),bound=p.positive+p.negative;
                change=max(change,da.descend(p.agonist,-p.positive,error,bound,rates),
                    db.descend(p.antagonist,p.negative,error,bound,rates));
            }
            if (change<.0001) remaining=0;
        }
    }
}

// The same pelvis-relative Rx(-flexion) Rz(abduction) Ry(axial) sequence
// as the hip envelope. Positive sagittal effort extends the thigh.
struct Hip {
    V angle,axis[3];
    void capture(const Link& leg) {
        const double side=leg.i ? -1 : 1;
        const Q q=Q(pose.pelvis).invert().multiply(leg.upper);
        const V up=V(Y).applyQuaternion(q);
        angle.set(atan2(up.z,up.y),side*asin(clamp(-up.x,-1,1)),
            side*atan2(V(Z).applyQuaternion(q).x,V(X).applyQuaternion(q).x));
        axis[0]=V(X).applyQuaternion(pose.pelvis);
        axis[1]=V(0,-up.z,up.y).setLength(side).applyQuaternion(pose.pelvis);
        axis[2]=V(Y).applyQuaternion(leg.upper).multiplyScalar(side);
    }
};

// The limb geometry, pressure wrench and eliminated root translation are
// the ones used for the whole-rider centroid and inverse dynamics.
constexpr int width=trajectory::maxJoints;
struct Endpoints { V hip,knee,ankle,toe; };
struct Knot : actuation::Limb {
    actuation::Ankle joint;
    Hip socket;
    V hinge;
    Endpoints delta[width];
    void capture(const Link& leg,const Frame& frame,bool differentiate) {
        const V origin(frame.x,0,frame.z);
        hip=V(pose.root).add(leg.offset).add(origin);
        knee=V(hip).add(leg.thigh);
        heel=ankle=V(knee).add(leg.shin);
        const V foot=V(leg.rig.toe).applyQuaternion(leg.foot);
        toe=V(ankle).add(foot);
        flex=leg.flex.value;
        joint.capture(leg);
        socket.capture(leg);
        actuation::contact(*this,frame,leg.i,origin);
        if (!differentiate) return;
        for (int j=0;j<leg.chain.length;j++) {
            const Param& p=*leg.chain[j];
            const V thigh=V(p.axis).cross(leg.thigh);
            const V shin=(&p==&leg.flex) ? V() : V(p.axis).cross(leg.shin);
            const V tip=j<leg.boot.length ? V(p.axis).cross(foot) : V();
            // Root translation is eliminated by the whole-rider COM.
            Endpoints& d=delta[j];
            d.hip=V(thigh).multiplyScalar(-projection::thighLoad)
                .addScaledVector(shin,-projection::shinLoad).addScaledVector(tip,-footShare/2);
            d.knee=V(d.hip).add(thigh);
            d.ankle=V(d.knee).add(shin);
            d.toe=V(d.ankle).add(tip);
        }
    }
};
static Knot ring[2*accelerationStep+1][2];

static void demand(int t,const Knot& a,const Knot& b,const Knot& c,const actuation::Moments& m,int side) {
    using namespace actuation;
    const auto& s=model.settings;
    const double rate=500./trajectory::dt;
    auto set=[&](int axis,double required,double positive,double negative) {
        Pair& pair=groups[side*channels+axis][t];
        pair.required=required/peak[axis];
        pair.positive=positive/peak[axis];
        pair.negative=negative/peak[axis];
    };
    const double speed=(a.flex-c.flex)*rate;
    set(0,m.extension,strength(b.flex,speed,s.kneeTorque,extension,0,1.8),
        strength(b.flex,-speed,s.kneeTorque,flexion,0,1.8));
    const V ankleRate=V(c.joint.angle).sub(a.joint.angle).multiplyScalar(rate);
    const AnkleLoad load(b.joint.angle,ankleRate,s.ankleTorque);
    const V moment=b.joint.resolve(m.ankle).add(load.preload);
    for (int j=0;j<3;j++) set(j+1,moment[j],load.positive[j],load.negative[j]);

    // Match the drive's hip peak. For unmeasured transverse motions
    // assume symmetric flexor strength with an optimum at neutral.
    // Stop at the fitted half-torque speed: extrapolating the hip
    // curves to the dynamometer's top speed gives negative capacity.
    constexpr Curve transverse{hipFlexion.ratio,hipFlexion.k,0,hipFlexion.a,hipFlexion.b,hipFlexion.e};
    const V velocity=V(c.socket.angle).sub(a.socket.angle).multiplyScalar(rate);
    for (int j=0;j<3;j++) {
        auto capacity=[&](const Curve& curve,double speed) {
            const double v=clamp(speed,-curve.b,curve.b);
            return j ? strength(b.socket.angle[j],v,hipPeak,curve,-pi/2,pi/2)
                : strength(-b.socket.angle.x,v,hipPeak,curve,-.5,1.3);
        };
        set(j+4,m.hip.dot(b.socket.axis[j]),capacity(j ? transverse : hipExtension,velocity[j]),
            capacity(j ? transverse : hipFlexion,-velocity[j]));
    }
}

// A 10 ms acceleration is the triangular average of local second
// differences. Apply that filter's transpose to the mismatch, holding
// axes and lever arms locally fixed. Bound the curvature with the sum
// of squared local changes to stay inside the existing three-pose band.
static void feedback(int t,int step,int span,const Link& leg) {
    const int side=leg.i,size=leg.chain.length;
    const Knot* knots[]={&ring[(t-1)%span][side],&ring[t%span][side],&ring[(t+1)%span][side]};
    const Knot& b=*knots[1];
    const V thigh=V(b.knee).sub(b.hip),shin=V(b.ankle).sub(b.knee),foot=V(b.toe).sub(b.ankle);
    const double inertia=model.riderMass*sq(1000./trajectory::dt);
    const int from=max(step,t-step+1),to=min(last+1-step,t+step-1);
    for (int j=0;j<channels;j++) {
        const Pair* pairs=groups[side*channels+j];
        double error=0;
        for (int u=from;u<=to;u++) error+=(step-abs(u-t))*pairs[u].error();
        const V& axis=!j ? b.hinge : j<4 ? b.joint.axis[j-1] : b.socket.axis[j-4];
        // Consistent mass matrix for the rods distal to this axis.
        const V upper=j>=4 ? V(axis).cross(thigh) : V();
        const V lower=!j || j>=4 ? V(axis).cross(shin) : V();
        const V tip=V(axis).cross(foot).multiplyScalar(footShare/6);
        const V h=V(upper).multiplyScalar(thighShare/6);
        const V k=V(upper).multiplyScalar(thighShare/3+shinShare/2).addScaledVector(lower,shinShare/6);
        const V a=V(upper).multiplyScalar((shinShare+footShare)/2)
            .addScaledVector(lower,shinShare/3+footShare/2).add(tip);
        const V p=V(upper).add(lower).multiplyScalar(footShare/2).addScaledVector(tip,2);
        double jac[3*width];
        for (int knot=0;knot<3;knot++) {
            const double scale=(knot==1 ? -2 : 1)*inertia/peak[j];
            for (int col=0;col<size;col++) {
                const Endpoints& d=knots[knot]->delta[col];
                jac[knot*size+col]=scale*(h.dot(d.hip)+k.dot(d.knee)+a.dot(d.ankle)+p.dot(d.toe));
            }
        }
        trajectory::chainRow((t-1)*params.length,leg.chain[0]->index,size,jac,error/sq(step),.00006);
    }
}

static void capture(int i,int pass,const Frame& frame) {
    using namespace actuation;
    static double pull,response;
    const int dt=trajectory::dt;
    if (!i) {
        // Normalize the load and its Jacobian by the same isometric peak.
        peak[0]=model.settings.kneeTorque;
        peak[1]=model.settings.ankleTorque;
        peak[2]=peak[1]*invertor.ratio;
        peak[3]=peak[1]*rotator.ratio;
        peak[4]=hipPeak;
        peak[5]=peak[6]=hipPeak*hipFlexion.ratio;
        last=model.finish/dt-1;
        pull=0;
        response=1-exp(-dt/8.);
    }
    // Exclude only incomplete stencils, not pressure transitions.
    if (first>last || i>last+1) return;
    const int step=min((last+1)/2,max(1,accelerationStep/dt)),span=2*step+1;
    for (const Link& leg:pose.links) ring[i%span][leg.i].capture(leg,frame,pass!=0);
    if (i<2*step) return;
    const int mid=i-step;
    const Dynamics dynamics(model.riderMass,step*dt);
    // Use one-sided accelerations at the ends, just as in jointDemand.
    for (int t=mid==step ? first : mid;t<=(i==last+1 ? last : mid);t++) {
        Knot* pair=ring[t%span];
        Moments loads[2];
        for (int j=0;j<2;j++) {
            loads[j]=dynamics.solve<true>(ring[(mid-step)%span][j],ring[mid%span][j],ring[i%span][j],pair[j]);
            pair[j].hinge=loads[j].axis;
        }
        if (model.refine) pull=shareGrip(t*dt,pair,loads,pull,t==first ? 1 : response);
        for (int j=0;j<2;j++) demand(t,ring[(t-1)%span][j],pair[j],ring[(t+1)%span][j],loads[j],j);
    }
    // All demands touching this local acceleration are now available.
    // Evaluate the previous fit's activities at the new capacities.
    if (pass) for (int t=mid-step+1;t<=(i==last+1 ? last : mid-step+1);t++)
        for (const Link& leg:pose.links) feedback(t,step,span,leg);
}
}
