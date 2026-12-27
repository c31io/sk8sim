#pragma once
#include "actuation.h"
#include "trajectory.h"

namespace rider::activation {
// Lumped agonist/antagonist groups. Exact constant-excitation steps for
// da/dt=(u-a)/tau, with faster recruitment than relaxation. Time scales:
// https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/53090590/First-Order+Activation+Dynamics
constexpr double recruit=10,relax=40;
struct Rates {
    double on,off;
    Rates(double dt):on(1-exp(-dt/recruit)),off(1-exp(-dt/relax)) {}
};
struct Muscle {
    double excitation,activity,gain;
    void advance(double old,const Rates& rates) {
        gain=excitation>old ? rates.on : rates.off;
        activity=mix(old,excitation,gain);
    }
    // The adjoint includes the cost of leaving this group active later,
    // even when the required joint moment has reversed in the meantime.
    double descend(double gradient) {
        excitation=clamp(excitation-.15*(gain*gradient+.01*excitation),0,1);
        return (1-gain)*gradient;
    }
};
struct Pair {
    Muscle agonist,antagonist;
    double required,positive,negative;
    double error() const {
        return required-positive*agonist.activity+negative*antagonist.activity;
    }
};
// The scalar control fits run outside the banded pose solve. Keep the
// excitations between linearizations, never between meshes or attempts.
static Pair groups[4][maxTime+1];
static int first,last;
static void fit(int pass) {
    if (first>last) return;
    const Rates rates(trajectory::dt);
    for (auto& axis:groups) {
        if (!pass) for (int i=first;i<=last;i++) {
            axis[i].agonist.excitation=0;
            axis[i].antagonist.excitation=0;
        }
        // Projected gradient on integrated squared moment mismatch plus
        // squared excitation. The backward sweep allows pre-activation.
        constexpr int iterations=12;
        for (int sweep=0;sweep<=iterations;sweep++) {
            double a=0,b=0;
            for (int i=first;i<=last;i++) {
                Pair& p=axis[i];
                p.agonist.advance(a,rates);
                p.antagonist.advance(b,rates);
                a=p.agonist.activity;
                b=p.antagonist.activity;
            }
            if (sweep==iterations) break;
            double da=0,db=0;
            for (int i=last;i>=first;i--) {
                Pair& p=axis[i];
                const double error=p.error();
                da=p.agonist.descend(da-p.positive*error);
                db=p.antagonist.descend(db+p.negative*error);
            }
        }
    }
}

// Differentiate the dominant inertial term on the same three poses as
// the link acceleration cost. Hold the moment arms, capacities and axes
// fixed for one linearization; re-evaluate them from each new trajectory.
constexpr int width=trajectory::maxJoints;
struct Endpoints { V knee,ankle,toe; };
struct Knot : actuation::Limb {
    actuation::Ankle joint;
    Endpoints delta[width];
    void capture(const Link& leg,const Frame& frame) {
        const V origin(frame.x,0,frame.z);
        hip=V(pose.root).add(leg.offset).add(origin);
        knee=V(hip).add(leg.thigh);
        heel=ankle=V(knee).add(leg.shin);
        const V foot=V(leg.rig.toe).applyQuaternion(leg.foot);
        toe=V(ankle).add(foot);
        flex=leg.flex.value;
        joint.capture(leg);
        actuation::contact(*this,frame,leg.i,origin);
        for (int j=0;j<leg.chain.length;j++) {
            const Param& p=*leg.chain[j];
            const V thigh=V(p.axis).cross(leg.thigh);
            const V shin=(&p==&leg.flex) ? V() : V(p.axis).cross(leg.shin);
            const V tip=j<leg.boot.length ? V(p.axis).cross(foot) : V();
            // Root translation is eliminated by the whole-rider COM.
            Endpoints& d=delta[j];
            d.knee=V(thigh).multiplyScalar(1-projection::thighLoad)
                .addScaledVector(shin,-projection::shinLoad).addScaledVector(tip,-footShare/2);
            d.ankle=V(d.knee).add(shin);
            d.toe=V(d.ankle).add(tip);
        }
    }
};
static Knot ring[3];

static void capture(int i,int pass,const Frame& frame) {
    using namespace actuation;
    const int dt=trajectory::dt;
    if (!i) {
        // Run in from rest well before the flick. Do not reset at any
        // pressure transition. Exclude a shortened final mesh interval.
        first=1+int(max(0,model.snap-5*relax)/dt);
        last=int(min(model.grips[0].meet,model.finish)/dt)-1;
    }
    if (i<first-1 || i>last+1) return;
    const Link& leg=pose.links[0];
    Knot& c=ring[i%3];
    c.capture(leg,frame);
    if (i<=first) return;
    const Knot &a=ring[(i+1)%3], &b=ring[(i+2)%3];
    const Dynamics dynamics(model.riderMass,dt);
    const Moments m=dynamics.solve(a,b,c,b,a);
    const int center=i-1;
    const auto& s=model.settings;
    const double speed=(a.flex-c.flex)*500/dt;
    const V rate=V(c.joint.angle).sub(a.joint.angle).multiplyScalar(500./dt);
    const AnkleLoad load(b.joint.angle,rate,s.ankleTorque);
    const V moment=b.joint.resolve(m.ankle).add(load.preload);
    const V shin=V(b.ankle).sub(b.knee),foot=V(b.toe).sub(b.ankle);
    const double fade=ease((center-first)*dt/relax)*ease((last-center)*dt/relax);
    auto row=[&](int channel,const V& axis,double demand,double plus,double minus,double peak) {
        Pair& pair=groups[channel][center];
        pair.required=demand/peak;
        pair.positive=plus/peak;
        pair.negative=minus/peak;
        // Alternate with the recruitment fit: the previous sweep's
        // activations act through this sweep's length/velocity curves.
        if (!fade || !pass) return;
        const V distal=V(axis).cross(foot).multiplyScalar(footShare/6);
        const V proximal=channel ? V() : V(axis).cross(shin);
        const V knee=V(proximal).multiplyScalar(shinShare/6);
        const V ankle=V(proximal).multiplyScalar(shinShare/3+footShare/2).add(distal);
        const V toe=V(proximal).multiplyScalar(footShare/2).addScaledVector(distal,2);
        const Knot* knots[]={&a,&b,&c};
        double jac[3*width];
        for (int k=0;k<3;k++) {
            const double scale=(k==1 ? -2 : 1)*dynamics.mass*dynamics.scale/peak;
            for (int j=0;j<width;j++) {
                const Endpoints& d=knots[k]->delta[j];
                jac[k*width+j]=scale*(knee.dot(d.knee)+ankle.dot(d.ankle)+toe.dot(d.toe));
            }
        }
        trajectory::chainRow((i-2)*params.length,leg.toe.index,width,jac,pair.error(),.01*fade);
    };
    row(0,hinge(b.hip,b.knee,b.ankle),m.extension,
        strength(b.flex,speed,s.kneeTorque,extension,0,1.8),
        strength(b.flex,-speed,s.kneeTorque,flexion,0,1.8),s.kneeTorque);
    constexpr double relative[]={plantar.ratio,invertor.ratio,rotator.ratio};
    for (int j=0;j<3;j++) row(j+1,b.joint.axis[j],moment[j],load.positive[j],load.negative[j],s.ankleTorque*relative[j]);
}
}
