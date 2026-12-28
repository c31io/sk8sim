#pragma once
#include "core.h"

namespace rider {
Model model;
Pose pose;
Controls controls;
Params params;
Tracks tracks;

// Joint centers from the standing 155 cm bind pose, in metres. Physics
// uses the same rig with or without the optional skin installed.
Bind bind;
static void initRig() {
    bind.waist={0,.99741641,.02733454};
    bind.neck={0,1.33101372,-.01090667};
    bind.head={0,1.42102688,-.00325725};
    pose={}; controls={}; params.clear(); tracks.clear();
    for (int i=0;i<2;++i) {
        double s=i ? -1 : 1;
        bind.hip[i]={s*.07326887,.91434131,.00208602};
        bind.knee[i]={s*.07326857,.53658462,.00208626};
        bind.ankle[i]={s*.07330981,.15003759,-.01069557};
        bind.toe[i]={s*.07724285,.05976444,.06199717};
        bind.clavicle[i]={s*.01394896,1.31928216,.00180065};
        bind.shoulder[i]={s*.10121375,1.28061725,-.00193986};
        bind.elbow[i]={s*.26179863,1.1671296,-.02098411};
        bind.wrist[i]={s*.45416055,1.03195359,-.02262564};
        bind.tip[i]={s*.57400248,.96207584,-.02148616};
        Link& l=pose.links[i]; l.i=i;
        l.rig.upper=bind.hip[i].distanceTo(bind.knee[i]);
        l.rig.lower=bind.knee[i].distanceTo(bind.ankle[i]);
        l.rig.offset.subVectors(bind.ankle[i],V(bind.toe[i]).setY(0));
        l.rig.toe.subVectors(bind.toe[i],bind.ankle[i]);
    }
}
void variable(Param& p,double low,double high,double weight) {
    p.low=low; p.high=high; p.weight=weight; p.index=params.length;
    params.push(&p);
}

static bool grounded;
void supported(Body& out,Sole* feet,const Frame& frame,double t) {
    for (int i=0;i<2;++i) {
        Grip& g=model.grips[i];
        g.anchor=V();
        if (grounded || t<=g.free) launch(i,feet[i],frame,t);
        else if (g.seat && t>=g.meet) seat(i,feet[i],frame,t);
        else prior(i,feet[i],frame,t);
    }
    posture(out,feet,frame,t);
    // After touchdown grip takes precedence over the unloaded reach estimate.
    if (model.landing && t>=model.land) for (int i=0;i<2;++i) seat(i,feet[i],frame,t);
}
static void sample(Body& b,Sole* feet,const Frame& frame,double t,bool project) {
    const bool free=project && t>model.release && t<model.land && !frame.left && !frame.right;
    const Frame& f=free ? model.at(t) : frame;
    if (grounded || !flight(b,feet,f,t)) supported(b,feet,f,t);
    // The approximate IK seed can shorten a reach. Restore the contact
    // boundary before solving the full skeleton; never move a loaded pad
    // to accommodate that approximation.
    if (model.end) for (int i=0;i<2;i++) {
        if (t<=model.snap+(i ? model.popWidth : model.overlap)) launch(i,feet[i],f,t);
    }
    if (project) {
        // Unloaded chains follow a change of COM rigidly, without changing
        // the contact projection or solving a new ankle target.
        V delta;
        if (free) delta.set(frame.riderX-frame.x,frame.riderY,frame.riderZ-frame.z).sub(b.center);
        projectBody(b,feet,t);
        if (free && delta.lengthSq()) {
            b.center.add(delta); b.pelvis.add(delta); pose.root.add(delta);
            for (int i=0;i<2;++i) {
                Leg& l=b.legs[i];
                feet[i].position.add(delta);
                l.hip.add(delta); l.knee.add(delta); l.ankle.add(delta); l.heel.add(delta); l.toe.add(delta);
            }
        }
    }
    b.upper=b.center;
    for (int i=0;i<2;++i) {
        Leg& l=b.legs[i];
        if (!project) {
            l.heel.set(0,.035,-.7*model.settings.shoe).applyQuaternion(feet[i].quaternion).add(feet[i].position);
            l.toe.set(0,.035,.26*model.settings.shoe).applyQuaternion(feet[i].quaternion).add(feet[i].position);
        }
        b.upper.addScaledVector(l.hip,-thighShare/2).addScaledVector(l.knee,-(thighShare+shinShare)/2)
            .addScaledVector(l.ankle,-shinShare/2).addScaledVector(l.heel,-footShare/2).addScaledVector(l.toe,-footShare/2);
    }
    b.upper.divideScalar(upperShare);
}

// Integrate r × v along the links about the moving whole-rider COM. The
// measured upper momentum is independent of the desired arm response.
static void momentum(Body& b,const Body& prev,const Body& next,double dt,const Frame& f,bool projected) {
    b.legP=b.legL=b.upperL=V();
    for (int i=0;i<2;++i) {
        const Leg &l=b.legs[i], &p=prev.legs[i], &n=next.legs[i];
        auto rod=[&](V Leg::*start,V Leg::*end,double share) {
            const V a=V().subVectors(l.*start,b.center), c=V().subVectors(l.*end,b.center);
            const V va=V().subVectors(n.*start,p.*start).sub(next.center).add(prev.center).divideScalar(dt);
            const V vc=V().subVectors(n.*end,p.*end).sub(next.center).add(prev.center).divideScalar(dt);
            const double m=model.riderMass*share;
            b.legP.addScaledVector(va,m/2).addScaledVector(vc,m/2);
            b.legL.addScaledVector(V().crossVectors(a,V(va).multiplyScalar(2).add(vc)),m/6);
            b.legL.addScaledVector(V().crossVectors(c,V(vc).multiplyScalar(2).add(va)),m/6);
        };
        rod(&Leg::hip,&Leg::knee,thighShare);
        rod(&Leg::knee,&Leg::ankle,shinShare);
        rod(&Leg::heel,&Leg::toe,footShare);
    }
    if (projected) {
        V weights[9];
        massArms(weights,b.points,pose.humerus/(pose.humerus+pose.forearm));
        for (int j=0;j<9;++j)
            b.upperL.addScaledVector(V().crossVectors(weights[j],V().subVectors(next.points[j],prev.points[j])),model.riderMass/dt);
    }
    b.upperSpin.set(f.riderLx,f.riderLy,f.riderLz).sub(b.legL).add(V().subVectors(b.upper,b.center).cross(b.legP));
    V total=V(f.riderVx,f.riderVy,f.riderVz).multiplyScalar(model.riderMass);
    b.legP.addScaledVector(total,1-upperShare);
    b.upperP.subVectors(total,b.legP);
}
static void measure(Body& b,Sole* feet,const Frame& frame,double t,bool project) {
    Body prev{},next{}; Sole other[2];
    double start=max(0,t-1),stop=min(model.finish,t+1);
    sample(prev,other,model.at(start),start,project);
    if (project) upperPositions(pose,prev.center,prev.points);
    sample(next,other,model.at(stop),stop,project);
    if (project) upperPositions(pose,next.center,next.points);
    sample(b,feet,frame,t,project);
    if (project) upperPositions(pose,b.center,b.points);
    momentum(b,prev,next,(stop-start)/1000,frame,project);
}
void seedAt(Body& b,Sole* feet,const Frame& frame,double t,bool exchange) {
    if (exchange) measure(b,feet,frame,t,false);
    else sample(b,feet,frame,t,false);
}
void sampleAt(Body& b,Sole* feet,const Frame& frame,double t,bool exchange) {
    if (exchange) measure(b,feet,frame,t,true);
    else sample(b,feet,frame,t,true);
}
}
