#pragma once
#include "core.h"
#include "projection.h"
#include "arms.h"
#include "centroid.h"
#include "activation.h"

namespace rider {
namespace projection {
// Project a smoothed trajectory, not the previous displayed pose. A seek
// gets the same bend plane as playback, and the projection at display
// time preserves the mass and contacts even between knots.
// Resolve the pressure transfer on the 5 ms half-step of
// the inverse-dynamics stencil, including when the trucks are leaned.
constexpr int dt=5;
static int last,n;
static const Stroke* scoop;
static double toeOff,focus,meet,guideFlight,toeRelease;
static double driveImpulse[maxTime+1];
static bool catchSupport;
static Body fitBody;
static Sole fitFeet[2];
static double seed[maxParams];
static double* coarse;
static double saved[((maxTime+dt-1)/dt+1)*maxParams];

template<class... P> static List<Param*,7> joints(P&... p) {
    List<Param*,7> result{};
    (result.push(&p),...);
    return result;
}

static void initTracks() {
    // A dimensionless speed fraction and its change over a 21 ms
    // response time. Rotation uses a 6 ms reference interval on either
    // mesh. Use the same proximal, distal and arm rates as energy.
    using namespace actuation;
    const double proximal=.001/sq(.006*hipRate);
    const double distal=.001/sq(.006*kneeRate);
    const double limb=.001/sq(.006*armRate);
    tracks.clear();
    open.axis.copy(Y); swivel.axis.copy(Y);
    tracks.push({&pelvis,nullptr,joints(tuck,open,hike),proximal});
    tracks.push({&chest,nullptr,joints(swivel,hinge,bank),proximal});
    for (Link& l:links) {
        l.flex.rate=.00094*dt*model.settings.kneeSpeed;
        l.tilt.rate=l.bend.rate=.0008*dt*model.settings.ankleSpeed;
        // Relative motion can reverse at the joint even when the two
        // adjacent segments each have a smooth world-space trajectory.
        l.flex.acceleration=.004/sq(.006*kneeRate);
        l.twist.acceleration=l.tilt.acceleration=l.bend.acceleration=.004/sq(.006*actuation::ankleRate);
        auto shank=l.chain;
        --shank.length;
        // Near extension the knee can swivel without moving the ankle.
        tracks.push({nullptr,&l.flex.axis,shank,proximal,hipRate});
        tracks.push({&l.foot,nullptr,joints(l.toe,l.pitch,l.roll),distal});
        tracks.push({&l.upper,nullptr,l.chain,limb});
        tracks.push({&l.lower,nullptr,shank,limb});
        Arm& arm=armPose[l.i];
        tracks.push({&arm.clavicle,nullptr,joints(arm.raise,arm.retract),limb});
        auto& side=steer[l.i];
        const auto rotations=joints(side[0],side[1],side[2]);
        tracks.push({nullptr,&arm.upper,rotations,proximal,hipRate});
        tracks.push({nullptr,&arm.fore,rotations,limb,armRate});
    }
}

static void initSchedule() {
    travel.setFromAxisAngle(Y,model.direction*pi/2);
    ollie=model.trick==1 && model.strike>0;
    flip=(model.trick==2 || model.trick==3) && model.strike>0;
    kick=flip && model.trick==2;
    kickWidth=abs(model.feet[0].x-model.feet[1].x)+.04;
    shove=model.trick>=4;
    scoop=nullptr;
    if (shove) for (const Stroke& p:model.pulses) if (p.scoop) { scoop=&p; break; }
    toeOff=scoop ? model.strike+scoop->width : -1;
    if (model.end && !scoop && !model.settings.legPop) {
        // Use the snap impulse to weight the free toe's follow-through.
        // A continuing sweep still has its own pressure and shear.
        double impulse=0;
        for (int t=model.snap;t<=model.finish && t<model.snap+model.popWidth;t++) {
            impulse+=model.at(t).right;
            driveImpulse[t]=impulse;
        }
    }
    last=(model.finish+dt-1)/dt;
    fitBody={}; fitFeet[0]={}; fitFeet[1]={};
    contact::init();
    n=params.length;
    initTracks();
    // Keep the obstacle in view on approach. As the board comes up,
    // let the head cover most of the angle and the eyes do the rest.
    focus=min(model.focus,(model.release+model.land)/2);
    meet=model.catchTime<0 ? model.land : model.catchTime;
    const Grip& guide=model.grips[0];
    guideFlight=guide.meet-guide.free;
    catchSupport=model.catchTime>=0 && model.landing;
    toeRelease=max(guide.free,model.grips[1].free);
    if (catchSupport) for (Link& l:links) {
        // Reach is specified from the hips, even on a reversed deck.
        const double yaw=(l.i ? -1 : 1)*model.landing->feet[l.i].angle*rad;
        l.across.set(cos(yaw),0,-sin(yaw));
    }
}

// Cache the guide rod's inertial moment for the next trajectory pass.
// The uniform rod starts at the ankle: the two endpoint terms in
// Dynamics::solve reduce to m/2 r × (a(2/3) - g). Match its 10 ms stencil.
static V flickInertia[maxTime+1];
static bool priorFlick;
static void guideInertia(int t,const Frame& frame) {
    constexpr int step=10;
    static V position[2*step+1],lever[2*step+1];
    const Link& l=links[0];
    constexpr int size=2*step+1;
    V& arm=lever[t%size];
    arm.copy(l.rig.toe).applyQuaternion(l.foot);
    V& at=position[t%size];
    at.copy(l.rig.ankle).add(V(frame.x,0,frame.z)).addScaledVector(arm,2./3);
    if (t<2*step) return;
    const int mid=t-step;
    V acc=V(at).add(position[(mid-step)%size]).addScaledVector(position[mid%size],-2).multiplyScalar(sq(1000./step));
    acc.y+=9.81;
    flickInertia[mid].crossVectors(lever[mid%size],acc).multiplyScalar(model.riderMass*footShare/2);
}

static void poseAt(double t,Body& body,Sole* soles,const Frame& frame,const double* initial,double* out=nullptr,int start=0) {
    // The loaded stance already sets the pelvis heading from both
    // feet. Don't counter-turn the waist (and tail) to accommodate
    // the open shoulders. Free that correction as the rider unloads.
    const Landing* landing=model.landing;
    const double rise=landing ? ease((t-landing->rolling)/landing->rise) : 0;
    open.high=26*rad*ease((t-model.snap+100)/100);
    open.low=-open.high;
    if (catchSupport) for (Link& l:links) {
        const Grip& g=model.grips[l.i];
        const double recovery=ease((t-toeRelease)/max(1,g.meet-toeRelease));
        l.tracking=.5*sq(recovery)*(1-rise);
    }
    // As the rider stands, return to the relaxed arm swing with some
    // steering room left for balance.
    const double room=armRange*(1-.90*rise);
    for (auto& side:steer) for (Param& p:side) {
        p.low=-room;
        p.high=room;
    }
    if (ollie || flip) {
        const double distance=abs(t-model.strike);
        // Fade hinge alignment around the transfer.
        const double curvature=flip ? 180 : t<model.strike ? 175 : 290;
        const double d=max(0,distance-1);
        popPhase=max(0,1-d*(1+(flip ? d : distance)/curvature)/(flip ? 180 : 160));
        const double width=max(1,model.popWidth);
        popAlignment=.40*popPhase*ease((t-model.snap-width)/width);
    }
    const double target=model.settings.flickTime;
    followKnot=kick && target>=0 && t==(refining ? target : round(target/dt)*dt);
    if (kick) ready=1-ease((t-model.snap+180)/120);
    const double watch=(model.trick ? .81 : .94)*ease((t-model.snap)/max(1,focus-model.snap))*(1-rise);
    // Use the shear itself, not a unit vector that persists at toe-off.
    if (planning && scoop) acrossPush.set(frame.rightForceZ,0,-frame.rightForceX)
        .multiplyScalar(t>=model.strike && t<toeOff ? (refining ? 1 : .35)/50 : 0);
    popLoad=brace=0;
    if (planning && model.end && t>=model.snap && !scoop && !model.settings.legPop) {
        const double off=model.snap+model.popWidth;
        const double recovery=ease((t-off)/(3*model.popWidth));
        const double load=driveImpulse[round(min(t,off-1))]/model.popWidth;
        brace=.6*(1-recovery)*load/model.settings.ankleTorque;
    }
    armRise=arms::opening(t);
    openingWeight=model.end ? .1*(1-arms::absorption(t)) : 0;
    if (planning && model.end && !model.settings.legPop && t<model.snap+model.popWidth && t<model.strike && frame.right>0) {
        pad.set(frame.rightPointX,frame.y+frame.rightPointY,frame.rightPointZ);
        loadAxis.set(-frame.rightForceX/frame.right,1,-frame.rightForceZ/frame.right);
        popLoad=.12*frame.right/1000*ease((t-model.snap+60)/70);
    }
    const double slide=model.snap+model.overlap;
    if (planning && flip && t>=slide && t<model.grips[0].free && frame.left>0) {
        flickPad.set(frame.leftPointX,frame.y+frame.leftPointY,frame.leftPointZ);
        flickForce.set(frame.leftForceX,-frame.left,frame.leftForceZ);
        flickCouple.copy(Y).applyQuaternion(Q(frame.qx,frame.qy,frame.qz,frame.qw)).multiplyScalar(frame.leftTwist);
        if (priorFlick && t>=10 && t+10<=model.finish) flickCouple.add(flickInertia[int(t)]);
    } else flickForce=V();
    contact::limits(t,body,soles,frame.y,initial,!refining && (planning || out),frame);
    const double free=model.trick==1 ? 0 : clamp(min((t-model.release)/65,
        flip ? ease((meet-t-60)/80) : ease((meet-t)/70)),0,1);
    const double ground=clamp(max((model.snap-t)/100,(t-model.land)/70),0,1);
    solve(body,soles,armMotion(t,body),free,ground,watch,rise,frame.y,initial,out,start);
    if (planning && flip && t>=slide-10 && t<model.grips[0].free+10 && t==floor(t/trajectory::dt)*trajectory::dt)
        guideInertia(int(t),frame);
}

static const Frame& prepare(double t) {
    const Frame& frame=model.at(t);
    seedAt(fitBody,fitFeet,frame,t);
    return frame;
}

static void fit(bool raised) {
    overhead=raised;
    for (Link& l:links) l.flex.weight=.5;
    trajectory::init(last,dt,model.strike);
    coarse=trajectory::path;
    planning=true;
    for (auto& side:steer) for (Param& p:side) p.weight=armMobility;
    // Lower damping as the contacts close. A single step spans the
    // entire trajectory, including both sides of takeoff and touchdown.
    for (pass=0;pass<42;pass++) {
        priorFlick=pass!=0;
        const double weight=.0002*pow(ease((pass-9)/18.0),3);
        for (int i=0;i<=last;i++) {
            const double t=min(i*dt,model.finish);
            const Frame& frame=prepare(t);
            double* knot=coarse+i*n;
            poseAt(t,fitBody,fitFeet,frame,pass ? knot : nullptr,knot,i*n);
            centroid(i*n,frame,fitBody.center,t,weight);
            if (model.settings.activation) activation::capture(i,pass,frame);
            if (pass && pass<5 && t==i*dt) poseEffort(pose,frame,i,coarse,(i-1)*n,dt,footOffset);
        }
        if (model.settings.activation) activation::fit(pass);
        const double decay=pow(.7,pass);
        // Closure and momentum reach full weight at pass 28.
        if (trajectory::advance(.036*decay+.0003,.002*decay+.00004) && pass>=28) break;
    }
    planning=false;
    // Keep the rate-limited hinge close to its fitted angle when
    // closing the last millimetres of contact between samples.
    for (Link& l:links) {
        l.flex.weight=.03;
        for (Param* p:l.boot) p->weight=.08;
        l.tilt.weight=.02;
        l.bend.weight=.04;
    }
    for (auto& side:steer) for (Param& p:side) p.weight=armMobility*.12;
    for (int i=0;i<=last;i++) {
        const double t=min(i*dt,model.finish);
        const Frame& frame=prepare(t);
        double* knot=coarse+i*n;
        poseAt(t,fitBody,fitFeet,frame,knot,knot);
    }
}

static void sample(Body& body,Sole* soles,double time,const Frame& frame) {
    const double s=min(time/dt,last);
    const int i=int(floor(s)), j=i<last ? i+1 : last;
    const double u=s-i;
    const int a=(i ? i-1 : 0)*n, b=(j<last ? j+1 : last)*n;
    const bool cubic=time>model.release+dt && time<model.land-dt;
    for (int k=0;k<n;k++) {
        const double x=coarse[i*n+k], y=coarse[j*n+k];
        seed[k]=cubic ? x+(y-x)*u*u*(3-2*u)+.5*u*(1-u)*((1-u)*(y-coarse[a+k])-u*(coarse[b+k]-x))
            : x*(1-s+i)+y*(s-i);
    }
    contact::join(time,coarse,seed);
    poseAt(time,body,soles,frame,seed);
}

// A nearest-point solve has two disconnected routes around a knee.
// Check between knots too, and choose one route for the whole motion.
static double penetration() {
    double worst=0;
    for (double t=model.release;t<meet;t+=dt/2.0) {
        const Frame& frame=prepare(t);
        sample(fitBody,fitFeet,t,frame);
        for (int i=0;i<2;i++) {
            clearArm(i,6);
            worst=max(worst,-r[6]);
        }
    }
    return worst;
}

// The next trajectory uses the same workspace. Retain only the knots
// needed to compare routes or sample the selected route on a finer mesh.
static void saveCoarse() {
    if (coarse!=saved) __builtin_memcpy(saved,coarse,(last+1)*n*sizeof(double));
    coarse=saved;
}

// A translating contact can carry the far end of the shoe faster than
// the ankle. Limit excess material speed relative to the rider, without
// choosing a heading. The loaded pivot is fixed under boot rotations.
struct RimSpeed {
    V last,derivative[3];
    void fit(int t,const RimPoint& p) {
        const Link& l=links[0];
        V arm=V(p.x*model.settings.shoe,0,p.z*model.settings.shoe).applyQuaternion(l.foot);
        const V point=V(l.ball).add(arm).sub(fitBody.center);
        const V delta=V(point).sub(last);
        last=point;
        arm.sub(V(l.pad).applyQuaternion(l.foot));
        const double length=delta.length();
        double jac[9]={};
        for (int k=0;k<3;k++) {
            jac[k]=-derivative[k].dot(delta);
            derivative[k].crossVectors(l.boot[k]->axis,arm);
            jac[k+3]=derivative[k].dot(delta);
        }
        // Leave margin below knee length times angular speed for the
        // final contact projection. The dense mesh has a 1 ms step.
        if (t>model.snap && length>.009) {
            for (int k=0;k<6;k++) jac[k]/=length;
            trajectory::chainRow((t-1)*n,l.boot[0]->index,3,jac,length-.009,4000);
        }
    }
};

static void fitMotion() {
    fit(false);
    contact::joins(n);
    const double gap=penetration();
    if (gap>.009) {
        saveCoarse();
        fit(true);
        if (penetration()>=gap) coarse=saved;
    }
    // The shooting model only needs the coarse collocation stencil.
    if (!model.refine) return;
    // Interpolation and closure at a non-knot strike can change angular
    // momentum. Re-solve on the inverse-dynamics grid. Let free stations
    // adjust around the pop rather than compensating with ankle rotation.
    saveCoarse();
    trajectory::init(model.finish,1,model.strike);
    double* dense=trajectory::path;
    for (int t=0;t<=model.finish;t++) {
        const Frame& frame=prepare(t);
        sample(fitBody,fitFeet,t,frame);
        for (const Param* p:params) dense[t*n+p->index]=p->value;
    }
    for (Link& l:links) {
        l.flex.weight=.5;
        l.flex.rate/=dt; l.tilt.rate/=dt; l.bend.rate/=dt;
        for (Param* p:l.station) p->weight=.002;
    }
    planning=true;
    refining=true;
    for (int j=0;j<28;j++) {
        priorFlick=j!=0;
        RimSpeed front{},back{};
        for (int t=0;t<=model.finish;t++) {
            const Frame& frame=prepare(t);
            poseAt(t,fitBody,fitFeet,frame,dense+t*n,dense+t*n,t*n);
            centroid(t*n,frame,fitBody.center,t,.16);
            // Carry the accelerating hinge through the change in
            // support. Leave the two-foot catch to the flight solver.
            if (model.settings.legPop && guideFlight>0 && t>model.snap-30 && t<meet) {
                const int k=links[1].flex.index;
                const double* p=dense+t*n+k;
                const double row[]={1,-2,1};
                const double release=ease((t-model.snap+30)/30)*ease((meet-t)/guideFlight*2);
                trajectory::chainRow((t-2)*n,k,1,row,p[0]-2*p[-n]+p[-2*n],2400*release);
            }
            if (model.settings.sliding && t>=model.snap && t<model.grips[0].free) {
                front.fit(t,toe);
                back.fit(t,heel);
            }
            if (model.settings.activation) activation::capture(t,j,frame);
        }
        if (model.settings.activation) activation::fit(j);
        if (trajectory::advance(.003,.01)) break;
    }
    planning=false;
    refining=false;
    for (Link& l:links) {
        l.flex.weight=.009;
        l.tilt.weight=.01;
        l.bend.weight=.012;
    }
}
} // namespace projection

void initBalance() {
    projection::init();
    projection::initSchedule();
    projection::fitMotion();
}

void projectBody(Body& body,Sole* soles,double t) {
    const Frame& frame=model.at(t);
    if (model.refine) projection::poseAt(t,body,soles,frame,trajectory::path+round(t)*params.length);
    else projection::sample(body,soles,t,frame);
    body.pelvis.copy(pose.root);
    for (const Link& l:pose.links) {
        Leg& leg=body.legs[l.i];
        leg.hip.copy(pose.root).add(l.offset);
        leg.knee.copy(leg.hip).add(l.thigh);
        leg.ankle.copy(leg.knee).add(l.shin);
        leg.flex=l.flex.value; leg.bank=-l.tilt.value; leg.bend=l.bend.value;
        leg.heel.copy(leg.ankle);
        leg.toe.copy(l.rig.toe).applyQuaternion(l.foot).add(leg.ankle);
        soles[l.i].position.copy(l.ball);
        soles[l.i].quaternion.copy(l.foot);
    }
}
} // namespace rider
