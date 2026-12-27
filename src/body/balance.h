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
static double toeOff,focus,meet,maxFold,guideFlight,toeRelease;
static double driveImpulse[maxTime+1];
static bool catchSupport,heelCatch;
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

static Track& track(Q& orientation,const List<Param*,7>& chain,double weight,double speed=0,bool brace=false) {
    return tracks.push({&orientation,nullptr,chain,weight,speed,0,brace});
}
static Track& track(V& direction,const List<Param*,7>& chain,double weight,double speed=0,bool brace=false) {
    return tracks.push({nullptr,&direction,chain,weight,speed,0,brace});
}

static void initTracks() {
    // Stabilize the moving links, not just the angle corrections. The
    // pelvis carries the tail socket and the chest carries the gaze.
    tracks.clear();
    const bool heel=flip && !kick;
    open.axis.copy(Y); swivel.axis.copy(Y);
    track(pelvis,joints(tuck,open,hike),shove ? 2.4 : ollie ? .010 : kick ? .030 : flip ? .015 : .006,ollie ? 24 : 0);
    // Resolve the catch impulse across the trunk instead of letting the
    // chest reverse against the braced pelvis on the millisecond mesh.
    track(chest,joints(swivel,hinge,bank),shove ? .13 : ollie ? .012 : .006).fineWeight=shove ? .6 : model.settings.sliding ? .12 : 0;
    for (Link& l:links) {
        l.flex.rate=.00094*dt*model.settings.kneeSpeed;
        // The two ankle coordinates share one angular-speed budget.
        l.tilt.rate=l.bend.rate=.0008*dt*model.settings.ankleSpeed;
        auto shank=l.chain;
        --shank.length;
        List<Param*,7> boot{};
        for (Param* p:l.boot) boot.push(p);
        if (ollie || flip) {
            l.plane=&track(l.flex.axis,shank,0);
            l.reach=&track(l.thigh,l.chain,0);
            l.sole=&track(l.foot,boot,flip ? .008 : .002);
        }
        // Flexion alone misses the knee swinging across the body. Limit
        // both the hinge swivel and thigh turn through a loaded pivot.
        if (shove) {
            track(l.flex.axis,shank,.35,9,true);
            track(l.foot,boot,.025).fineWeight=.12;
        }
        // Brace the long links through the two-foot scoop; the ankle
        // and clavicle must remain free to articulate relative to them.
        track(l.upper,l.chain,shove ? .03 : .003,shove ? 12 : 0,shove);
        track(l.lower,shank,shove ? .19 : .010,0,shove).fineWeight=shove ? .22 : heel ? .12 : 0;
        Arm& arm=armPose[l.i];
        track(arm.clavicle,joints(arm.raise,arm.retract),shove ? .14 : heel ? .08 : .012,shove ? 26 : 0);
        auto rotations=joints(arm.swing,arm.reach);
        for (Param& p:steer[l.i]) rotations.push(&p);
        // Charge both links in world space. Otherwise the elbows can whip
        // through a flick or the arms can counter-swing with zero net spin.
        const double speed=shove ? 10 : flip ? 12 : 0;
        const double weight=shove ? .45 : ollie ? .04 : heel ? .12 : kick ? .06 : .004;
        track(arm.upper,rotations,weight,speed,shove);
        if (flip || shove || ollie) track(arm.fore,rotations,shove ? .25 : heel ? .04 : kick ? .016 : .004,speed,shove);
    }
    // On a continuous grip stroke the knee must track the rolling shoe.
    // Prefer moving the hips early over winding the shin to its stop and
    // forcing the pelvis to turn abruptly when both contacts lock.
    for (Link& l:links) l.twist.weight=model.drag ? .06 : .18;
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
    maxFold=meet+(model.drag ? model.returns[0].width/2 : 0);
    const Grip& guide=model.grips[0];
    guideFlight=guide.meet-guide.free;
    catchSupport=(shove || (flip && !kick)) && model.catchTime>=0 && model.landing;
    heelCatch=catchSupport && flip;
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
    if (heelCatch) {
        // Release the counter-turn at both ends of the trunk. Otherwise
        // the clavicles can keep the shoulders wound up after roll-away.
        open.high*=1-(21.0/26)*rise;
        for (Arm& arm:armPose) {
            arm.retract.low=mix(-35,-5,rise)*rad;
            arm.retract.high=mix(42,5,rise)*rad;
        }
    }
    open.low=-open.high;
    if (catchSupport) for (Link& l:links) {
        const Grip& g=model.grips[l.i];
        // The heel is still driving out during the first half of its
        // flight. A scoop is already returning as the rear toe lets go.
        const double phase=(t-toeRelease)/(g.meet-toeRelease);
        const double recovery=ease(heelCatch ? 2*phase-1 : phase);
        l.tracking=(heelCatch ? 2.8 : .42)*recovery*recovery*(1-rise);
        // Slow the rear boot as the heel catch approaches without
        // welding its orientation to the incoming grip in mid-air.
        if (heelCatch && refining && l.i) {
            l.sole->weight=.06+.12*recovery;
            l.sole->speed=recovery && t<g.meet ? 10 : 0;
        }
    }
    if (shove) for (Param* p:armControls) {
        const double room=1-.90*rise;
        p->high=(p==&swing ? 58 : p==&reach ? 40 : 35)*rad*room;
        p->low=-(p==&swing ? 18 : p==&reach ? 40 : 35)*rad*room;
    }
    const double sweep=kick && guideFlight>0 ? (t-model.release)/guideFlight : 0;
    if (ollie || flip) {
        // In flight, penalize sweeping the knee around the hip and
        // changing its hinge direction independently of flexion.
        const double flight=flip ? .5 : ease((t-model.release)/80)*ease((model.land-t)/80);
        // The knee can swivel at high speed without changing flexion.
        // Dampen the actual hinge direction through release, then ease
        // that cost away as the guide leg reaches its airborne heading.
        for (Link& l:links) {
            const double heading=kick && !l.i ? .06+.68*(1-ease(3.8*sweep)) : ollie ? (refining ? 1.5 : .60) : .06;
            l.plane->weight=(refining && ollie ? .04*(1-flight) : 0)+flight*heading;
            // Carry the thigh smoothly through the heel-to-guide load
            // transfer when refining the much shorter contact intervals.
            l.reach->weight=(ollie ? .145 : refining && heelCatch ? .16 : .08)*flight;
        }
        coordination=flip ? 0 : .16*ease((t-model.release)/160)*ease((model.land-t)/100);
        const double distance=abs(t-model.strike);
        // Fade the hinge alignment and flick style around the transfer.
        const double curvature=flip ? 180 : t<model.strike ? 175 : 290;
        const double d=max(0,distance-1);
        popPhase=max(0,1-d*(1+(flip ? d : distance)/curvature)/(flip ? 180 : 160));
        // The heelflip counterloads an already aligned rear leg. Otherwise
        // let the shoe bank on the tail until the pop pressure unloads.
        const bool heel=flip && !kick;
        const double width=max(1,model.popWidth);
        popAlignment=heel ? popPhase : .40*popPhase*ease((t-model.snap-width)/width);
        bone=model.drag ? 1-ease((abs(t-maxFold)-5)/105) : 0;
    }
    const double target=model.settings.flickTime;
    followKnot=kick && target>=0 && t==(refining ? target : round(target/dt)*dt);
    if (flip) {
        ready=1-ease((t-model.snap+180)/120);
        if (!kick) {
            const Grip& guide=model.grips[0];
            followThrough=ease((t-guide.free)/180);
            flick=ease((t-model.strike+170)/145)*ease((guide.meet-t-95)/155);
        }
    }
    const double watch=(model.trick ? .81 : .94)*ease((t-model.snap)/max(1,focus-model.snap))*(1-rise);
    // Use the shear itself, not a unit vector that persists at toe-off.
    if (planning && scoop) acrossPush.set(frame.rightForceZ,0,-frame.rightForceX)
        .multiplyScalar(t>=model.strike && t<toeOff ? (refining ? 1 : .35)/50 : 0);
    popLoad=brace=0;
    if (planning && model.end && t>=model.snap && !scoop && !model.settings.legPop) {
        const double off=model.snap+model.popWidth;
        const double recovery=ease((t-off)/(3*model.popWidth));
        const double load=driveImpulse[round(min(t,off-1))]/model.popWidth;
        brace=(refining && flip ? 1.4 : .6)*(1-recovery)*load/model.settings.ankleTorque;
    }
    lift=ollie ? .70*ease((t-model.snap+180)/140)*ease((model.strike+105-t)/115) : 0;
    // Keep both hands open through the catch. A scoop can still
    // counter the deck's yaw without driving one hand back down.
    const double armRise=ease((t-model.snap+175)/270);
    minArmSpan=flip && !kick ? .70*(humerus+forearm)*armRise : 0;
    lowArm=flip ? -.35+.31*armRise : -.37+.28*armRise;
    highArm=flip ? -.31+.43*armRise : -.28+.41*armRise;
    const double hold=ease((model.land-t)/150);
    openingWeight=model.end ? hold*(refining ? 1 : shove ? .3 : flip ? .2 : .13) : 0;
    if (planning && model.end && !model.settings.legPop && t<model.snap+model.popWidth && t<model.strike && frame.right>0) {
        pad.set(frame.rightPointX,frame.y+frame.rightPointY,frame.rightPointZ);
        loadAxis.set(-frame.rightForceX/frame.right,1,-frame.rightForceZ/frame.right);
        popLoad=.12*frame.right/1000*ease((t-model.snap+60)/70);
    }
    if (planning && refining && model.settings.legPop) {
        // Resist abrupt changes in rear link and clavicle velocity as
        // support disappears. Leave the catch to the normal flight fit.
        const double brace=ease((meet-t)/max(1,guideFlight));
        for (Track& track:tracks) {
            const auto* q=track.orientation;
            if (q==&armPose[0].clavicle || q==&armPose[1].clavicle)
                track.weight=.012+.05*brace;
            if (q==&links[1].upper) track.weight=.003+.25*brace;
            if (q==&links[1].lower) track.weight=.010+.10*brace;
        }
    }
    const double slide=model.snap+model.overlap;
    if (planning && flip && t>=slide && t<model.grips[0].free && frame.left>0) {
        flickPad.set(frame.leftPointX,frame.y+frame.leftPointY,frame.leftPointZ);
        flickForce.set(frame.leftForceX,-frame.left,frame.leftForceZ);
        flickCouple.copy(Y).applyQuaternion(Q(frame.qx,frame.qy,frame.qz,frame.qw)).multiplyScalar(frame.leftTwist);
        if (priorFlick && t>=10 && t+10<=model.finish) flickCouple.add(flickInertia[int(t)]);
    } else flickForce=V();
    contact::limits(t,body,soles,frame.y,initial,!refining && (planning || out),frame);
    // The neutral shoe arc can intersect the rising rail. Resist whipping
    // the boot around it instead of moving the free station. Use the boot
    // and shank smoothing scales from the scoop, with no heading goal.
    if (kick && !model.settings.reach)
        links[0].sole->weight=mix(.008,refining ? .22 : .12,links[0].freedom);
    if (model.settings.sliding || (refining && kick && model.settings.legPop)) {
        const double skid=ease((t-model.snap+20)/40)*ease((model.grips[0].free-t)/30);
        links[0].sole->weight=mix(model.settings.reach ? .008 : links[0].sole->weight,refining ? .12 : .025,skid);
        // As the moving edge stiffens, spread the response across the
        // leg instead of snapping the ankle around the corner.
        if (contact::railPenalty)
            links[0].sole->weight*=1+3*contact::railPenalty*links[0].freedom*ease(1-abs(contact::normal.y));
    }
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
    for (int i=0;i<8;i++) armControls[i]->weight=mobility[i];
    // Lower damping as the contacts close. A single step spans the
    // entire trajectory, including both sides of takeoff and touchdown.
    for (pass=0;pass<32;pass++) {
        priorFlick=pass!=0;
        const double weight=.0002*pow(ease((pass-9)/18.0),3);
        for (int i=0;i<=last;i++) {
            const double t=min(i*dt,model.finish);
            const Frame& frame=prepare(t);
            double* knot=coarse+i*n;
            poseAt(t,fitBody,fitFeet,frame,pass ? knot : nullptr,knot,i*n);
            centroid(i*n,frame,fitBody.center,t,weight);
            if (kick && model.settings.activation) activation::capture(i,pass,frame);
            if (pass && pass<5 && t==i*dt) poseEffort(pose,frame,i,coarse,(i-1)*n,dt,footOffset);
        }
        if (kick && model.settings.activation) activation::fit(pass);
        const double decay=pow(.7,pass);
        trajectory::advance(.036*decay+.0003,.002*decay+.00004);
    }
    planning=false;
    // Keep the rate-limited hinge close to its fitted angle when
    // closing the last millimetres of contact between samples.
    for (Link& l:links) {
        l.flex.weight=.03;
        if (kick) for (Param* p:l.boot) p->weight=.08;
        if (kick || model.trick>=4) {
            l.tilt.weight=.02;
            l.bend.weight=.04;
        }
    }
    for (int i=0;i<8;i++) armControls[i]->weight=mobility[i]*.12;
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
    contact::railPenalty=0;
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
    for (Track& track:tracks) {
        if (track.fineWeight) track.weight=track.fineWeight;
        // Preserve the link accelerations through the transfer even
        // when the pressure handoff falls between planning knots.
        if (ollie && track.orientation) track.weight*=2;
        if (ollie && track.orientation==&links[1].foot) track.weight=.04;
        // Don't transfer a corrected shin rotation into a whip of the
        // trunk or arms during the pop and heel-to-guide handoff.
        if (heelCatch) {
            if (track.orientation==&pelvis) track.weight=.40;
            if (track.orientation==&chest || track.orientation==&armPose[0].clavicle ||
                track.orientation==&armPose[1].clavicle) track.weight=.16;
        }
        if (ollie || flip) for (Arm& arm:armPose) {
            if (track.direction==&arm.upper || track.direction==&arm.fore) {
                track.weight=heelCatch ? .12 : model.settings.legPop && !model.settings.sliding ? .08 : .02;
                track.speed=flip ? 14 : 24;
                break;
            }
        }
    }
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
        if (ollie) for (Param* p:l.station) p->weight=.002;
    }
    planning=true;
    refining=true;
    const int iterations=shove ? 24 : kick ? 14 : ollie || heelCatch ? 12 : 5;
    const double momentumWeight=shove ? .06 : heelCatch ? .02 : ollie || kick ? .015 : .005;
    // When the neutral arc still crosses the turning rail, continue the
    // coupled fit with more clearance stiffness at edge-on. Do not
    // translate a rendered shoe independently of the leg and momentum.
    int passes=iterations;
    for (int j=0;j<passes;j++) {
        contact::railCrossing=false;
        priorFlick=j!=0;
        RimSpeed front{},back{};
        for (int t=0;t<=model.finish;t++) {
            const Frame& frame=prepare(t);
            poseAt(t,fitBody,fitFeet,frame,dense+t*n,dense+t*n,t*n);
            // Match the extra push-off resistance with tighter momentum
            // closure, easing back to the landing cost as both feet seat.
            const double transfer=heelCatch ? .01*ease((model.land-t)/150) :
                ollie ? .05*ease((model.release+model.popWidth-t)/model.popWidth) : 0;
            centroid(t*n,frame,fitBody.center,t,momentumWeight+transfer);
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
            if (kick && model.settings.activation) activation::capture(t,j,frame);
        }
        if (kick && model.settings.activation) activation::fit(j);
        trajectory::advance(.003,.01);
        if (model.settings.sliding && j+1==passes && contact::railCrossing && contact::railPenalty<1) {
            contact::railPenalty=contact::railPenalty ? 1 : .25;
            passes+=iterations;
        }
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
