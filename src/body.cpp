// Articulated rider, sharing one wasm instance with physics.c. JS supplies
// event metadata only; every sample and fit operates on the board timeline.
#include "body/geometry.h"
#include "body/motion.h"
#include "pop.h"
#include "body/recording.h"
#include "body/slide.h"
#include "body/grips.h"
#include "body/legs.h"
#include "body/flight.h"
#include "body/actuation.h"
#include "body/balance.h"

#define EXPORT(name) extern "C" __attribute__((export_name(#name)))
extern "C" unsigned char* samples();
extern "C" int supportSize();

namespace rider {
// Reserve the banded solve in BSS. Only the active prefix is touched;
// growing linear memory would invalidate the board integration views.
double* trajectoryStorage(int doubles) {
    // The two arms share swing and reach. The second arm's last axis
    // is seven indices past swing, not just its own chain length away.
    constexpr int maxStride=2*maxParams+1+trajectory::maxJoints;
    constexpr int capacity=(maxTime+1)*maxParams*(2*maxStride+trajectory::lanes-1);
    static double workspace[capacity];
    if (doubles>capacity) __builtin_trap();
    return workspace;
}

// Frame's prefix is the exact layout of the C integrator. Cache Euler
// coordinates once per attempted trajectory, not once per solver pass.
constexpr int frameSize=52*sizeof(double);
static_assert(__builtin_offsetof(Frame,roll)==frameSize);
static Frame timeline[maxTime+1];
const Frame& Model::at(double ms) const {
    return timeline[round(clamp(ms,0,maxTime))];
}
static void load(Frame& f,int t) {
    __builtin_memcpy(&f,samples()+frameSize*t,frameSize);
    const double x=f.qx,y=f.qy,z=f.qz,w=f.qw;
    f.roll=atan2(2*(w*x-y*z),1-2*(x*x+z*z));
    f.pitch=asin(clamp(2*(x*y+w*z),-1,1));
    f.yaw=atan2(2*(w*y-x*z),1-2*(y*y+z*z));
}

EXPORT(canPlant) int plant(int t,double hand,double shoe,double x,double z,double angle,int foot,double heading,double bank) {
    Frame f; load(f,t);
    Settings s{}; s.hand=hand; s.shoe=shoe;
    return canPlant(f,s,Foot{x,z,angle,bank,0,false},foot,heading,bank);
}

// A single sequential packet, shared with body-motion.js. Pulse lists
// are separate because landing integration replaces the launch commands.
static double input[86+2*maxStrokes*22];
EXPORT(bodyInputs) double* bodyInputs() { return input; }
EXPORT(outline) void outline(int count) {
    initRig();
    const double* p=input;
    rim.clear();
    for (int i=0;i<count;++i,p+=2) rim.push({p[0],p[1],0});
    RimPoint* pads[]={&outside,&forefoot,&toe,&heel};
    for (auto* pad:pads) { *pad={p[0],p[1],p[2]}; p+=3; }
}
static Foot readFoot(const double*& p) {
    Foot foot{p[0],p[1],p[2],p[3],p[4],bool(p[5])}; p+=6;
    return foot;
}
static Landing* readLanding(const double*& p,Landing& l) {
    if (!*p++) return nullptr;
    l.hand=*p++; l.rolling=*p++; l.rise=*p++; l.plant=*p++;
    for (auto& f:l.feet) f=readFoot(p);
    return &l;
}
static void readStrokes(const double*& p,List<Stroke,maxStrokes>& list,Foot* grips) {
    int n=int(*p++);
    for (int i=0;i<n;++i) {
        Stroke& s=list.push({});
        s.start=*p++; s.width=*p++; s.slide=*p++; s.rise=*p++; s.across=*p++; s.rollIn=*p++;
        s.point.fromArray(p); p+=3;
        s.force.fromArray(p); p+=3;
        s.foot=int(*p++); s.strike=*p++; s.scoop=*p++;
        if (*p++) { grips[i]=readFoot(p); s.grip=&grips[i]; }
    }
}
EXPORT(planBody) void planBody() {
    model={};
    const double* p=input;
    model.trick=int(*p++); model.end=int(*p++); model.lead=int(*p++); model.direction=int(*p++);
    model.finish=int(*p++); model.land=int(*p++); model.snap=*p++; model.strike=*p++;
    model.release=*p++; model.overlap=*p++; model.popWidth=*p++; model.catchTime=*p++; model.level=*p++;
    model.height=*p++; model.riderMass=*p++; model.refine=*p++; model.airborne=*p++;
    Settings& s=model.settings;
    s.hand=*p++; s.shoe=*p++; s.spinScale=*p++; s.kneeSpeed=*p++; s.ankleSpeed=*p++; s.kneeTorque=*p++; s.ankleTorque=*p++;
    s.activation=*p++; s.reach=*p++;
    s.sliding=*p++;
    s.legPop=*p++;
    s.loaded={int(*p++),*p++,0};
    s.flickTime=*p++;
    if (s.flickTime>=0) {
        s.depth={int(*p++),*p++,0};
        s.lead={int(*p++),*p++,0};
    }
    for (int i=0;i<2;++i) model.feet[i]=s.feet[i]=readFoot(p);
    static Landing landing,drag;
    static Foot grips[2][maxStrokes];
    model.landing=readLanding(p,landing); model.drag=readLanding(p,drag);
    readStrokes(p,model.pulses,grips[0]); readStrokes(p,model.returns,grips[1]);
    // Planning can look past a truncated attempt to inspect release.
    int last=int(min(maxTime,max(model.finish+10,model.snap+model.popWidth,model.strike+model.popWidth)));
    for (int t=0;t<=last;++t) load(timeline[t],t);
    initRig();
    initGrips();
    initLegs();
    grounded=model.end && model.strike<0 && !model.airborne;
    if (!grounded) initFlight();
}
EXPORT(seedSoles) void seedSoles(int t) {
    Body body{}; Sole feet[2];
    seedAt(body,feet,model.at(t),t);
    for (int i=0;i<2;++i) {
        feet[i].position.toArray(input,i*7);
        feet[i].quaternion.toArray(input,i*7+3);
    }
}
EXPORT(fitBody) void fitBody(double focus) {
    model.focus=focus;
    initArms();
    initBalance();
}

void storeGrip(int t,const V& left,const V& right) {
    Frame& f=timeline[t];
    f.left=-left.y; f.right=-right.y;
    f.leftForceX=left.x; f.leftForceZ=left.z;
    f.rightForceX=right.x; f.rightForceZ=right.z;
    unsigned char* dest=samples()+t*frameSize;
    __builtin_memcpy(dest+__builtin_offsetof(Frame,left),&f.left,2*sizeof(double));
    __builtin_memcpy(dest+__builtin_offsetof(Frame,leftForceX),&f.leftForceX,4*sizeof(double));
}

EXPORT(supportKnots) void supportKnots(double* dest,int count) {
    const int stride=supportSize();
    const double* p=input;
    constexpr double phases[]={.1,.5,.9};
    for (int j=0;j<count;++j,p+=3) for (double u:phases) {
        collocate(int(p[0]),round(model.strike+p[1]+p[2]*u-.25),dest);
        dest+=stride;
    }
}
EXPORT(jointLoads) double* jointLoads(int record) {
    static double values[(maxTime+1)*2*jointStride];
    recordingEnabled=record;
    jointDemand(values);
    return values;
}
EXPORT(poses) RecordedPose* poses() { return recording; }

// Guide knee on the last planning mesh, not the net inverse-dynamics
// load reported on the projected skeleton.
EXPORT(kneeRecruitment) double* kneeRecruitment(int t) {
    if (!model.refine || !model.settings.activation || t<activation::first || t>activation::last) return nullptr;
    const auto& p=activation::groups[0][t];
    input[0]=p.agonist.activity; input[1]=p.antagonist.activity;
    input[2]=p.agonist.excitation; input[3]=p.antagonist.excitation;
    input[4]=p.error()*model.settings.kneeTorque;
    return input;
}

EXPORT(driveEffort) double* driveEffort(int start,int end) {
    static double effort[2*(maxTime+1)];
    Frame frame{};
    for (int t=start;t<=end;t++) {
        __builtin_memcpy(&frame,samples()+frameSize*t,frameSize);
        actuation::drive[t].effort(frame,effort+2*t);
    }
    return effort;
}

extern "C" void gripSlope(double x,double z,double* slope) {
    constexpr double h=.0001;
    slope[0]=(profile(x-h,z)-profile(x+h,z))/(2*h);
    slope[1]=(profile(x,z-h)-profile(x,z+h))/(2*h);
}

// Interactive queries can displace the COM independently of the deck.
// Keep the full leg closure diagnostics out of the worker recording.
struct Inspection {
    RecordedPose sample;
    double humerus,forearm;
    struct { V axis,ankle,thigh,shin; } link[2];
};
static Body body;
static Inspection inspection;
EXPORT(inspectBody) Inspection* inspect(double t,int exchange,double x,double y,double z) {
    Frame f=model.at(t);
    f.riderX=x; f.riderY=y; f.riderZ=z;
    Sole feet[2];
    sampleAt(body,feet,f,t,exchange);
    inspection.sample.store(body,feet);
    if (exchange) inspection.sample.exchange(body);
    inspection.humerus=pose.humerus; inspection.forearm=pose.forearm;
    for (const Link& l:pose.links) inspection.link[l.i]={l.flex.axis,l.rig.ankle,l.thigh,l.shin};
    return &inspection;
}
EXPORT(armPlan) void armPlan(double t) {
    Upper upper=armMotion(t,body);
    static_assert(sizeof(upper)==18*sizeof(double));
    __builtin_memcpy(input,&upper,sizeof(upper));
}
}
