#pragma once
#include "math.h"

namespace rider {
constexpr int maxTime=3200, maxStrokes=48, maxParams=38, maxRows=48;
constexpr double height=1.55, thigh=.383, shin=.392, halfPelvis=.087;
constexpr double thighShare=.10, shinShare=.0465, footShare=.0145, upperShare=1-2*(thighShare+shinShare+footShare);
constexpr double armShare=.05, upperFraction=.46, railWidth=4*.0254;
constexpr double popToeFraction=.269;
struct RimPoint { double x,z,a; };
extern List<RimPoint,160> rim;
extern RimPoint outside,forefoot,toe,heel;
double profile(double x,double z);
double halfWidth(double x);
double rimClearance(const V& position,const Q& rotation,const Q& inverse,double deckY,double scale,double length,V* lever=nullptr,bool finite=false,double blend=0);
struct Frame {
    double x,y,z,qx,qy,qz,qw,vx,vy,vz,lx,ly,lz,left,right,gap,contact,normalImpulse,airX,airY,airZ,torqueX,torqueY,torqueZ;
    double leftPointX,leftPointY,leftPointZ,rightPointX,rightPointY,rightPointZ,leftForceX,leftForceZ,rightForceX,rightForceZ;
    double riderX,riderY,riderZ,riderVx,riderVy,riderVz,riderLx,riderLy,riderLz,tailLean,tailRate,noseLean,noseRate,tailLoad,noseLoad,maxLean,leftTwist,rightTwist;
    double roll,pitch,yaw;
};
struct Foot { double x,z,angle,bank,plant; bool pop; };
struct Goal { int mode; double target,dual; };
struct Settings {
    double hand,shoe,spinScale,kneeSpeed,ankleSpeed,kneeTorque,ankleTorque,flickTime;
    bool activation,reach,sliding,legPop;
    Goal loaded,depth,lead;
    Foot feet[2];
};
struct Stroke {
    double start,width,slide,rise,across,rollIn; V point,force; int foot; bool strike,scoop;
    Foot* grip;
};
struct Landing { double hand,rolling,rise,plant; Foot feet[2]; };
struct Grip { double free,meet; bool kick,seat; V anchor,releaseAnchor; };
struct Model {
    Settings settings;
    Foot feet[2];
    int trick,end,lead,direction,finish,land;
    // Null event times are represented by -1. No landing means no roll-away.
    double snap,strike,release,overlap,popWidth,catchTime,level,height,riderMass,focus;
    bool refine,airborne;
    Landing *landing,*drag;
    List<Stroke,maxStrokes> pulses,returns;
    Grip grips[2];
    const Frame& at(double ms) const;
};
struct Sole { V position; Q quaternion; };
struct Leg { V hip,knee,ankle,heel,toe; double flex,bend,bank; };
struct Body {
    V center,pelvis,upper,legP,upperP,legL,upperL,upperSpin,points[9];
    Leg legs[2];
};
struct Param {
    double low,high,weight,value,step,rate; bool blocked,spatial; int index; V axis; double jac[maxRows];
};
using Params=List<Param*,maxParams>;
struct Track {
    Q* orientation; V* direction; List<Param*,7> joints; double weight,speed,fineWeight; bool brace;
};
using Tracks=List<Track,20>;
struct Rig { double upper,lower; V ankle,offset,toe; };
struct Link {
    Rig rig; int i;
    Param toe,pitch,roll,bend,tilt,twist,flex;
    List<Param*,3> boot,station;
    List<Param*,7> chain;
    V offset,thigh,shin,ball,lever,across,pad,pivot;
    Q upper,lower,foot;
    double freedom,off,rollRoom,support,tracking;
    Track *plane,*reach,*sole;
};
struct Arm {
    V upper,fore,moment,socket,lever; Q clavicle; double side;
    Param swing,reach,raise,retract;
};
struct Pose {
    V root,waistArm,neckOffset,headOffset; Q chest,pelvis,neck;
    double humerus,forearm; Arm arms[2]; Link links[2];
};
struct Upper { V right,left,across,up,leftFore,rightFore; };
struct Controls { Param tuck,open,hike,swivel,hinge,bank,steer[2][3],swing,reach; };
struct Bind {
    V waist,neck,head,hip[2],knee[2],ankle[2],toe[2],clavicle[2],shoulder[2],elbow[2],wrist[2],tip[2];
};
extern Bind bind;
double* trajectoryStorage(int doubles);
void recordPose(const Body&,const Sole*,int);
void storeGrip(int t,const V& left,const V& right);
double segmentDistanceSq(const V& origin,const V& direction,const V& a,const V& b,V& near,V& obstacle);
V closestPoint(const V& a,const V& b,const V& p);
extern Model model;
extern Pose pose;
extern Controls controls;
extern Params params;
extern Tracks tracks;
void variable(Param& p,double low,double high,double weight);
void seedAt(Body& body,Sole* feet,const Frame& frame,double t,bool exchange=false);
void sampleAt(Body& body,Sole* feet,const Frame& frame,double t,bool exchange=false);
void upperPositions(const Pose& p,const V& center,V* x);
void massArms(V* w,const V* x,double ratio);
void initGrips();
void launch(int i,Sole& out,const Frame& f,double t);
void seat(int i,Sole& out,const Frame& f,double t);
void prior(int i,Sole& out,const Frame& f,double t);
bool support(int i,Sole& out,const Frame& f,double t,const Q& heading,const V& origin);
void initLegs();
void posture(Body& out,Sole* feet,const Frame& f,double t);
void constrain(Leg& l,Sole& foot,int i,const V& anchor);
void supported(Body& out,Sole* feet,const Frame& f,double t);
void initFlight();
bool flight(Body& out,Sole* feet,const Frame& f,double t);
void initArms();
Upper armMotion(double t,const Body& body);
void initBalance();
void projectBody(Body& body,Sole* soles,double t);
void poseEffort(const Pose& p,const Frame& f,int knot,double* path,int start,double dt,const V& footOffset);
}
