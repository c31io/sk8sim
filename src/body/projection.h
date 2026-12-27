#pragma once
#include "core.h"
#include "actuation.h"
#include "contacts.h"
#include "trajectory.h"

namespace rider::projection {
// Eliminate root translation using the mass of every segment. Solve both
// ankle targets together in that COM frame. First moments include every
// distal segment carried by the link. Trunk COM is 54% of the hip-to-neck
// span; head mass follows the neck rotation to the PMX head pivot.
constexpr double head=.081, arms=.10, neckLoad=.497*.54+head, waistLoad=neckLoad+arms;
constexpr double thighLoad=thighShare/2+shinShare+footShare, shinLoad=shinShare/2+footShare;
V pivot,chestMoment,footOffset,sockets[2],clavicles[2];
double distal,foreMoment,upperMoment,half;
auto &root=pose.root, &waistArm=pose.waistArm;
auto &chest=pose.chest, &pelvis=pose.pelvis;
auto &armPose=pose.arms;
auto &links=pose.links;
auto &humerus=pose.humerus, &forearm=pose.forearm;
auto &swing=controls.swing, &reach=controls.reach;
auto &steer=controls.steer;
auto &tuck=controls.tuck, &swivel=controls.swivel, &open=controls.open;
auto &hinge=controls.hinge, &bank=controls.bank, &hike=controls.hike;
Param* const trunk[]={&hinge,&bank};
Param* const armControls[]={&swing,&reach,&steer[0][0],&steer[0][1],&steer[0][2],&steer[1][0],&steer[1][1],&steer[1][2]};
double mobility[8];

Q travel;
bool planning,overhead,refining,ollie,flip,kick,shove;
int pass;
double popPhase,popAlignment,bone,coordination,kickWidth,ready,flick,followThrough;
bool followKnot;
double lowArm,highArm,minArmSpan,openingWeight,popLoad,brace,lift;
V loadAxis,pad,acrossPush,flickForce;
V flickCouple,flickPad;

// Launch: 6 ankle coordinates, 8 collision and joint envelopes,
// 6 pop levers, 4 arm reaches, 3 ankle alignment rows, up to 8 flick
// rows, knee spacing and 2 rail gaps. The driven rear leg adds 7 joint
// and boot rows in place of load alignment. Loaded ankle and free
// follow-through rows don't overlap. Recovery replaces pop levers.
double r[maxRows], A[maxRows][maxRows+1];

void angle(Param& p,double low,double high,double weight) {
    variable(p,low*rad,high*rad,weight);
}
void init() {
    planning=overhead=refining=ollie=flip=kick=shove=false;
    pass=0;
    popPhase=popAlignment=bone=coordination=kickWidth=ready=flick=followThrough=0;
    lowArm=highArm=openingWeight=popLoad=brace=lift=0;
    travel.identity();
    loadAxis=pad=acrossPush=V();
    V mid=bind.hip[0];
    mid.lerp(bind.hip[1],.5);
    pivot.subVectors(bind.waist,mid);
    pose.neckOffset.subVectors(bind.neck,bind.waist);
    chestMoment.copy(pose.neckOffset).multiplyScalar(neckLoad);
    pose.headOffset.subVectors(bind.head,bind.neck);
    footOffset.subVectors(bind.toe[0],bind.ankle[0]);
    humerus=bind.shoulder[0].distanceTo(bind.elbow[0]);
    forearm=bind.elbow[0].distanceTo(bind.wrist[0]);
    distal=forearm+bind.wrist[0].distanceTo(bind.tip[0]);
    foreMoment=arms/4*sq(forearm)/(humerus+forearm);
    upperMoment=arms/4*(humerus+forearm)-foreMoment;
    for (int i=0;i<2;i++) {
        sockets[i].subVectors(bind.shoulder[i],bind.waist);
        clavicles[i].copy(sockets[i]).sub(V().subVectors(bind.clavicle[i],bind.waist));
    }
    half=bind.hip[0].distanceTo(mid);

    // Prefer opening the arms as planned. In particular, don't balance
    // a low tuck by folding both arms down through the knees.
    angle(swing,-18,58,.12);
    angle(reach,-40,40,.8);
    for (auto& side:steer) for (int j=0;j<3;j++) {
        angle(side[j],-35,35,.08);
        side[j].axis[j]=1;
    }
    for (int i=0;i<8;i++) mobility[i]=armControls[i]->weight;
    for (int i=0;i<2;i++) {
        Arm& arm=armPose[i];
        arm.side=i ? -1 : 1;
        arm.swing.index=swing.index;
        arm.reach.index=reach.index;
        angle(arm.raise,-12,45,.24);
        angle(arm.retract,-35,42,.24);
    }
    angle(tuck,-18,32,.09);
    // Prefer a forward hinge over twisting or tipping the shoulders
    // away from the travel line to make up a reach error.
    angle(swivel,-28,28,.22);
    angle(open,-26,26,.06);
    angle(hinge,0,60,.08);
    angle(bank,-28,28,.025);
    angle(hike,-34,34,.05);
    for (Link& l:links) {
        angle(l.toe,-35,35,.33);
        angle(l.pitch,-38,38,.5);
        angle(l.roll,-30,30,.2);
        angle(l.bend,-50,38,.35);
        angle(l.tilt,-30,30,.08);
        angle(l.twist,-60,60,.18);
        angle(l.flex,5,150,.5);
        l.boot.clear();
        l.boot.push(&l.toe); l.boot.push(&l.pitch); l.boot.push(&l.roll);
        l.chain.clear();
        for (Param* p:l.boot) l.chain.push(p);
        l.chain.push(&l.bend); l.chain.push(&l.tilt); l.chain.push(&l.twist); l.chain.push(&l.flex);
    }
}

void clearRow(int row) {
    for (Param* p:params) p->jac[row]=0;
}
void scaleRows(int first,int end,double weight) {
    for (int j=first;j<end;j++) {
        r[j]*=weight;
        for (Param* p:params) p->jac[j]*=weight;
    }
}
void column(Param& p,const V& a,const V& b,int leg=-1) {
    for (int i=0;i<2;i++) {
        double side=leg<0 ? (i ? -1 : 1) : i==leg;
        p.jac[3*i]=side*a.x-b.x;
        p.jac[3*i+1]=side*a.y-b.y;
        p.jac[3*i+2]=side*a.z-b.z;
    }
}
void legColumn(Link& l,Param& p,bool knee=false) {
    V delta{},mass{},along{};
    delta.crossVectors(p.axis,l.thigh);
    mass.copy(delta).multiplyScalar(thighLoad);
    if (!knee) {
        along.crossVectors(p.axis,l.shin);
        delta.add(along); mass.addScaledVector(along,shinLoad);
    }
    column(p,delta,mass,l.i);
}
// Pelvis-relative Rx(-flexion) Rz(abduction) Ry(axial rotation).
// Excursions beyond comfortable ranges share one squared budget; the
// extremes aren't three independent stops achievable simultaneously.
bool hipLimit(Link& l,int row) {
    Q hipFrame=pelvis;
    hipFrame.invert().multiply(l.upper);
    V thighY=Y,thighX=X;
    thighY.applyQuaternion(hipFrame);
    thighX.applyQuaternion(hipFrame);
    double side=l.i ? -1 : 1;
    double cosine=max(.001,hypot(thighY.y,thighY.z));
    double c=thighY.y/cosine, s=-thighY.z/cosine;
    double f=atan2(s,c);
    if (f< -pi/2) f+=2*pi;
    double a=atan2(-thighY.x,cosine)*side;
    double t=atan2(-V(0,s,c).dot(thighX),thighX.x/cosine)*side;
    double df=(f-clamp(f,-10*rad,110*rad))/(25*rad);
    double da=(a-clamp(a,-15*rad,35*rad))/(20*rad);
    double dt=(t-clamp(t,-32*rad,40*rad))/(25*rad);
    double length=sqrt(df*df+da*da+dt*dt);
    // Leave a small angular reserve for sub-knot contact correction.
    double limit=planning ? 1 : 1.2;
    if (length<=limit+.001) return false;
    // Inverse angular Jacobian. Flexion and axial rotation cease to be
    // orthogonal once the femur swings laterally.
    double x=-df/(25*rad), z=side*da/(20*rad);
    double y=(side*dt/(25*rad)-x*thighY.x)/cosine;
    V gradient(x,c*y+s*z,-s*y+c*z);
    gradient.applyQuaternion(pelvis);
    double scale=(planning && shove ? 1.4 : planning && ollie ? 1 : .22)/gradient.length();
    r[row]=(length-limit)*length*scale;
    gradient.multiplyScalar(scale);
    clearRow(row);
    for (Param* p:l.chain) p->jac[row]=p->axis.dot(gradient);
    open.jac[row]=-gradient.y;
    hike.jac[row]=-hike.axis.dot(gradient);
    tuck.jac[row]=-tuck.axis.dot(gradient);
    return true;
}
void step(int rows,double damping) {
    // Closure at a single instant must preserve the shoe trajectory
    // chosen across knots, rather than moving the ball to hide IK error.
    for (Param* p:params) p->blocked=p->spatial || p->low==p->high;
    for (;;) {
        for (int i=0;i<rows;i++) {
            for (int j=0;j<rows;j++) A[i][j]=0;
            A[i][i]=damping; A[i][rows]=-r[i];
        }
        for (Param* p:params) {
            if (p->blocked) continue;
            const double* v=p->jac;
            for (int i=0;i<rows;i++) for (int j=0;j<rows;j++) A[i][j]+=p->weight*v[i]*v[j];
        }
        for (int i=0;i<rows;i++) for (int j=i+1;j<rows;j++) {
            double t=A[j][i]/A[i][i];
            for (int k=i+1;k<=rows;k++) A[j][k]-=t*A[i][k];
        }
        for (int i=rows-1;i>=0;i--) {
            double x=A[i][rows];
            for (int j=i+1;j<rows;j++) x-=A[i][j]*A[j][rows];
            A[i][rows]=x/A[i][i];
        }
        bool clipped=false;
        double largest=.28;
        for (Param* p:params) {
            if (p->blocked) continue;
            double d=0;
            for (int j=0;j<rows;j++) d+=p->jac[j]*A[j][rows];
            if ((d>0 && p->value>=p->high) || (d<0 && p->value<=p->low)) {
                p->blocked=true; clipped=true;
            } else {
                p->step=d*p->weight;
                largest=max(largest,abs(p->step));
            }
        }
        if (clipped) continue;
        for (Param* p:params) if (!p->blocked) p->value=clamp(p->value+.28/largest*p->step,p->low,p->high);
        return;
    }
}

void steerArm(int i,const V& upper,const V& fore) {
    Arm& arm=armPose[i];
    Q q{},spin{};
    q.setFromAxisAngle(swing.axis,arm.side*swing.value).multiply(spin.setFromAxisAngle(Y,arm.side*reach.value));
    if (planning) {
        arm.swing.axis.copy(swing.axis).multiplyScalar(arm.side);
        arm.reach.axis.copy(Y).applyQuaternion(q).multiplyScalar(arm.side);
    }
    for (int j=0;j<3;j++) {
        Param& p=steer[i][j];
        p.axis.set(0,0,0)[j]=1;
        spin.setFromAxisAngle(p.axis,p.value);
        q.premultiply(spin);
        if (planning) {
            arm.swing.axis.applyQuaternion(spin);
            arm.reach.axis.applyQuaternion(spin);
            for (int k=0;k<j;k++) steer[i][k].axis.applyQuaternion(spin);
        }
    }
    arm.upper.copy(upper).applyQuaternion(q);
    arm.fore.copy(fore).applyQuaternion(q);
    arm.moment.copy(arm.upper).multiplyScalar(upperMoment).addScaledVector(arm.fore,foreMoment);
}
// Rotate the actual PMX collarbones. Moving the arm alone has no
// leverage if the contact is at the shoulder socket.
void collar(int i,V& torso) {
    Arm& arm=armPose[i];
    Param &raise=arm.raise, &retract=arm.retract;
    arm.clavicle.setFromAxisAngle(Z,arm.side*raise.value);
    raise.axis.copy(Z).multiplyScalar(arm.side).applyQuaternion(chest);
    retract.axis.copy(Y).multiplyScalar(arm.side).applyQuaternion(arm.clavicle).applyQuaternion(chest);
    arm.clavicle.multiply(Q().setFromAxisAngle(Y,arm.side*retract.value));
    arm.lever.copy(clavicles[i]).applyQuaternion(arm.clavicle).applyQuaternion(chest);
    arm.socket.subVectors(sockets[i],clavicles[i]).applyQuaternion(chest).add(arm.lever);
    torso.addScaledVector(arm.socket,arms/2);
    column(raise,V(),V().crossVectors(raise.axis,arm.lever).multiplyScalar(arms/2));
    column(retract,V(),V().crossVectors(retract.axis,arm.lever).multiplyScalar(arms/2));
}

// The arm and the leg both have to give way: in a tuck the knee can
// approach the shoulder itself, where moving a hand has no leverage.
void separate(Link& l,const V& a,const V& b,const V& knee,const V& origin,const V& direction,
              const V& shoulderOrigin,double length,int i,int row) {
    V near{},obstacle{};
    double distance=sqrt(segmentDistanceSq(origin,direction,a,b,near,obstacle));
    if (near.distanceToSquared(origin)>length*length) {
        near.copy(origin).addScaledVector(direction,length);
        obstacle=closestPoint(a,b,near);
        distance=near.distanceTo(obstacle);
    }
    // Leave room for the wrist to bend and fingers to curl toward the
    // leg in recovery. The forearm ray ends at an extended fingertip.
    double reserve=near.distanceToSquared(shoulderOrigin)<.16 ? (planning ? .018 : .009) : .035;
    double radius=.10+reserve+(&a==&knee ? 0 : .034*min(1,obstacle.distanceTo(knee)/.22));
    // In the raised-arm branch keep the upper arm on the same side of
    // a passing knee. Evaluate both routes with actual distances.
    bool above=overhead && planning && length==humerus;
    if (above) distance=near.y-obstacle.y;
    if (distance-radius>=r[row]) return;
    r[row]=distance-radius;
    clearRow(row);
    V normal{},hit{},along{};
    if (above) normal.copy(Y);
    else normal.subVectors(near,obstacle).normalize();
    // Differentiate the signed gap at the closest pair. Common root
    // translation cancels, so no centroid term belongs in this row.
    hit.subVectors(obstacle,l.offset);
    along.crossVectors(normal,hit);
    for (Param* p:l.chain) {
        if (p==&l.flex && &a==&knee) along.crossVectors(normal,l.thigh);
        p->jac[row]=p->axis.dot(along);
    }
    Arm& arm=armPose[i];
    along.crossVectors(arm.lever,normal);
    arm.raise.jac[row]=arm.raise.axis.dot(along);
    arm.retract.jac[row]=arm.retract.axis.dot(along);
    along.crossVectors(arm.socket,normal);
    hinge.jac[row]=hinge.axis.dot(along);
    bank.jac[row]=bank.axis.dot(along);
    swivel.jac[row]=along.y;
    tuck.jac[row]=tuck.axis.dot(along.crossVectors(waistArm,normal));
    along.crossVectors(hit.subVectors(waistArm,l.offset),normal);
    hike.jac[row]=hike.axis.dot(along);
    open.jac[row]=along.y;
    along.crossVectors(near.sub(shoulderOrigin),normal);
    for (Param& p:steer[i]) p.jac[row]=p.axis.dot(along);
}
bool clearArm(int i,int row) {
    r[row]=0;
    const Arm& arm=armPose[i];
    V shoulderOrigin{},elbow{},knee{},ankle{};
    shoulderOrigin.addVectors(arm.socket,waistArm);
    elbow.copy(shoulderOrigin).addScaledVector(arm.upper,humerus);
    for (Link& l:links) {
        knee.addVectors(l.offset,l.thigh);
        ankle.addVectors(knee,l.shin);
        separate(l,l.offset,knee,knee,shoulderOrigin,arm.upper,shoulderOrigin,humerus,i,row);
        separate(l,knee,ankle,knee,shoulderOrigin,arm.upper,shoulderOrigin,humerus,i,row);
        separate(l,l.offset,knee,knee,elbow,arm.fore,shoulderOrigin,distal,i,row);
        separate(l,knee,ankle,knee,elbow,arm.fore,shoulderOrigin,distal,i,row);
    }
    return r[row]<-.0001;
}
void armRow(int i,int row,const V& along) {
    swing.jac[row]=armPose[i].swing.axis.dot(along);
    reach.jac[row]=armPose[i].reach.axis.dot(along);
    for (Param& p:steer[i]) p.jac[row]=p.axis.dot(along);
}
// Bound reach from the moving shoulder, not a wrist position in space.
// Height alone allows both arms to point forward together. For a heel
// stroke keep a lever on each side along the direction of travel, not
// the rolling deck. Leave elbow flexion and fore/aft balance free.
int liftArms(int row) {
    for (int i=0;i<2;i++) {
        const Arm& arm=armPose[i];
        V hit=arm.upper;
        hit.multiplyScalar(humerus).addScaledVector(arm.fore,forearm);
        if (minArmSpan && arm.side*hit.x<minArmSpan) {
            clearRow(row);
            armRow(i,row,V().crossVectors(hit,V(arm.side,0,0)));
            r[row]=arm.side*hit.x-minArmSpan;
            scaleRows(row,row+1,openingWeight);
            row++;
        }
        double gap=hit.y-clamp(hit.y,lowArm,highArm);
        if (!gap) continue;
        clearRow(row);
        armRow(i,row,V().crossVectors(hit,Y));
        r[row]=gap;
        scaleRows(row,row+1,openingWeight);
        row++;
    }
    return row;
}
// Work relative to the waist: translating the rider cannot resolve a
// self-collision. The PMX head pivots below the skull centre and shares
// its turn equally with the neck (head = neck * inverse(chest) * neck).
int avoidHead(int row) {
    V spine=pose.neckOffset,cranium=pose.headOffset,skull(0,.028,0);
    spine.applyQuaternion(chest);
    cranium.applyQuaternion(pose.neck);
    skull.applyQuaternion(pose.neck).applyQuaternion(Q(chest).invert())
         .applyQuaternion(pose.neck).add(cranium).add(spine);
    for (int i=0;i<2;i++) {
        Arm& arm=armPose[i];
        V hit{},near{},obstacle{},normal{},along{};
        hit.subVectors(arm.socket,skull);
        near.copy(hit).addScaledVector(arm.upper,clamp(-hit.dot(arm.upper),0,humerus));
        obstacle.copy(hit).addScaledVector(arm.upper,humerus);
        obstacle.addScaledVector(arm.fore,clamp(-obstacle.dot(arm.fore),0,distal));
        if (obstacle.lengthSq()<near.lengthSq()) near.copy(obstacle);
        // 96 mm cranium + 44 mm arm, with 10 mm of planning clearance.
        double gap=near.length()-.15;
        if (gap>=0) continue;
        normal.copy(near).normalize();
        clearRow(row);
        armRow(i,row,along.crossVectors(near.sub(hit),normal));
        // At the socket the arm has zero leverage. Move the collarbone
        // and account for the neck following half the chest rotation.
        along.crossVectors(arm.lever,normal);
        arm.raise.jac[row]=arm.raise.axis.dot(along);
        arm.retract.jac[row]=arm.retract.axis.dot(along);
        along.crossVectors(hit.subVectors(arm.socket,spine).addScaledVector(cranium,-.5),normal);
        hinge.jac[row]=hinge.axis.dot(along);
        bank.jac[row]=bank.axis.dot(along);
        swivel.jac[row]=along.y;
        r[row]=gap;
        scaleRows(row,row+1,refining ? (shove ? 30 : 8) : 2);
        row++;
    }
    return row;
}
// A knee can be cleared by routing the elbow straight through the
// ribcage. Keep the upper arm outside the chest in its moving frame;
// the forearm can still reach across. Differentiate both sides of the
// shoulder joint, including the two shared swing controls.
int shoulderLimit(int i,int row) {
    const Arm& arm=armPose[i];
    V normal=X,along{};
    normal.applyQuaternion(chest).multiplyScalar(arm.side);
    const double room=flip && !kick ? .060 : flip || shove ? .014 : 0;
    double gap=humerus*arm.upper.dot(normal)-room;
    if (gap>=0) return row;
    clearRow(row);
    along.crossVectors(arm.upper,normal).multiplyScalar(humerus);
    armRow(i,row,along);
    hinge.jac[row]=-hinge.axis.dot(along);
    bank.jac[row]=-bank.axis.dot(along);
    swivel.jac[row]=-along.y;
    r[row]=gap;
    if (shove) scaleRows(row,row+1,4);
    else if (flip && !kick) scaleRows(row,row+1,2);
    return row+1;
}
// Soft directions in the travel frame. They act on the actual femur
// or tibia, not a prescribed ankle path. A shank is independent of
// knee flexion in this foot-to-pelvis parameterization.
int direction(int row,Link& l,const V& link,const V& axis,double target,double weight) {
    if (!weight) return row;
    clearRow(row);
    for (Param* p:l.chain) if (&link!=&l.shin || p!=&l.flex)
        p->jac[row]=weight*V().crossVectors(p->axis,link).dot(axis);
    r[row]=weight*(link.dot(axis)-target);
    return row+1;
}
// Once the drive releases, carry each knee over its own ankle in the
// direction of the intended shoe. This is a soft transverse moment arm,
// not a target stance width or a knee flexion angle.
int recoverStance(int row) {
    for (Link& l:links) if (l.tracking) row=direction(row,l,l.shin,l.across,0,l.tracking);
    // Don't make the free ankle chase the bank of an inverted deck.
    // Charge tilt, not toe heading. At contact the loaded pad alone
    // determines the sole orientation, independently for each shoe.
    if (flip) for (Link& l:links) {
        if (!l.tracking || !l.freedom) continue;
        double weight=.15*l.tracking*l.freedom;
        V delta=Y,along{};
        delta.applyQuaternion(l.foot);
        for (int k=0;k<=2;k+=2) {
            const V& axis=k ? Z : X;
            along.crossVectors(delta,axis);
            clearRow(row);
            for (Param* p:l.boot) p->jac[row]=weight*p->axis.dot(along);
            r[row++]=weight*delta.dot(axis);
        }
    }
    return row;
}
// Knee centres share a moving pelvis. Translation cancels; its yaw
// and hike turn both sockets, and the two thigh chains act oppositely.
// Give the two ~55 mm knee radii room even when one lifts past the other.
int kneeSpacing(int row,double ground) {
    const Link &a=links[0], &b=links[1];
    V delta{},normal{},along{};
    delta.subVectors(a.offset,b.offset).add(a.thigh).sub(b.thigh);
    double d=delta.length(), clearance=.12;
    double stance=clearance+ground*(2*half-clearance);
    // Keep the knees apart while both shoes are braced. Once off the
    // grip a vertical stagger can supply the same clearance.
    bool loaded=(kick || shove) && ground>0 && delta.x<stance;
    // Resist a split during the flick. Prefer staying
    // within the planted stance as the rear leg folds. Don't fight
    // the vertical separation as the tail drops away.
    bool spread=kick && d>kickWidth;
    if (!loaded && d>=clearance && !spread) return row;
    double weight=spread ? .75*(1-popPhase) : shove ? 6 : flip ? 4 : 1;
    if (loaded && !spread) normal.copy(X);
    else normal.copy(delta).normalize();
    normal.multiplyScalar(weight);
    clearRow(row);
    for (Link& l:links) {
        along.crossVectors(l.thigh,normal);
        for (Param* p:l.chain) p->jac[row]=(l.i ? -1 : 1)*p->axis.dot(along);
    }
    along.crossVectors(a.offset,normal).multiplyScalar(2);
    open.jac[row]=along.y;
    hike.jac[row]=hike.axis.dot(along);
    r[row]=weight*(spread ? d-kickWidth : loaded ? delta.x-stance : d-clearance);
    return row+1;
}
// Target minus knee lead along travel. The root cancels; only the
// shank and the ankle-to-corner arm contribute to the derivative.
double leadError(int row,Link& l,double target) {
    const double shoe=model.settings.shoe;
    const V arm=V(toe.x*shoe,0,toe.z*shoe).sub(l.rig.offset).applyQuaternion(l.foot);
    clearRow(row);
    for (Param* p:l.chain) if (p!=&l.flex) p->jac[row]=V().crossVectors(p->axis,l.shin).x;
    for (Param* p:l.boot) p->jac[row]+=V().crossVectors(p->axis,arm).x;
    return l.shin.x+arm.x+target;
}
// A single task-space observation, not an angle track. The station is
// relative to COM; the knee-to-corner vector cancels root translation.
// For an equality, update the Lagrange multiplier on the dense grid.
int followGoal(int row,Link& l) {
    Settings& s=model.settings;
    const V tip(toe.x*s.shoe,0,toe.z*s.shoe);
    const double weight=refining ? 10 : 4;
    auto residual=[&](Goal& goal,double error) {
        if (refining && goal.mode==2) goal.dual+=.5*error;
        r[row]=error+goal.dual;
        scaleRows(row,row+1,weight);
        ++row;
    };
    if (s.depth.mode) {
        V arm=tip;
        if (l.rollRoom) arm.sub(l.pad);
        arm.applyQuaternion(l.foot);
        Param& h=*l.station[2];
        clearRow(row);
        h.jac[row]=1;
        for (Param* p:l.boot) p->jac[row]=V().crossVectors(p->axis,arm).y;
        residual(s.depth,h.value+(l.rollRoom ? l.pivot.y : 0)+arm.y+s.depth.target);
    }
    if (s.lead.mode) residual(s.lead,leadError(row,l,s.lead.target));
    return row;
}
// Differentiate the pressure lever and the axes it loads together. Use
// the latest path's angular rates and inertial wrench as fixed coefficients
// for this linearization, just as the shooting stencil does.
int ankleEffort(int row,Link& l,int start) {
    using namespace actuation;
    Ankle joint{};
    joint.capture(l);
    const V& q=joint.angle;
    const double side=l.i ? -1 : 1;
    V v{};
    if (pass && start) {
        const int n=params.length;
        const double* prev=trajectory::path+start-n;
        const bool centered=start+n<trajectory::count;
        const double* next=prev+(centered ? 2*n : n);
        auto delta=[&](const Param& p) { return next[p.index]-prev[p.index]; };
        v.set(-delta(l.bend),side*delta(l.tilt),side*delta(l.twist));
        v.multiplyScalar((centered ? 500. : 1000.)/trajectory::dt);
    }
    const V moment=V(flickPad).sub(l.rig.ankle).cross(flickForce).add(flickCouple);
    const AnkleLoad load(q,v,model.settings.ankleTorque);
    const V effort=load.fractions(joint.resolve(moment));
    // Use the same log-effort loss as the initializer. Fade the contact cost
    // with pressure so passive preload cannot step at the end of a pulse.
    const double weight=.6*min(1,-flickForce.y/(model.riderMass*9.81))/sqrt(1+effort.lengthSq());
    for (int j=0;j<3;j++) {
        const V& axis=joint.axis[j];
        const double e=effort[j],scale=weight/load.capacity(j,e);
        clearRow(row);
        r[row]=weight*e;
        V turn=V(axis).cross(moment);
        for (Param* p:l.boot) {
            V shift{};
            contact::derivative(l,p->axis,shift);
            p->jac[row]=scale*(p->axis.dot(turn)-shift.cross(flickForce).dot(axis));
        }
        const V d=load.derivative(joint,turn,j,e);
        l.bend.jac[row]=-weight*d.x;
        l.tilt.jac[row]=side*weight*d.y;
        l.twist.jac[row]=side*weight*d.z;
        row++;
    }
    return row;
}

int flickStyle(int row) {
    Link &lead=links[0], &rear=links[1];
    if (kick) {
        // Resist winding the free ankle up against a stop. The penalty
        // grows with fractional range, not a prescribed recovery angle.
        if (lead.freedom) {
            const double weight=.12*lead.freedom;
            Param* axes[]={&lead.bend,&lead.tilt,&lead.twist};
            for (Param* p:axes) {
                const double limit=p->value<0 ? -p->low : p->high;
                const double u=p->value/limit;
                clearRow(row);
                p->jac[row]=2*weight*u/limit;
                r[row++]=weight*u*u;
            }
        }
        return row;
    }
    // Open both knees into the heel stroke, the guide leading. As
    // the foot passes the knee it is the shin that reaches forward.
    row=direction(row,lead,lead.shin,X,.26,.9*flick*followThrough);
    row=direction(row,lead,lead.thigh,X,.125,2*flick);
    row=direction(row,rear,rear.thigh,X,.075,.40*flick);
    // Keep a small forward knee lead as the leg opens. Otherwise the
    // solver can satisfy both axes by turning the whole leg back.
    if (rear.thigh.x<.03) row=direction(row,rear,rear.thigh,X,.03,7*flick*popPhase);
    // Near extension, the rear thigh barely moves when the knee
    // swivels. Couple the two hinge axes through the outgoing flick,
    // leaving their common turn free.
    if (!flick) return row;
    double weight=.16*flick;
    clearRow(row);
    for (Link& l:links) {
        V along{};
        along.crossVectors(l.flex.axis,Z).multiplyScalar(l.i ? -weight : weight);
        for (Param* p:l.chain) p->jac[row]=along.dot(p->axis);
    }
    r[row++]=weight*(lead.flex.axis.z-rear.flex.axis.z);
    return row;
}
// Penalize the perpendicular lever of the applied force at the rear
// hip. Use the actual pressure point, not the illustrated boot center.
// A bent leg can supply a finite moment; it is not a two-force strut.
int popLine(int row) {
    if (!popLoad) return row;
    Link& rear=links[1];
    V hit{};
    hit.addVectors(root,rear.offset).sub(pad);
    for (int k=0;k<=2;k+=2) {
        double slope=loadAxis[k];
        r[row]=popLoad*(hit[k]-slope*hit.y);
        for (Param* p:params) {
            double* a=p->jac;
            if (p->spatial) { a[row]=0; continue; }
            // Read the root derivative on the opposite chain, which has
            // no local ankle displacement. Account for the moving socket.
            int offset=p->index>=rear.toe.index && p->index<=rear.flex.index ? 0 : 3;
            a[row]=popLoad*(a[offset+k]-slope*a[offset+1]);
        }
        row++;
    }
    // Transmit the push through the whole chain. Resolve the moment at
    // the ankle and knee from the contact end, so extending either joint
    // changes the lever without prescribing an angle or moving the COM.
    const V ankle=V(rear.rig.ankle).sub(pad);
    const V knee=V(ankle).sub(rear.shin);
    const double a=popLoad*1000/model.settings.ankleTorque;
    const double b=popLoad*1000/model.settings.kneeTorque;
    for (int k=0;k<=2;k+=2) {
        const double slope=loadAxis[k];
        clearRow(row); clearRow(row+1);
        r[row]=a*(ankle[k]-slope*ankle.y);
        r[row+1]=b*(knee[k]-slope*knee.y);
        for (Param* p:rear.chain) {
            if (p==&rear.flex) break;
            V delta{};
            if (p==&rear.toe || p==&rear.roll || p==&rear.pitch)
                contact::derivative(rear,p->axis,delta);
            p->jac[row]=a*(delta[k]-slope*delta.y);
            delta.sub(V().crossVectors(p->axis,rear.shin));
            p->jac[row+1]=b*(delta[k]-slope*delta.y);
        }
        row+=2;
    }
    return row;
}

void prepareLeg(Link& l,const Leg& leg,const Sole& sole,double ground,double rise,double free,bool seeded) {
    int i=l.i;
    // The unloaded knee can tuck farther than either supported squat.
    // Leave room for knee flexion until the COM has actually risen.
    // Straightening too soon forces the knees together or unseats a shoe.
    l.flex.high=min(150-28*ground,150-116*rise*rise)*rad;
    // Reserve three degrees for closing the drive contacts. Release
    // that reserve during recovery rather than turning the knee out.
    l.bend.high=(planning && !l.tracking ? 35 : 38)*rad;
    l.tilt.high=(planning ? 27 : 30)*rad;
    l.tilt.low=-l.tilt.high;
    // Only the guide's airborne technique limits reach. A pop has the
    // same knee and ankle range whether or not it continues into a scoop.
    if (ollie || flip) {
        if (i) {
            l.tilt.low=max(l.tilt.low,(-30+15*bone)*rad);
        } else {
            l.flex.high=min(l.flex.high,(150-112*bone)*rad);
            l.tilt.high=min(l.tilt.high,(30-20*bone)*rad);
            l.tilt.low=-l.tilt.high;
        }
    }
    // Keep the scooping toe loaded after the guide lifts. During a
    // kickflip, blend out of the toe pivot without a cusp at handoff.
    double roll=l.rollRoom;
    // A free heel catch still needs ankle rotation while the rear knee
    // folds. Close the boot's range with its own contact, not the end
    // of the flick, which would lock its orientation before touchdown.
    double swingRoom=kick ? free+roll*(1-free) : max(roll,ollie || shove || flip ? l.freedom : free);
    // Unlock the remaining rotation continuously as the rear shoe
    // leaves the tail. The maximum of two ramps pinches the free ankle
    // just when the rolling pivot is giving way to the swing.
    if (flip && !kick && i) swingRoom=roll+l.freedom*(1-roll);
    l.toe.high=swingRoom*35*rad; l.toe.low=-l.toe.high;
    l.roll.high=swingRoom*30*rad; l.roll.low=-l.roll.high;
    l.pitch.high=swingRoom*38*rad; l.pitch.low=-l.pitch.high;
    // Rotating farther toe-down about a loaded heel drives the adjacent
    // sole through the pocket before the board can roll.
    if (flip && !kick && !i) l.pitch.high=swingRoom*5*rad;
    if (seeded) return;
    l.toe.value=l.pitch.value=l.roll.value=0;
    l.foot.copy(sole.quaternion);
    l.flex.value=clamp(leg.flex,l.flex.low,l.flex.high);
    l.bend.value=clamp(leg.bend,l.bend.low,l.bend.high);
    l.tilt.value=-leg.bank;
    Q q=l.foot,spin{};
    q.multiply(spin.setFromAxisAngle(X,l.bend.value)).multiply(spin.setFromAxisAngle(Z,l.tilt.value)).invert();
    V plane{};
    plane.crossVectors(V().subVectors(leg.hip,leg.knee),V().subVectors(leg.knee,leg.ankle)).applyQuaternion(q);
    l.twist.value=clamp(atan2(-plane.z,plane.x),l.twist.low,l.twist.high);
}
void solveLeg(Link& l,Body& body,Sole& sole,double deckY) {
    Q spin{};
    l.offset.copy(X).applyQuaternion(pelvis).multiplyScalar(l.i ? -half : half);
    l.toe.axis.copy(Y).applyQuaternion(sole.quaternion);
    l.foot.copy(sole.quaternion).multiply(spin.setFromAxisAngle(Y,l.toe.value));
    l.pitch.axis.copy(X).applyQuaternion(l.foot);
    l.foot.multiply(spin.setFromAxisAngle(X,l.pitch.value));
    l.roll.axis.copy(Z).applyQuaternion(l.foot);
    l.foot.multiply(spin.setFromAxisAngle(Z,l.roll.value));
    contact::project(l,body,deckY,sole);
    l.rig.ankle.copy(l.rig.offset).applyQuaternion(l.foot).add(l.ball);
    V delta=footOffset;
    if (l.i) delta.x*=-1;
    root.addScaledVector(delta.applyQuaternion(l.foot),-footShare/2);
    l.lower.copy(l.foot);
    l.bend.axis.copy(X).applyQuaternion(l.lower);
    l.lower.multiply(spin.setFromAxisAngle(X,l.bend.value));
    l.tilt.axis.copy(Z).applyQuaternion(l.lower);
    l.lower.multiply(spin.setFromAxisAngle(Z,l.tilt.value));
    l.twist.axis.copy(Y).applyQuaternion(l.lower);
    l.lower.multiply(spin.setFromAxisAngle(Y,l.twist.value));
    l.flex.axis.copy(X).applyQuaternion(l.lower).negate();
    l.upper.copy(l.lower).multiply(spin.setFromAxisAngle(X,-l.flex.value));
    l.shin.copy(Y).applyQuaternion(l.lower).multiplyScalar(-l.rig.lower);
    l.thigh.copy(Y).applyQuaternion(l.upper).multiplyScalar(-l.rig.upper);
    root.addScaledVector(l.thigh,-thighLoad).addScaledVector(l.shin,-shinLoad);
}
void solveGaze(double watch,double deckY,const Q& forward,const Q& sightFrame) {
    Q aim{};
    if (watch) {
        // The board center is (0,deckY,0) in the tracking frame. Look
        // from the neck, not the COM. Follow translation, never deck spin.
        V sight(0,deckY,0);
        sight.sub(root).sub(waistArm).sub(V(pose.neckOffset).applyQuaternion(chest)).normalize();
        aim.setFromUnitVectors(V(Z).applyQuaternion(sightFrame),sight).multiply(sightFrame);
        aim.slerp(forward,1-watch);
    } else aim.copy(forward);
    // Share the turn equally between neck and head, at most 40° each.
    // Blend into the joint stop with continuous angular velocity. A hard
    // clamp here reverses the head as the chest untwists.
    double turn=chest.angleTo(aim), d=turn-80*rad, w=8*rad;
    pose.neck.copy(chest).slerp(aim,d< -w ? .5 : d>w ? 40*rad/turn : .5-sq(d+w)/(8*w*turn));
    root.addScaledVector(V(pose.headOffset).applyQuaternion(pose.neck),-head);
}
void ankleColumns(const V& torso) {
    V delta{},mass{},along{};
    for (Param* p:trunk) column(*p,V(),mass.crossVectors(p->axis,torso));
    column(tuck,V(),mass.crossVectors(tuck.axis,waistArm).multiplyScalar(waistLoad));
    column(swivel,V(),mass.crossVectors(Y,torso));
    column(open,delta.crossVectors(Y,links[0].offset),mass.crossVectors(Y,waistArm).multiplyScalar(waistLoad));
    column(hike,delta.crossVectors(hike.axis,links[0].offset),mass.crossVectors(hike.axis,waistArm).multiplyScalar(waistLoad));
    for (Link& l:links) {
        for (Param* p:l.boot) {
            legColumn(l,*p);
            contact::derivative(l,p->axis,along);
            for (int j=0;j<3;j++) p->jac[3*l.i+j]-=along[j];
        }
        legColumn(l,l.bend); legColumn(l,l.tilt); legColumn(l,l.twist); legColumn(l,l.flex,true);
        for (Param* p:l.station) {
            for (double& v:p->jac) v=0;
            if (l.freedom) {
                delta.copy(p->axis).negate();
                // A rim still touching the deck removes the normal component
                // of a free station's displacement until it lifts clear.
                if (l.support) delta.addScaledVector(contact::normal,l.support*contact::normal.dot(p->axis));
                for (int j=0;j<3;j++) p->jac[3*l.i+j]=delta[j];
            }
        }
    }
    for (int i=0;i<2;i++) for (Param& p:steer[i]) column(p,V(),mass.crossVectors(p.axis,armPose[i].moment));
}
void planRows(int start,int rows,double free,double ground) {
    // Continuation: first find a collision-free bend plane in flight,
    // then wind the forefoot constraints up to their full stiffness.
    if (shove) scaleRows(6,rows,refining ? 80 : 3);
    else if (flip && refining) scaleRows(6,rows,kick ? 4 : 6);
    rows=popLine(rows);
    // Don't use backward trunk tilt to absorb the transfer. Penalize
    // only its component along travel, leaving the squat hinge free.
    V delta{},along{};
    if (lift && delta.copy(Y).applyQuaternion(chest).x<0) {
        clearRow(rows);
        for (Param* p:trunk) p->jac[rows]=lift*along.crossVectors(p->axis,delta).x;
        swivel.jac[rows]=lift*along.crossVectors(Y,delta).x;
        r[rows++]=lift*delta.x;
    }
    double weight=refining ? (shove || ollie ? 160 : 70) :
        1-.8*free*clamp((18-pass)/14.0,0,1)+7*clamp((pass-18)/10.0,0,1);
    if (weight!=1) scaleRows(0,6,weight);
    for (int i=0;i<2;i++) rows=shoulderLimit(i,rows);
    rows=avoidHead(rows);
    if (openingWeight) rows=liftArms(rows);
    // Prefer unfolding knee and ankle together. This soft row couples
    // the joints without assigning either of them an angular trajectory.
    if (coordination) for (Link& l:links) {
        clearRow(rows);
        l.bend.jac[rows]=coordination;
        l.flex.jac[rows]=-.34*coordination;
        r[rows++]=coordination*(l.bend.value-.34*(l.flex.value-40*rad));
    }
    // Skim the grip during the draw-back. The guide is unloaded, so
    // penalize separation without planting the sole or adding pressure.
    if (bone && links[0].freedom && !refining) {
        Param& gap=*links[0].station[2];
        clearRow(rows);
        gap.jac[rows]=3*bone;
        r[rows++]=3*bone*gap.value;
    }
    // A folded pop leg has to clear its own heel. Prefer a forward
    // shin component instead of prescribing a rear shoe translation.
    Link& rear=links[1];
    if (model.settings.legPop) {
        const double t=(start/params.length)*trajectory::dt-model.snap;
        if (t>=0 && t<=model.popWidth) {
            // Fit the remaining body around the integrated leg. The toe
            // station already comes from the moving material contact.
            const auto& leg=rider::rear::trace.samples[round(2*t)];
            auto fit=[&](Param& p,double angle) {
                clearRow(rows);
                const double strength=refining ? 55 : 2;
                p.jac[rows]=strength;
                r[rows++]=strength*(p.value-angle);
            };
            fit(rear.flex,leg.flex);
            fit(rear.bend,leg.bend);
            fit(rear.tilt,-leg.bank);
            fit(rear.twist,leg.twist);
            for (Param* p:rear.boot) fit(*p,0);
        }
    }
    if (bone && rear.shin.x<.20*rear.rig.lower) {
        clearRow(rows);
        for (Param* p:rear.chain) if (p!=&rear.flex)
            p->jac[rows]=bone*along.crossVectors(p->axis,rear.shin).x;
        r[rows++]=bone*(rear.shin.x-.20*rear.rig.lower);
    }
    if (refining && shove && ground) {
        // On approach and roll-away let the torso carry the turn instead
        // of protracting one shoulder and retracting the other against it.
        const double weight=.04*ground;
        clearRow(rows);
        armPose[0].retract.jac[rows]=weight;
        armPose[1].retract.jac[rows]=-weight;
        r[rows++]=weight*(armPose[0].retract.value-armPose[1].retract.value);
    }
    if (refining && contact::rearLift>0) {
        // Rotate about the bearing rim to close the pressure gap. The
        // response is the same normal projection used for leg closure.
        clearRow(rows);
        const double weight=30*min(1,contact::rearLoad);
        for (Param* p:rear.boot)
            p->jac[rows]=-weight*rear.support*along.crossVectors(p->axis,rear.lever).dot(contact::normal);
        r[rows++]=weight*contact::rearLift;
    }
    // Resist pushing sideways across the shoe. Project the toe axis
    // onto the horizontal perpendicular to the measured scoop shear.
    // The same residual works for a toe drive and a heel drag.
    if (shove && acrossPush.lengthSq()) {
        clearRow(rows);
        delta.copy(Z).applyQuaternion(rear.foot);
        r[rows]=delta.dot(acrossPush);
        along.crossVectors(delta,acrossPush);
        for (Param* p:rear.boot) p->jac[rows]=p->axis.dot(along);
        rows++;
    }
    // Prefer a short ankle lever for compression transmitted along the
    // shin. Resolve the toe lever about the plantarflexion axis in the
    // shoe frame; neither knee reach nor a joint stop is a target.
    if (brace) {
        const V& ankle=rear.rig.offset;
        const double toe=popToeFraction*model.settings.shoe-ankle.z;
        const double c=cos(rear.bend.value),s=sin(rear.bend.value);
        clearRow(rows);
        rear.bend.jac[rows]=brace*(ankle.y*c-toe*s);
        r[rows++]=brace*(ankle.y*s+toe*c);
    }
    // Bank and axial twist separate the ankle and knee hinge axes.
    // Resist both on the pop leg without restricting the guide shoe.
    if (popAlignment) {
        Param* axes[]={&rear.twist,&rear.tilt};
        for (Param* p:axes) {
            clearRow(rows);
            p->jac[rows]=popAlignment;
            r[rows++]=popAlignment*p->value;
        }
    }
    if (flickForce.lengthSq()) {
        rows=ankleEffort(rows,links[0],start);
        const Goal& loaded=model.settings.loaded;
        if (kick && loaded.mode) {
            // Squared loss proportional to actual downward load. A
            // weightless toe has no target, even inside the drive window.
            r[rows]=leadError(rows,links[0],loaded.target);
            scaleRows(rows,rows+1,4*sqrt(-flickForce.y/(model.riderMass*9.81)));
            rows++;
        }
    }
    if (flip) rows=flickStyle(rows);
    if (followKnot && links[0].freedom) rows=followGoal(rows,links[0]);
    rows=recoverStance(rows);
    rows=kneeSpacing(rows,ground);
    for (Link& l:links) rows=contact::clearRail(l,rows,r,refining);
    trajectory::linearize(start,rows,r);
}
void solve(Body& body,Sole* soles,const Upper& upper,double free,double ground,double watch,
           double rise,double deckY,const double* seed,double* out,int start) {
    if (!seed) for (int i=0;i<2;i++) {
        for (Param& p:steer[i]) p.value=0;
        armPose[i].raise.value=overhead ? (8+34*free)*rad : 0;
        armPose[i].retract.value=overhead ? free*30*rad : 0;
    }
    V delta{};
    delta.subVectors(body.legs[0].hip,body.legs[1].hip).normalize();
    double yaw=atan2(-delta.z,delta.x);
    if (ollie) {
        open.high=max(open.low,min(open.high,37*rad-yaw));
        // Open toward the guide knee as it extends past the nose.
        double opening=-26+max(16*rise,45*bone);
        open.low=min(open.high,max(open.low,opening*rad-yaw));
    }
    if (kick) {
        hike.high=(34-26*ready)*rad;
        hike.low=-hike.high;
    }
    hike.value=clamp(asin(delta.y),hike.low,hike.high);
    // Swing about the planned shoulder frame. A hip correction to
    // clear a knee must not whip both hands around with the pelvis.
    swing.axis.crossVectors(upper.across,upper.up);
    double facing=atan2(-upper.across.z,upper.across.x);
    // Use the planned shoulder heading for sighting the obstacle and
    // riding away. Free the trunk to steer around the knees in flight.
    swivel.high=28*rad*(1-ground);
    swivel.low=-swivel.high;
    // As the rider stands up, release some neck twist toward the
    // shoulders' heading without copying their lean or bank.
    Q spin{},forward=travel,sightFrame{};
    if (rise) forward.slerp(spin.setFromAxisAngle(Y,facing),.45*rise);
    // Looking down leaves roll underdetermined. Reference the diagonal
    // between the stance and travel, not each oscillation of the chest.
    if (watch) sightFrame.slerp(forward,.5);
    delta.copy(upper.up).applyQuaternion(spin.setFromAxisAngle(Y,-facing));
    // Unfold into a common cruising stance, with a little forward
    // hinge and room to balance. Keep both shoes and full COM closure.
    hinge.high=(60-55*rise)*rad;
    bank.high=(28-25*rise)*rad;
    bank.low=-bank.high;
    hinge.value=clamp(atan2(delta.z,delta.y),0,hinge.high);
    bank.value=clamp(asin(-delta.x),bank.low,bank.high);
    tuck.value=swivel.value=open.value=swing.value=reach.value=0;
    for (Link& l:links) prepareLeg(l,body.legs[l.i],soles[l.i],ground,rise,free,seed!=nullptr);
    if (seed) for (Param* p:params) {
        // A moving release can fall between coarse knots. Let both
        // free stations respond to the rail on the millisecond grid.
        if (refining && p->spatial && (!ollie || !popPhase)) {
            const bool swinging=model.settings.legPop && start/params.length<(model.catchTime+model.release)/2;
            if (!swinging) p->low=p->high=seed[p->index];
        }
        p->value=clamp(seed[p->index],p->low,p->high);
    }
    for (int iter=0;;iter++) {
        pelvis.setFromAxisAngle(Y,yaw+open.value);
        reach.axis.copy(Y);
        steerArm(0,upper.left,upper.leftFore);
        steerArm(1,upper.right,upper.rightFore);
        delta.subVectors(armPose[0].moment,armPose[1].moment);
        column(swing,V(),V().crossVectors(swing.axis,delta));
        column(reach,V(),V().crossVectors(Y,delta));
        hike.axis.copy(Z).applyQuaternion(pelvis);
        pelvis.multiply(spin.setFromAxisAngle(Z,hike.value));
        tuck.axis.copy(X).applyQuaternion(pelvis);
        pelvis.multiply(spin.setFromAxisAngle(X,tuck.value));
        // Retain the solved swivel about world Y: a tucked knee can
        // reach the shoulder itself, where steering the arm has no effect.
        chest.setFromAxisAngle(Y,facing+swivel.value);
        hinge.axis.copy(X).applyQuaternion(chest);
        chest.multiply(spin.setFromAxisAngle(X,hinge.value));
        bank.axis.copy(Z).applyQuaternion(chest);
        chest.multiply(spin.setFromAxisAngle(Z,bank.value));
        waistArm.copy(pivot).applyQuaternion(pelvis);
        V torso=chestMoment;
        torso.applyQuaternion(chest);
        collar(0,torso); collar(1,torso);
        root.copy(body.center).addScaledVector(waistArm,-waistLoad).sub(torso);
        for (Link& l:links) solveLeg(l,body,soles[l.i],deckY);
        root.sub(armPose[0].moment).sub(armPose[1].moment);
        solveGaze(watch,deckY,forward,sightFrame);
        double error=0;
        for (Link& l:links) {
            delta.copy(root).add(l.offset).add(l.thigh).add(l.shin).sub(l.rig.ankle);
            for (int j=0;j<3;j++) r[3*l.i+j]=delta[j];
            error+=delta.lengthSq();
        }
        int rows=6;
        // Choose a clearance route only at planning knots. Re-solving an
        // inequality at display time could switch sides halfway through.
        if (out && iter<64 && seed) {
            if (clearArm(0,rows)) rows++;
            if (clearArm(1,rows)) rows++;
            for (Link& l:links) if (hipLimit(l,rows)) rows++;
        }
        if (!planning && ((rows==6 && error<1e-9) || iter==144)) {
            if (out) for (int i=0;i<params.length;i++) out[i]=params[i]->value;
            return;
        }
        ankleColumns(torso);
        if (planning) {
            planRows(start,rows,free,ground);
            return;
        }
        step(rows,.001);
    }
}
}
