#pragma once
#include "core.h"

namespace rider {
namespace legs {
// Preferred pop-leg direction cosines and signed hip hike (fraction of
// pelvis width) before and after guide transfer. Mirror with end/hand.
// These tune posture, not the launch impulse or the time of impact.
struct Drive { double forward,side,from,to,lead; };
constexpr Drive drives[]={
    {},
    {.32,-.18,.88,-.34,-.25},
    {.301,-.203,.93,-.281,-.348},
    {.45,-.03,.84,-.27,-.02},
};
static V ankleOffset,toePad;
static double stance,kick,shortest,longest,minCos,maxCos;
static int pop;
static double transfer(double t) { return t<=-2 ? 0 : t<2 ? sq(t+2)/8 : t; }
static double reach(double c) { return sqrt(sq(thigh)+sq(shin)+2*thigh*shin*c); }

// In tracking camera coordinates, sit back as the legs tuck rather than
// driving both knees through the toes. Never use this to correct the COM.
static V pelvis(const Frame& f,double hand,double soleHeight) {
    const double u=ease((1.08-(f.riderY-soleHeight))/.66);
    // Hinge before the knee folds fully so a planted shin needn't over-flex.
    const double hinge=sin(pi*u), back=.075+.18*u+.18*hinge;
    // Lengthen through the trunk before touchdown rather than lock the knees.
    const double extend=clamp((f.riderY-soleHeight-.96)/.145,0,1);
    return V(f.riderX-f.x,f.riderY-.187+.067*u+.06*hinge-.066*extend,f.riderZ-f.z-hand*back);
}

// Keep the toe fixed in the requested sole path. Open the leg in its
// current bend plane, and solve back up to the hip from that contact.
// Both anatomical stops are reached at the integrated ground strike.
static void extendPop(Leg& leg,Sole& foot,double amount,const Drive& drive) {
    Q& q=foot.quaternion;
    const double flex=leg.flex+amount*(5*rad-leg.flex);
    const double length=sqrt(thigh*thigh+shin*shin+2*shin*thigh*cos(flex));
    V axis,pole;
    axis.subVectors(leg.hip,leg.ankle).normalize();
    pole.subVectors(leg.knee,leg.ankle);
    pole.addScaledVector(axis,-pole.dot(axis)).normalize();
    axis.x+=amount*(-model.end*drive.forward-axis.x);
    axis.z+=amount*(model.settings.hand*drive.side-axis.z);
    axis.y=sqrt(1-axis.x*axis.x-axis.z*axis.z);
    pole.addScaledVector(axis,-axis.dot(pole)).normalize();
    const double along=(length*length+shin*shin-thigh*thigh)/(2*length);
    V tibia=axis;
    tibia.multiplyScalar(along).addScaledVector(pole,sqrt(shin*shin-along*along)).divideScalar(shin);
    V local=tibia;
    local.applyQuaternion(Q(q).invert());
    const double angle=atan2(local.z,local.y);
    leg.bend=angle-amount*(angle+50*rad);
    const double bank=asin(clamp(local.x,-1,1));
    leg.bank=clamp(bank,-30*rad,30*rad);
    V pivot=toePad;
    pivot.applyQuaternion(q).add(foot.position);
    q.multiply(Q().setFromAxisAngle(X,angle-leg.bend));
    if (leg.bank!=bank) {
        const V target(0,sin(leg.bend),-cos(leg.bend));
        q.multiply(Q().setFromAxisAngle(target,bank-leg.bank));
    }
    foot.position.copy(pivot).sub(V(toePad).applyQuaternion(q));
    leg.ankle.copy(ankleOffset).applyQuaternion(q).add(foot.position);
    leg.knee.copy(tibia).multiplyScalar(shin).add(leg.ankle);
    leg.hip.copy(axis).multiplyScalar(length).add(leg.ankle);
    leg.flex=flex;
}

struct Swing {
    V hipAxis,facing;
    double fold,load,sweep,thrust,returning;

    void setHipAxis(double tilt) {
        const double width=halfPelvis*cos(tilt);
        hipAxis.set(facing.z*width,halfPelvis*sin(tilt),-facing.x*width);
    }
    V bendPlane(int side,const V& position,double d,double hipY,const Q& inverse) const {
        const double hand=model.settings.hand;
        const int end=model.end;
        const double tuck=clamp((.86-hipY+position.y)/.5,0,1);
        const double opening=fold ? fold*(.12+ease((d-.45)/.34)) : 0;
        const double splay=side*(.35*tuck-.16+opening);
        V delta(facing.x+splay*facing.z,.35*fold,facing.z-splay*facing.x);
        V pole(side*.21,1-.65*fold,.47);
        pole.addScaledVector(delta.applyQuaternion(inverse),1.55);
        // Lead the flick with the knee, then let the toe or heel pass it.
        if (kick && side*hand!=end) {
            if (load) pole.lerp(delta.set(0,.72,hand*2).applyQuaternion(inverse),load);
            if (sweep) pole.lerp(delta.set(-end*2,1.788,hand*.32).applyQuaternion(inverse),sweep);
        }
        if (thrust && side*hand!=end) pole.lerp(delta.set(end*.4,.4,hand).applyQuaternion(inverse),.4*thrust);
        return pole;
    }

    // Solve in shoe coordinates. The knee lies on the intersection circle
    // of two spheres about hip and ankle. Choose the forward, slightly
    // splayed solution, then enforce flexion and side bend about the shin.
    bool solve(Leg& leg,Sole& foot,int i,const V& anchor,double pointToe,bool tracking=false,bool planted=false) const {
        V& position=foot.position;
        Q& q=foot.quaternion;
        const int side=i ? -1 : 1;
        if (!tracking) leg.hip.addScaledVector(hipAxis,side);
        Q inverse=q;
        inverse.invert();
        V axis,pole;
        axis.subVectors(leg.hip,position).applyQuaternion(inverse).sub(ankleOffset);
        const double distance=axis.length(), d=clamp(distance,shortest,longest);
        axis.normalize();
        if (distance!=d) position.addScaledVector(V(axis).applyQuaternion(q),distance-d);
        const double along=(d*d+shin*shin-thigh*thigh)/(2*d);
        if (tracking) {
            // A support constraint acts on the existing swing. Preserve the
            // planned knee plane instead of choosing another one from the shoe.
            pole.subVectors(leg.knee,leg.hip).applyQuaternion(inverse);
        } else pole=bendPlane(side,position,d,leg.hip.y,inverse);
        pole.addScaledVector(axis,-pole.dot(axis)).normalize();
        V tibia=axis;
        tibia.multiplyScalar(along).addScaledVector(pole,sqrt(shin*shin-along*along)).divideScalar(shin);
        if (fold && side*model.settings.hand==model.end) {
            // Leave ankle travel for the return. Swivelling about hip–ankle
            // keeps both lengths and the edge contact fixed.
            const double flex=acos((d*d-thigh*thigh-shin*shin)/(2*thigh*shin));
            const double targetBend=.5*flex-33*rad+returning*(.25*flex-37*rad);
            const double error=targetBend-atan2(tibia.z,tibia.y);
            tibia.applyAxisAngle(axis,side*(1.25+.55*returning)*fold*error);
        }
        // At the incoming truck, use the knee's remaining swivel before
        // rolling the sole through the rail at the lateral ankle stop.
        if (planted && abs(tibia.x)>.5) {
            const double center=axis.x*axis.dot(tibia);
            const double a=tibia.x-center, b=V().crossVectors(axis,tibia).x;
            const double radius=hypot(a,b);
            if (radius>1e-8) {
                const double root=acos(clamp((sign(tibia.x)*.5-center)/radius,-1,1));
                const double phase=atan2(b,a);
                tibia.applyAxisAngle(axis,clamp(phase-sign(phase)*root,-.15,.15));
            }
        }
        const double bend=atan2(tibia.z,tibia.y), bank=asin(clamp(tibia.x,-1,1));
        leg.bend=clamp(bend,-50*rad,38*rad);
        if (pointToe) leg.bend-=pointToe*(leg.bend+50*rad);
        leg.bank=clamp(bank,-30*rad,30*rad);
        const bool limitedAnkle=leg.bend!=bend || leg.bank!=bank;
        if (limitedAnkle) {
            const double c=cos(leg.bank);
            const V limited(sin(leg.bank),cos(leg.bend)*c,sin(leg.bend)*c);
            // Swivel the shoe about its contact (about the ankle when free).
            // With shin direction now fixed in the shoe, pivot-to-knee is a
            // rigid arm. Turn that arm just enough to preserve thigh length.
            V pivot,arm,pivotToHip,target;
            pivot.subVectors(ankleOffset,anchor);
            arm.copy(pivot).addScaledVector(limited,shin);
            pivotToHip.copy(pivot).addScaledVector(axis,d);
            const double length=arm.length(), radius=pivotToHip.length();
            const double cosine=clamp((radius*radius+length*length-thigh*thigh)/(2*radius*length),-1,1);
            arm.divideScalar(length);
            pivotToHip.divideScalar(radius);
            Q turn;
            if (pointToe) {
                // Keep the knee plane when pointing around a loaded corner.
                // A shortest turn toward the hip alone can swing the knee
                // behind the skater as the ankle passes through neutral.
                target.copy(pivot).addScaledVector(tibia,shin);
                target.addScaledVector(pivotToHip,-target.dot(pivotToHip)).normalize();
                target.multiplyScalar(sqrt(1-cosine*cosine)).addScaledVector(pivotToHip,cosine);
                turn.setFromUnitVectors(arm,target);
            } else {
                target.copy(pivotToHip).addScaledVector(arm,-arm.dot(pivotToHip)).normalize();
                target.multiplyScalar(sqrt(1-cosine*cosine)).addScaledVector(arm,cosine);
                turn.setFromUnitVectors(target,pivotToHip);
            }
            position.add(V(anchor).applyQuaternion(q));
            q.multiply(turn);
            position.sub(V(anchor).applyQuaternion(q));
            tibia=limited;
        }
        leg.ankle.copy(ankleOffset).applyQuaternion(q).add(position);
        tibia.applyQuaternion(q);
        leg.knee.copy(tibia).multiplyScalar(shin).add(leg.ankle);
        // If the ankle correction runs into a knee stop, the foot target
        // must yield, not the length of either link.
        axis.subVectors(leg.hip,leg.knee);
        const double length=axis.length();
        axis.divideScalar(length);
        const double cosine=axis.dot(tibia), bounded=clamp(cosine,minCos,maxCos);
        if (bounded!=cosine || abs(length-thigh)>1e-8) {
            axis.addScaledVector(tibia,-cosine).normalize().multiplyScalar(sqrt(1-bounded*bounded)).addScaledVector(tibia,bounded);
            V delta=leg.hip;
            delta.addScaledVector(axis,-thigh).sub(leg.knee);
            leg.knee.add(delta); leg.ankle.add(delta); position.add(delta);
        }
        leg.flex=acos(bounded);
        return limitedAnkle;
    }
};
} // namespace legs

void initLegs() {
    using namespace legs;
    const Settings& settings=model.settings;
    ankleOffset.set(0,.075,-.35*settings.shoe);
    toePad.set(0,0,popToeFraction*settings.shoe);
    minCos=cos(150*rad); maxCos=cos(5*rad);
    shortest=reach(minCos); longest=reach(maxCos);
    // Outward shoe angles use their difference for the toe bisector.
    // A stagger turns the hip line too.
    const Foot& left=settings.feet[0];
    const Foot& right=settings.feet[1];
    stance=(left.angle-right.angle)*rad/2-.4*atan2(settings.hand*(left.z-right.z),abs(left.x-right.x));
    kick=model.trick==2 ? min(1,settings.spinScale) : 0;
    pop=model.end*settings.hand>0 ? 0 : 1;
}

void constrain(Leg& leg,Sole& foot,int i,const V& anchor,double pointToe) {
    legs::Swing{}.solve(leg,foot,i,anchor,pointToe,true,model.trick>=4 && !anchor.lengthSq());
}

void posture(Body& body,Sole* feet,const Frame& f,double time,double pointToe) {
    using namespace legs;
    const int end=model.end, trick=model.trick;
    const double hand=model.settings.hand, shoe=model.settings.shoe;
    const double snap=model.snap, strike=model.strike, catchTime=model.catchTime;
    const bool bone=trick==1;
    const double shift=bone ? .073 : .042, extend=bone ? .079 : .095;
    Swing swing{};
    body.center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    const V& l=feet[0].position;
    const V& r=feet[1].position;
    const double soleHeight=(l.y+r.y)/2;
    body.pelvis=pelvis(f,hand,soleHeight);
    const double t=time-snap;
    // Unwind for the snap. Face the midpoint of shoe reach relative to
    // the rider, biased by the line between balls, not a spinning deck.
    const double follow=ease((t-64)/135);
    const double ahead=hand*((l.x+r.x)/2-body.center.x);
    const double stagger=atan2(hand*(l.z-r.z),max(2*halfPelvis,hand*(l.x-r.x)));
    // Transfer onto the reaching hip before the snap. Unwind the
    // pelvis sooner than the shoe so the kick can follow through.
    swing.load=kick*(1-ease((t+190)/105));
    const double sweep=kick*ease((t+86)/134)*(1-ease((t-103)/135));
    swing.sweep=sweep;
    const V& guide=end*hand<0 ? l : r;
    swing.thrust=trick==3 ? ease((-end*(guide.x-body.center.x)-.24)/.21) : 0;
    const double yaw=stance*(1-ease((t+120)/110))-end*hand*.14*sweep+
        follow*((bone ? .80 : .24)*atan(ahead/.32)-.14*stagger);
    swing.facing.set(hand*sin(yaw),0,hand*cos(yaw));
    double tilt=0;
    if (end && t>-115 && t<265) {
        const double drive=ease((t+115)/105)*(1-ease((t-(bone ? 66 : 90))/175));
        const double reach=exp(-sq((t-66)/39));
        V arm(end*shift*reach,-.153-extend*reach,-hand*(.192-.041*reach));
        // Rotate about the midsole at ankle height. Translating straight
        // over the toes re-flexes the ankles mid-push. Release the hinge
        // as the kicking hip opens and the feet unload.
        const double hinge=.28*(1-sweep)*(1-ease((t+8)/115));
        if (hinge) {
            const double c=cos(hinge), s=sin(hinge);
            const double h=f.riderY+arm.y-f.y-.083, offset=hand*arm.z+.2*shoe;
            arm.y+=h*(c-1)+offset*s;
            arm.z+=hand*(offset*(c-1)-h*s);
        }
        body.pelvis.lerp(V(body.center).add(arm),drive);
        // Rotate about the pelvis center, never lengthen a leg or move
        // the integrated rider COM to close a reach error.
        tilt=-end*hand*.59*exp(-sq((t-58)/36));
    }
    // A low landing squat alone must not trigger the extension.
    if (bone) {
        // Keep the knee tucked out over the rear shoe until the pull back.
        if (catchTime>=0) swing.returning=ease((time-catchTime-10)/40);
        const double rearHeight=body.center.y-(end*hand>0 ? l.y : r.y);
        const double reach=-end*hand*ahead;
        swing.fold=follow*ease(reach/.08)*ease((.89-rearHeight)/.30);
        const double stretch=follow*ease((reach-.045)/.13)*ease((.94-rearHeight)/.39);
        // Sit toward the raised kick. The rolled shoe lifts the rear
        // ankle; leave room to keep the outside forefoot on the grip.
        body.pelvis.x+=end*.104*stretch;
        body.pelvis.y+=(.060+.038*ease((.68-body.center.y+f.y)/.10))*stretch;
    }
    if (trick>=4 && catchTime>=0) {
        // Give the trailing knee room while the guide takes pressure.
        const double t=time-catchTime;
        const double unwind=1-ease((t-35)/175), tuck=ease((t+105)/105)*unwind;
        swing.fold=.22*tuck;
        tilt-=end*hand*.45*tuck;
        body.pelvis.x+=end*.14*tuck;
        body.pelvis.y-=.028*tuck;
        // Sit back before the incoming truck passes under the tucked heel.
        body.pelvis.z+=hand*(.03*swing.fold-.44*shoe*ease((t+150)/85)*unwind);
    }
    // Seed the scoop with a bent knee. Hike the opposite hip as the
    // guide rides up the kick, then fold under the rider.
    const double dt=time-strike;
    const double press=trick>=4 && strike>0 ? ease(1+dt/150)*(1-ease(dt/155)) : 0;
    if (press) {
        const double start=snap+model.overlap-2;
        const double v=(transfer(time-start)-transfer(dt-3))/(strike+3-start);
        tilt+=press*(end*hand*(.93-1.50*v)-tilt);
    }
    swing.setHipAxis(tilt);
    if (press) {
        const Sole& foot=feet[pop];
        V target=ankleOffset;
        target.applyQuaternion(foot.quaternion).add(foot.position);
        target.x-=end*.23;
        target.y+=.65;
        target.z-=hand*.245;
        target.addScaledVector(swing.hipAxis,pop ? 1 : -1);
        body.pelvis.lerp(target,press);
    }
    body.pelvis.x-=end*.14*sweep;
    body.pelvis.y-=.10*swing.fold+.083*sweep;
    if (bone || !end) {
        // As both feet reach down together retain a heelward hip offset
        // proportional to reach. Blend back into the squat under load.
        const double height=f.riderY-soleHeight;
        const double extension=(end ? follow : 1)*ease((height-.70)/.18);
        const double back=.09+.25*height;
        body.pelvis.z+=extension*(body.center.z-hand*back-body.pelvis.z);
    }
    if (trick==3 && catchTime>=0) {
        // Sit over the catching heel to follow the rising rail without
        // peeling the sole off the pressure point.
        const double t=time-catchTime;
        body.pelvis.z-=hand*.045*ease((t+104)/95)*(1-ease((t-10)/95));
    }
    if (trick>=4 && catchTime>=0) {
        // A raised toe rail uses up ankle bend. Hinge over the heels
        // rather than roll off the pressure point; unwind as deck levels.
        const double catchLoad=ease((time-catchTime+130)/135);
        const double tuck=1-ease((f.riderY-soleHeight-.48)/.37);
        body.pelvis.z-=hand*.14*catchLoad*tuck*ease((.1+hand*f.roll)/.28);
    }
    if (model.landing && time>model.landing->rolling) {
        // Release the landing hinge without moving either planted ball.
        const double u=ease((time-model.landing->rolling)/model.landing->rise);
        body.pelvis.y+=u*(body.center.y-.083-body.pelvis.y);
        body.pelvis.z+=u*(body.center.z-hand*.12-body.pelvis.z);
    }
    const bool drive=strike>0 && trick>=1 && trick<=3;
    const double extension=drive ? (dt<0 ? ease(1+dt/(kick ? 132 : 172)) : sq(1-ease(dt/(kick ? 170 : 191)))) : 0;
    for (int j=0;j<2;j++) {
        const int i=j ? 1-pop : pop;
        Leg& leg=body.legs[i];
        leg.hip=body.pelvis;
        const double point=i==pop ? 0 : pointToe;
        const V& anchor=model.grips[i].anchor;
        const Sole requested=feet[i];
        const bool planted=trick>=4 && catchTime>=0 && time>=catchTime;
        const bool limited=swing.solve(leg,feet[i],i,anchor,point,false,planted);
        if (limited && support(i,feet[i],f,time,requested.quaternion,requested.position)) {
            // Rebuild around the corrected contact, not a visual translation
            // of the sole away from the solved ankle.
            leg.hip=body.pelvis;
            swing.solve(leg,feet[i],i,anchor,point);
        }
        if (i==pop && extension) {
            const Drive& drive=drives[trick];
            extendPop(leg,feet[i],extension,drive);
            // Pivot about the extended hip before solving the other leg.
            // The guide rises with its unloading stroke.
            const double start=snap+model.overlap-2, finish=kick ? 1 : 2;
            const double v=(transfer(time-start)-transfer(dt-finish))/(strike+finish-start);
            double hike=drive.from+(drive.to-drive.from)*v*(1+drive.lead*(1-v));
            if (trick==3) hike+=1.23*ease(dt/60);
            swing.setHipAxis(tilt+extension*(end*hand*asin(hike)-tilt));
            body.pelvis.copy(leg.hip).addScaledVector(swing.hipAxis,i ? 1 : -1);
        }
    }
}

// A requested contact must fit the leg before it can exert a force.
// Predict hip height with the opposite sole over the deck. The paired
// solve uses both shoe heights and the actual concave contact.
bool canPlant(const Frame& f,const Settings& settings,const Foot& grip,int i,double headingHand,double bank) {
    const Q q(f.qx,f.qy,f.qz,f.qw);
    V point(grip.x,.008+profile(grip.x,grip.z),grip.z);
    point.applyQuaternion(q);
    point.y+=f.y;
    V hip=legs::pelvis(f,settings.hand,(f.y+point.y)/2);
    hip.x+=(i ? -1 : 1)*settings.hand*halfPelvis;
    const double yaw=(headingHand<0 ? pi : 0)+(i ? -1 : 1)*grip.angle*rad;
    V ankle(0,.075,-.35*settings.shoe);
    ankle.applyAxisAngle(Y,yaw).applyAxisAngle(X,bank).applyQuaternion(q).add(point);
    const double d=hip.distanceTo(ankle);
    return d>=legs::reach(cos(150*rad)) && d<=legs::reach(cos(5*rad));
}
} // namespace rider
