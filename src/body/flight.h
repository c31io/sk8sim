#pragma once
#include "core.h"

namespace rider {
namespace flight_detail {
// A pelvis offset and hip line, then a thigh rotation, knee flexion,
// shin twist and two ankle angles per side. Grip estimates only seed
// the solve; there are no world-space shoe controls in the trajectory.
constexpr int stride=6+2*8;
using Knot=double[stride];
struct Interval {
    double start,end,dt;
    int count;
    Knot* path;
};
// At most two releases, two catches and one strike between the endpoints.
// Spacing is at least 10 ms (ollie pull widths are at least 28 ms).
// Allow three steps even on a short interval, plus three spline controls.
constexpr int maxIntervals=6, maxKnots=maxTime/10+6*maxIntervals;
static Knot controlsPath[maxKnots], priors[maxKnots];
struct Approach {
    Sole at;
    V velocity;
    Q next;
};
struct Plan {
    double start,end,leave;
    Approach approach[2];
    bool landed;
    const Stroke* pull;
    List<Interval,maxIntervals> intervals;
    List<const Stroke*,2*maxStrokes> pads[2];
    V ankle,edge,toePad,outerPad;
};
static Plan plan{};

// Take up stroke velocity continuously at the ends of the pressure window.
inline double ramp(double t) { return t<=-5 ? 0 : t<5 ? sq(t+5)/20 : t; }
inline double bounded(int channel,double value) {
    if (channel<6) return value;
    switch ((channel-6)%8) {
        case 4: return clamp(value,5*rad,150*rad);
        case 6: return clamp(value,-50*rad,38*rad);
        case 7: return clamp(value,-30*rad,30*rad);
        default: return value;
    }
}

// Hold endpoint poses and tangents. Minimize squared second differences
// of the joint controls in between. The pressure poses are soft priors
// (twice the diagonal bending cost), not prescribed shoe transforms.
static void solveSwing(Knot* path,int count,const bool* constraints) {
    for (int pass=0;pass<48;pass++) {
        double residual=0;
        for (int j=3;j<count;j++) {
            const double weight=constraints[j-1] ? 12 : 0;
            for (int k=0;k<stride;k++) {
                const double neighbors=4*(path[j-1][k]+path[j+1][k])-path[j-2][k]-path[j+2][k];
                const double value=bounded(k,(neighbors+(weight ? weight*priors[j][k] : 0))/(6+weight));
                residual=max(residual,abs(value-path[j][k]));
                path[j][k]=value;
            }
        }
        if (residual<1e-7) break;
    }
}

static void planInterval(Interval& interval,Body& body,Sole* feet) {
    // Clang 15 on Amazon Linux cannot capture structured bindings in lambdas.
    const double start=interval.start, dt=interval.dt;
    const int count=interval.count;
    Knot* const path=interval.path;
    auto knot=[&](double time) { return round((time-start)/dt); };
    bool constraints[maxKnots]{};
    auto mark=[&](int j) { if (j>=0 && j<=count) constraints[j]=true; };
    for (int j=0;j<=3;j++) mark(j);
    mark(count-1); mark(count);
    if (plan.pull) {
        const double level=max(0,model.level);
        mark(knot((start+level)/2)); mark(knot(level));
        for (const Stroke& pulse:model.returns) {
            const double t=model.strike+pulse.start;
            if (&pulse==plan.pull) {
                mark(knot(t)-1);
                mark(knot(t+pulse.width)+1);
            }
            mark(knot(t)); mark(knot(t+pulse.width/2)); mark(knot(t+pulse.width));
        }
    } else {
        // Resolve the moving contact at both ends of either free interval.
        for (const Grip& g:model.grips) {
            for (int offset=-1;offset<=1;offset++) mark(knot(g.free)+offset);
            if (!model.trick) {
                constexpr double fractions[]={.24,.4,.5,.7};
                for (double fraction:fractions) mark(knot(g.free+fraction*(g.meet-g.free)));
            }
            constexpr int offsets[]={-60,-40,-30,-20,-10,0};
            for (int offset:offsets) mark(knot(g.meet+offset));
        }
        for (int j=4;j<count-1;j+=2) mark(j);
    }
    int prev=0;
    for (int j=0;j<=count;j++) {
        if (!constraints[j]) continue;
        const int time=round(start+j*dt), base=j+1;
        supported(body,feet,model.at(time),time);
        V().subVectors(body.pelvis,body.center).toArray(path[base]);
        V().subVectors(body.legs[0].hip,body.pelvis).toArray(path[base],3);
        for (int i=0;i<2;i++) {
            const Leg& l=body.legs[i];
            const int k=6+8*i;
            V x,y,z;
            y.subVectors(l.hip,l.knee).normalize();
            z.subVectors(l.knee,l.ankle).normalize();
            x.crossVectors(z,y).normalize();
            z.crossVectors(x,y);
            Q thighQ,lower,turn;
            thighQ.setFromBasis(x,y,z).toArray(path[base],k);
            if (j && thighQ.dot(turn.fromArray(path[prev],k))<0)
                for (int a=k;a<k+4;a++) path[base][a]*=-1;
            lower.copy(thighQ).multiply(turn.setFromAxisAngle(X,-l.flex));
            // Undo the ankle before measuring axial rotation about the shin.
            turn.setFromAxisAngle(Z,-l.bank);
            x.copy(X).applyQuaternion(turn).applyAxisAngle(X,l.bend).applyQuaternion(feet[i].quaternion)
                .applyQuaternion(lower.invert());
            double twist=atan2(-x.z,x.x);
            if (j) twist-=2*pi*round((twist-path[prev][k+5])/(2*pi));
            path[base][k+4]=l.flex; path[base][k+5]=twist;
            path[base][k+6]=l.bend; path[base][k+7]=l.bank;
        }
        if (base>=3 && base<count)
            for (int a=0;a<stride;a++) priors[base][a]=path[base][a];
        for (int k=prev+1;k<base;k++) {
            const double u=double(k-prev)/(base-prev);
            for (int a=0;a<stride;a++) path[k][a]=(1-u)*path[prev][a]+u*path[base][a];
        }
        prev=base;
    }
    solveSwing(path,count,constraints);
    // Extrapolated end controls make the cubic pass through both the
    // release and the planted pose. Its interior stays inside angle limits.
    const int last=count+1;
    for (int i=0;i<stride;i++) {
        path[0][i]=2*path[1][i]-path[2][i];
        path[last+1][i]=2*path[last][i]-path[last-1][i];
    }
}

// An impact can change the velocity of the contacting leg, not jerk the
// other knee. Match the pelvis and free limb tangents at a support change.
// Adjacent intervals can represent the same rotation with opposite signs.
static void joinSwing(const Interval& before,const Interval& after) {
    Knot *a=before.path+before.count+1, *b=after.path+1;
    for (int part=-1;part<2;part++) {
        const Grip* g=part<0 ? nullptr : &model.grips[part];
        if (g && (after.start<=g->free+1 || after.start>=g->meet)) continue;
        const int offset=part<0 ? 0 : 6+8*part;
        double dot=0;
        if (g) for (int j=offset;j<offset+4;j++) dot+=a[0][j]*b[0][j];
        for (int j=offset;j<offset+(g ? 8 : 6);j++) {
            const double sign=dot<0 && j<offset+4 ? -1 : 1;
            const double velocity=(a[0][j]-a[-1][j]+sign*(b[1][j]-b[0][j]))/(before.dt+after.dt);
            a[-1][j]=bounded(j,a[0][j]-velocity*before.dt);
            b[1][j]=bounded(j,b[0][j]+velocity*sign*after.dt);
            a[1][j]=2*a[0][j]-a[-1][j];
            b[-1][j]=2*b[0][j]-b[1][j];
        }
    }
}

struct Deck { Q board,inverse; V normal; };
struct Swing {
    Leg& l;
    Sole& foot;
    const Frame& f;
    const Deck& deck;
    int i;
    double t,twist;
    Q thighQ;

    void forward() {
        l.knee.copy(Y).applyQuaternion(thighQ).multiplyScalar(-thigh).add(l.hip);
        Q lower,turn;
        lower.copy(thighQ).multiply(turn.setFromAxisAngle(X,-l.flex));
        l.ankle.copy(Y).applyQuaternion(lower).multiplyScalar(-shin).add(l.knee);
        foot.quaternion.copy(lower).multiply(turn.setFromAxisAngle(Y,twist))
            .multiply(turn.setFromAxisAngle(Z,l.bank)).multiply(turn.setFromAxisAngle(X,-l.bend));
        foot.position.copy(l.ankle).sub(V(plan.ankle).applyQuaternion(foot.quaternion));
    }
    // Use the knee to change reach and swing the thigh to put the loaded
    // edge on the pressure track. The ankle angles stay in the joint frame.
    void pullEdge(const V& contact,const V& target) {
        V axis,x,y,delta;
        axis.copy(X).applyQuaternion(thighQ).negate();
        x.subVectors(contact,l.hip);
        y.crossVectors(axis,delta.subVectors(contact,l.knee));
        const double derivative=x.dot(y);
        if (abs(derivative)>1e-6) {
            l.flex=clamp(l.flex+delta.subVectors(target,contact).dot(x)/derivative,5*rad,150*rad);
            forward();
        }
        x.copy(plan.edge).applyQuaternion(foot.quaternion).add(foot.position).sub(l.hip).normalize();
        thighQ.premultiply(Q().setFromUnitVectors(x,delta.subVectors(target,l.hip).normalize()));
        forward();
    }
    double rimGap() const {
        return rimClearance(foot.position,foot.quaternion,deck.inverse,f.y,i ? -1 : 1,model.settings.shoe);
    }
    void support(bool guide) {
        const double slack=1-ease(min(t-ceil(plan.leave),plan.end-t)/45);
        double lastGap=0,step=0,goal=0;
        for (int pass=0;pass<7;pass++) {
            const double gap=rimGap();
            if (!pass) {
                // Take up the last 2 mm progressively instead of stopping the
                // rear ankle in a single frame when it first touches the grip.
                if (guide) goal=.00065+slack*clamp(gap-.00065,0,.010);
                else goal=gap<.0024 ? .0004+sq(max(0,gap+.0016))/.008 : min(.034,gap);
            }
            const double correction=goal-gap;
            if (abs(correction)<.00001) break;
            // Use a stable lever at the ball even as contact switches sides.
            // The secant factor accounts for the actual slope at the rim.
            step=pass && abs(gap-lastGap)>1e-7 ? correction*clamp(step/(gap-lastGap),.45,3) : correction;
            lastGap=gap;
            V axis,x,y,delta;
            axis.copy(X).applyQuaternion(thighQ).negate();
            x.subVectors(foot.position,l.hip).cross(deck.normal);
            const double lever=y.crossVectors(axis,delta.subVectors(foot.position,l.knee)).dot(deck.normal);
            const double scale=step/(x.lengthSq()+lever*lever+1e-6);
            l.flex=clamp(l.flex+scale*lever,5*rad,150*rad);
            const double angle=x.length();
            if (angle) thighQ.premultiply(Q().setFromAxisAngle(x.divideScalar(angle),scale*angle));
            forward();
        }
    }
    // A second pressure interval cannot act through the middle of a
    // tipped-up shoe. Roll onto the local grip tangent, keeping the foot's
    // heading and knee plane. Support the flat pad on the concave's rim.
    void seatPad(const Stroke& p) {
        const double elapsed=t-model.strike-p.start+.25;
        const double after=max(1,min(75,plan.end-model.strike-p.start-p.width));
        const double before=max(1,min(p.rollIn ? p.rollIn : 85,model.strike+p.start-model.grips[i].free));
        const double weight=ease(1+min(elapsed,p.width-elapsed)/(elapsed<0 ? before : after));
        if (!weight) return;
        const double s=(ramp(elapsed)-ramp(elapsed-p.width))/p.width-.5;
        const double px=p.point.x+s*p.slide, pz=p.point.z;
        const double dx=(profile(px+.045,pz)-profile(px-.045,pz))/.09;
        V slope,tip,target;
        Q pad,turn;
        slope.set(-dx,1,0).normalize();
        pad.multiplyQuaternions(deck.inverse,foot.quaternion);
        pad.premultiply(turn.setFromUnitVectors(tip.copy(Y).applyQuaternion(pad),slope));
        // Bank the returning guide onto the same rim used to estimate
        // recovery in the board solve. Leave earlier toe pushes alone.
        const V& padPivot=p.rollIn ? plan.outerPad : plan.toePad;
        if (p.rollIn) pad.multiply(turn.setFromAxisAngle(Z,-.18));
        pad.multiply(turn.setFromAxisAngle(X,p.rollIn ? .06 : .24)).premultiply(deck.board);
        target.set(px,.006+profile(px,pz),pz).applyQuaternion(deck.board);
        target.y+=f.y;
        target.sub(tip.copy(padPivot).applyQuaternion(pad));
        foot.position.lerp(target,weight);
        foot.quaternion.slerp(pad,weight);
        const double gap=rimGap();
        // Only the guiding edge stays against the board while unloaded.
        // Let a free rear shoe lift out with the same blend it came in on.
        const double settle=i ? 0 : ease((plan.end-t)/35);
        foot.position.addScaledVector(deck.normal,(.0007-gap)*(gap>.0007 ? settle : 1));
        // An ankle stop can rotate the far rim through the grip even if
        // the pad stays put. Restore clearance and joint closure together.
        for (int pass=0;pass<5;pass++) {
            constrain(l,foot,i,padPivot);
            if (pass==4) break;
            const double clearance=rimGap();
            if (clearance>=.0006) break;
            foot.position.addScaledVector(deck.normal,.0007-clearance);
        }
    }
    // While one limb is free, constrain only the other limb's loaded
    // pivot. On approach, align above the grip without planting early.
    void intercept(Grip& g) {
        Sole grip{};
        if (t<=g.free) {
            g.anchor.set(0,0,0);
            launch(i,grip,f,t);
            foot.position.copy(g.anchor).applyQuaternion(grip.quaternion).add(grip.position)
                .sub(V(g.anchor).applyQuaternion(foot.quaternion));
            constrain(l,foot,i,g.anchor);
            return;
        }
        if (!g.seat || plan.pull) return;
        const double left=g.meet-t;
        if (model.trick && left>0) {
            const double align=ease(1-left/min(30,(g.meet-g.free)/2));
            if (!align) return;
            const Approach& approach=plan.approach[i];
            grip.position.copy(approach.at.position).sub(V(f.x,0,f.z)).addScaledVector(approach.velocity,-left);
            grip.quaternion.slerpQuaternions(approach.at.quaternion,approach.next,-left);
            foot.position.lerp(grip.position,align);
            foot.quaternion.slerp(grip.quaternion,align);
            // Backward continuation of a planted pad can intersect a
            // faster approaching rail. Keep the rim above it as the
            // clearance closes, then solve the whole leg about that seed.
            const double gap=rimClearance(foot.position,foot.quaternion,deck.inverse,f.y,
                i ? -1 : 1,model.settings.shoe,nullptr,true);
            if (gap<.002) foot.position.addScaledVector(deck.normal,.002-gap);
            constrain(l,foot,i,V());
            return;
        }
        const double align=left<=0 ? 1 : ease((90-left)/50);
        if (align) {
            seat(i,grip,f,max(t,g.meet));
            if (left>0) {
                // Preserve the swing height along the deck normal. World Y
                // would creep across the grip on a leaning or pitching deck.
                const double height=V().subVectors(foot.position,grip.position).dot(deck.normal);
                grip.position.addScaledVector(deck.normal,height);
                foot.position.lerp(grip.position,align);
            } else foot=grip;
            constrain(l,foot,i,V());
        }
    }
    void sample() {
        Grip& g=model.grips[i];
        forward();
        if (!plan.pull || t<=plan.leave) {
            intercept(g);
            // The other foot may still be launching while this one is
            // already approaching an independently discovered contact.
            if (!plan.pull || t<=g.free) return;
        } else {
            const Stroke& pull=*plan.pull;
            const double elapsed=t-model.catchTime+.25;
            const double load=i==pull.foot ? ease(1+min(elapsed,pull.width-elapsed)/24) : 0;
            if (load) {
                const double s=(ramp(elapsed)-ramp(elapsed-pull.width))/pull.width-.5;
                V target,contact;
                target.set(pull.point.x+s*pull.slide,pull.point.y+s*pull.rise-.018,pull.point.z).applyQuaternion(deck.board);
                target.y+=f.y;
                contact.copy(plan.edge).applyQuaternion(foot.quaternion).add(foot.position);
                target.lerp(contact,1-load);
                for (int pass=0;pass<3 && contact.distanceToSquared(target)>1e-10;pass++) {
                    pullEdge(contact,target);
                    contact.copy(plan.edge).applyQuaternion(foot.quaternion).add(foot.position);
                }
            }
            support(i!=pull.foot);
        }
        for (const Stroke* pad:plan.pads[i]) seatPad(*pad);
    }
};
} // namespace flight_detail

inline void initFlight() {
    using namespace flight_detail;
    plan={};
    const Grip* grips=model.grips;
    plan.start=floor(min(grips[0].free,grips[1].free));
    plan.end=max(grips[0].meet,grips[1].meet);
    if (plan.end<=plan.start) return;
    plan.landed=grips[0].seat && grips[1].seat;
    plan.leave=max(grips[0].free,grips[1].free);
    plan.pull=model.drag && model.returns ? &model.returns[0] : nullptr;
    // Cache the one-sided material velocity at each meeting grip.
    // A banking ankle need not turn at the rate of the moving deck.
    if (model.trick && !plan.pull) for (int i=0;i<2;i++) {
        const Grip& g=grips[i];
        if (!g.seat) continue;
        const Frame &at=model.at(g.meet), &after=model.at(g.meet+1);
        Approach& approach=plan.approach[i];
        Sole next{};
        seat(i,approach.at,at,g.meet);
        seat(i,next,after,g.meet+1);
        approach.at.position.add(V(at.x,0,at.z));
        approach.velocity.copy(next.position).add(V(after.x,0,after.z)).sub(approach.at.position);
        approach.next=next.quaternion;
    }
    // A change of support is a hard boundary, not a soft prior. A spline
    // straddling impact would average the incoming swing and loaded stance.
    List<double,maxIntervals+1> cuts{};
    cuts.push(plan.start); cuts.push(plan.end);
    auto insert=[&](double t) {
        if (t<=plan.start || t>=plan.end) return;
        int j=1;
        while (cuts[j]<t) j++;
        if (cuts[j]==t) return;
        cuts.push(t);
        for (int k=cuts.length-1;k>j;k--) cuts[k]=cuts[k-1];
        cuts[j]=t;
    };
    const int strike=round(model.strike);
    insert(strike);
    for (const Grip& g:model.grips) {
        insert(plan.pull ? ceil(g.free) : floor(g.free));
        insert(g.meet);
    }
    const double spacing=plan.pull ? plan.pull->width/2 : !model.trick ? 20 : 10;
    Body body{};
    Sole feet[2]{};
    int used=0;
    for (int j=1;j<cuts.length;j++) {
        const double start=cuts[j-1],end=cuts[j];
        const int count=int(max(3,ceil((end-start)/spacing)));
        if (used+count+3>maxKnots) __builtin_trap();
        Interval& next=plan.intervals.push({start,end,(end-start)/count,count,controlsPath+used});
        used+=count+3;
        planInterval(next,body,feet);
        // The popping leg itself reverses at the ground strike. Averaging
        // its approach with the rebound would drag the toe through the kick.
        if (j>1 && start!=strike) joinSwing(plan.intervals[j-2],next);
    }
    const double shoe=model.settings.shoe;
    plan.ankle.set(0,.075,-.35*shoe);
    if (plan.pull) {
        plan.edge.set(plan.pull->foot ? -forefoot.x : forefoot.x,0,forefoot.z).multiplyScalar(shoe);
        plan.toePad.set(0,0,.264*shoe);
        plan.outerPad.set(outside.x*shoe,0,outside.z*shoe);
        const Stroke* guide=nullptr;
        for (const Stroke& p:model.pulses) {
            if (!p.strike) continue;
            if (!guide && p.foot==model.lead) guide=&p;
            else plan.pads[p.foot].push(&p);
        }
        for (const Stroke& p:model.returns)
            if (p.strike && &p!=plan.pull) plan.pads[p.foot].push(&p);
    }
}

inline bool flight(Body& out,Sole* feet,const Frame& f,double t) {
    using namespace flight_detail;
    if (!plan.intervals || t<=plan.start || (plan.landed && t>=plan.end)) return false;
    int index=0;
    while (index+1<plan.intervals.length && plan.intervals[index].end<=t) index++;
    const Interval& interval=plan.intervals[index];
    const double u=min(interval.count,(t-interval.start)/interval.dt);
    const int j=int(min(interval.count-1,floor(u)));
    const double a=u-j,b=1-a,a3=pow(a,3),b3=pow(b,3);
    const double w0=b3/6,w1=(4-6*a*a+3*a3)/6,w2=(4-6*b*b+3*b3)/6,w3=a3/6;
    Knot state{};
    const Knot* path=interval.path+j;
    for (int i=0;i<stride;i++) state[i]=w0*path[0][i]+w1*path[1][i]+w2*path[2][i]+w3*path[3][i];
    Deck deck{};
    deck.board.set(f.qx,f.qy,f.qz,f.qw);
    deck.normal.copy(Y).applyQuaternion(deck.board);
    deck.inverse.copy(deck.board).invert();
    out.center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    out.pelvis.fromArray(state).add(out.center);
    for (int i=0;i<2;i++) {
        Leg& l=out.legs[i];
        const int k=6+8*i;
        l.hip.fromArray(state,3).setLength(i ? -halfPelvis : halfPelvis).add(out.pelvis);
        Swing swing{l,feet[i],f,deck,i,t,state[k+5],{}};
        swing.thighQ.fromArray(state,k).normalize();
        l.flex=state[k+4]; l.bend=state[k+6]; l.bank=state[k+7];
        swing.sample();
    }
    return true;
}
} // namespace rider
