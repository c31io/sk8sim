#pragma once
#include "core.h"

namespace rider {
namespace contact {

V normal;
static Q deck,inverse;
static double frameRoll,frameY;
static double rearLoad,rearLift;
static bool heelFlip,flip,shove;
static double railPenalty;
static bool railCrossing;
static constexpr double dt=5;

// A contact belongs to one shoe. Wheels leaving the ground do not free
// the scooping foot, and intercepting a rail doesn't lock its partner.
struct Swing { double off,on,rollIn=95; };
static List<Swing,2*maxStrokes+1> swings[2];
static Param stations[2][3];

// Each strike can open one interval, plus one final approach per shoe.
static constexpr int maxSwings=2*maxStrokes+2;
struct Tangent { V at,slope; };
struct Edge {
    double t,width;
    int index,knot;
    Tangent from;
    const Tangent* end=nullptr;
};
static List<Edge,2*maxSwings> edges;
static List<Tangent,maxSwings> ends;
static int stride;

void init() {
    edges.clear();
    ends.clear();
    stride=0;
    normal=V();
    deck=inverse=Q();
    frameRoll=frameY=0;
    heelFlip=model.trick==3;
    flip=heelFlip || model.trick==2;
    shove=model.trick>=4;
    List<const Stroke*,2*maxStrokes> strokes{};
    if (model.drag) {
        // Stable start order, with pulses before returns for equal times.
        auto collect=[&](const auto& list) {
            for (const Stroke& p:list) if (p.strike) {
                int j=strokes.length;
                strokes.push(&p);
                while (j>0 && strokes[j-1]->start>p.start) {
                    strokes[j]=strokes[j-1];
                    --j;
                }
                strokes[j]=&p;
            }
        };
        collect(model.pulses);
        collect(model.returns);
    }
    for (Link& l:pose.links) {
        const Grip& g=model.grips[l.i];
        auto& intervals=swings[l.i];
        intervals.clear();
        l.station.clear();
        l.off=l.freedom=l.rollRoom=l.support=0;
        l.pad=l.pivot=V();
        if (model.drag) {
            double off=model.snap;
            while (off<model.strike) {
                const Frame& f=model.at(off+1);
                if (!((l.i ? f.right : f.left)>0)) break;
                ++off;
            }
            l.off=off;
            for (const Stroke* p:strokes) if (p->foot==l.i) {
                // The pressure sampler evaluates a quarter ms into the step.
                const double start=model.strike+p->start-.25;
                if (start>=model.drag->plant) break;
                if (start>off) intervals.push({off,start,p->rollIn ? p->rollIn : 95});
                off=max(off,start+p->width);
            }
            if (model.drag->plant>off) intervals.push({off,model.drag->plant});
        } else if (model.trick!=1 && g.meet>g.free && (!model.end || model.strike>0)) {
            intervals.push({g.free,g.meet});
        } else continue;
        for (int j=0;j<3;++j) {
            Param& p=stations[l.i][j];
            p={};
            variable(p,0,0,j==2 ? .012 : .008);
            p.spatial=true;
            p.axis=j==0 ? X : j==1 ? Z : Y;
            l.station.push(&p);
        }
    }
}

void limits(double t,Body& body,Sole* soles,double deckY,const double* seed,bool planning,const Frame& frame) {
    const int trick=model.trick;
    const double shoe=model.settings.shoe;
    rearLoad=(shove || model.settings.legPop) && t>=model.snap && t<model.grips[1].free ? frame.right : 0;
    rearLift=0;
    if (model.drag || flip || shove) {
        frameRoll=frame.roll;
        frameY=frame.y;
        deck.set(frame.qx,frame.qy,frame.qz,frame.qw);
        inverse.copy(deck).invert();
        normal.copy(Y).applyQuaternion(deck);
    }
    for (Link& l:pose.links) {
        if (!l.station) continue;
        const Sole& sole=soles[l.i];
        const Grip& g=model.grips[l.i];
        Param &x=*l.station[0], &z=*l.station[1], &h=*l.station[2];
        V local{};
        double slack=0;
        for (const Swing& s:swings[l.i])
            slack=max(slack,min(t-s.off,(s.on-t)*(95/s.rollIn)));
        l.freedom=ease(slack/95);
        if (model.drag) {
            // A planted rear toe is a pivot, not a welded shoe. Transfer
            // to the free station as the pressure disappears.
            if (l.i) {
                const double unload=ease((l.off-t)/30);
                l.rollRoom=.32*ease((t-model.snap+60)/62)*unload;
                if (l.rollRoom) {
                    l.pad.copy(g.anchor);
                    l.pivot.copy(l.pad).applyQuaternion(sole.quaternion);
                }
            }
            const bool active=t>=l.off-2*dt && t<=model.drag->plant+2*dt;
            local.copy(sole.position);
            local.y-=deckY;
            local.applyQuaternion(inverse);
            local.y=active && (!seed || !l.freedom) ?
                rimClearance(sole.position,sole.quaternion,inverse,deckY,l.i ? -1 : 1,shoe) : 0;
        } else {
            local.subVectors(sole.position,body.center);
            // Roll the ankle about the pressure point, not the origin of
            // the shoe. Unwind that pivot as the shoe leaves the grip.
            const double recover=heelFlip ? 145 : 80;
            const double lead=l.i ? 100 : 50;
            const double load=heelFlip ? ease((t-model.snap)/model.popWidth) : ease((t-model.snap+lead)/(lead+35));
            // Frontside swivels on the toe tip. Backside braces the
            // forefoot until the tail rebounds, then rolls onto the ball.
            double pivot=0;
            if (flip) pivot=heelFlip && !l.i ? .25 : 1;
            if (shove) pivot=!l.i ? .25 : trick==4 ? .4 : .3*ease((t-model.strike+10)/55);
            l.rollRoom=pivot*load*ease(1+(g.free-t)/recover);
            if (l.rollRoom) {
                // The rolling patch ceases to be a pivot on separation.
                // Carry ball velocity, not rotation about the departed pad.
                if (l.i && model.settings.legPop && t>g.free) l.pad=V();
                else l.pad.copy(t>g.free ? g.releaseAnchor : g.anchor).multiplyScalar(ease(1+(g.free-t)/(recover-15)));
                l.pivot.copy(l.pad).applyQuaternion(sole.quaternion);
            }
        }
        if (!l.freedom) {
            x.low=x.high=local.x;
            z.low=z.high=local.z;
            h.low=h.high=local.y;
        } else if (model.drag) {
            const double radius=forefoot.x*shoe;
            x.low=l.i ? -.390+radius : 0;
            x.high=l.i ? 0 : .415-radius;
            z.low=-railWidth+radius/2;
            z.high=-z.low;
            h.low=.0004;
            h.high=.034;
            x.axis.copy(X).applyQuaternion(deck);
            z.axis.copy(Z).applyQuaternion(deck);
            h.axis.copy(normal);
        } else {
            // Free stations use the translating COM, never the spinning deck.
            // On a shove, settle onto the lateral line of travel first.
            // Keep longitudinal reach free until the incoming grip arrives.
            const double align=shove ? 30 : trick ? 0 : 40;
            // Trust region around the joint-space seed. The heel has a
            // longer lever than the toe, and less room beside the rising rail.
            const double reach=heelFlip ? (l.i ? .115 : .030) : trick ? .065 : .015;
            const double width=reach*ease(min(t-g.free,g.meet-t-align)/55);
            const double lift=(heelFlip ? (l.i ? .105 : .025) : .075)*ease(slack/55);
            // Keep some lift in reserve for the turning rail so the rear
            // shoe can descend into the catch without a second pickup.
            const double down=flip ? ease((g.meet-t-90)/85) : shove ? .84 : trick ? 1 :
                1-ease((t-g.free)/120)*ease((g.meet-t)/120);
            // A banked guide can swing the outer toe past the knee
            // without translating the ball by the same distance.
            const double along=g.kick ? .5*shoe*ease(slack/55) : shove ? reach*ease(slack/55) : width;
            x.low=local.x-along; x.high=local.x+along;
            z.low=local.z-width; z.high=local.z+width;
            h.low=local.y-lift*down; h.high=local.y+lift;
            // During replay retain the solved departure tangent, rather than
            // clipping it back into the seed envelope between planning knots.
            const bool departing=model.settings.legPop && l.i && t<(g.free+g.meet)/2;
            if (trick && !planning && (departing || t<g.free+5*dt)) {
                x.low=z.low=h.low=-inf;
                x.high=z.high=h.high=inf;
            }
        }
        x.value=clamp(local.x,x.low,x.high);
        z.value=clamp(local.z,z.low,z.high);
        h.value=clamp(local.y,h.low,h.high);
    }
}

void project(Link& l,Body& body,double deckY,Sole& sole) {
    const double shoe=model.settings.shoe;
    V lever{};
    if (l.freedom) {
        const Param &x=*l.station[0], &z=*l.station[1], &h=*l.station[2];
        if (model.drag) {
            V local(x.value,0,z.value);
            local.applyQuaternion(deck);
            local.y+=deckY;
            const double gap=rimClearance(local,l.foot,inverse,deckY,l.i ? -1 : 1,shoe,&l.lever,false,.0006);
            l.lever.applyQuaternion(deck);
            l.ball.copy(local).addScaledVector(normal,h.value-gap);
        } else l.ball.set(x.value,h.value,z.value).add(body.center);
    } else l.ball.copy(sole.position);
    if (l.rollRoom) l.ball.add(l.pivot).sub(lever.copy(l.pad).applyQuaternion(l.foot));
    // A rolling contact can seat the rim before the pressure pad.
    // Close the unilateral gap and differentiate about the loaded pad.
    l.support=0;
    if (l.rollRoom && (shove || (l.i && !l.freedom))) {
        // The turning rail can still touch the shoe just after toe-off.
        const double gap=rimClearance(l.ball,l.foot,inverse,deckY,l.i ? -1 : 1,shoe,&lever,l.freedom!=0);
        l.support=clamp((.0015-gap)/.002,0,1);
        if (l.support) {
            l.lever.copy(lever).applyQuaternion(deck).sub(lever.copy(l.pad).applyQuaternion(l.foot));
            const double lift=l.support==1 ? .0005-gap : .001*sq(l.support);
            l.ball.addScaledVector(normal,lift);
            if (l.i && rearLoad) rearLift=lift;
        }
    }
}

void derivative(Link& l,const V& axis,V& out) {
    V lever=l.rig.offset;
    if (l.rollRoom) lever.sub(l.pad);
    out.crossVectors(axis,lever.applyQuaternion(l.foot));
    if (l.support) out.addScaledVector(normal,-l.support*lever.crossVectors(axis,l.lever).dot(normal));
    if (model.drag && l.freedom) out.addScaledVector(normal,-lever.crossVectors(axis,l.lever).dot(normal));
}

// A free shoe can pass from grip to graphic side only around the edge.
// At the crossing use the outward normal of the rounded planform, not
// a face normal that changes sign halfway through a turn.
double edgeGap(const Link& l,V& lever,V& outward) {
    V origin=l.ball;
    origin.y-=frameY;
    origin.applyQuaternion(inverse);
    const Q relative=Q().multiplyQuaternions(inverse,l.foot);
    const double shoe=model.settings.shoe;
    double gap=0;
    for (const RimPoint& p:rim) {
        V arm((l.i ? -1 : 1)*p.x*shoe,0,p.z*shoe);
        arm.applyQuaternion(relative);
        const V point=V(origin).add(arm);
        const double height=abs(point.y-profile(point.x,point.z));
        if (height>=.030) continue;
        const double x=endOffset(point.x);
        const double radius=hypot(x/endRadius,point.z/railWidth);
        const double d=(railWidth*(radius-1)-.008)*ease((.030-height)/.016);
        if (d<gap) {
            gap=d;
            lever=arm;
            outward.set(x/sq(endRadius),0,point.z/sq(railWidth)).normalize().applyQuaternion(deck);
        }
    }
    return gap;
}

// Linearize clearance at the nearest rim point about the shoe pivot.
int clearRail(Link& l,int row,double* r,bool refining) {
    if (!flip) return row;
    const bool corner=!heelFlip && !l.i && l.rollRoom;
    if (!l.freedom && !corner) return row;
    // The rising rail needs full sole clearance well before the leg
    // finishes releasing its contact constraint.
    const bool departing=model.settings.legPop && l.i && l.freedom;
    const double clearance=max(corner && model.settings.legPop ? .002 : corner || departing ? .0013 : 0,
        .008*min(1,4*l.freedom));
    V lever{},outward=normal;
    const double gap=abs(frameRoll)>pi/2 ? edgeGap(l,lever,outward) :
        rimClearance(l.ball,l.foot,inverse,frameY,l.i ? -1 : 1,model.settings.shoe,&lever,true)-clearance;
    // A late flick can leave the moving rail within one solve step of
    // the unloaded toe. Fade out its normal stiffness across one more
    // clearance width instead of dropping the row the instant it clears.
    // This damps the step only: never attract the shoe back to the deck.
    const double band=refining && model.settings.legPop && !l.i && l.freedom && abs(frameRoll)<=pi/2 ?
        clearance : 0;
    if (gap>=band) return row;
    const double stiffness=gap>0 ? 1-ease(gap/band) : 1;
    lever.applyQuaternion(deck);
    if (l.rollRoom) lever.sub(V(l.pad).applyQuaternion(l.foot));
    lever.cross(outward);
    for (Param* p:params) p->jac[row]=0;
    // The reaching shoe clears the rail on its toe pivot. With a neutral
    // arc the rail can still be passing under the sole as the pivot ends.
    // Transfer stiffness continuously there, keeping the same rim gap.
    if (!l.i && l.freedom && gap<-(model.settings.legPop ? .001 : .008)) railCrossing=true;
    const double edge=railPenalty && !l.i ? railPenalty*ease(1-abs(normal.y)) : 0;
    const double pivot=corner || departing ? l.rollRoom : 0;
    const double weight=stiffness*(corner && model.settings.reach ? 100 : 6+94*max(edge,pivot));
    for (Param* p:l.station) p->jac[row]=weight*p->axis.dot(outward);
    for (Param* p:l.boot) p->jac[row]=weight*p->axis.dot(lever);
    r[row]=weight*min(0,gap);
    return row+1;
}

// A pressure interval need not start or end on a planning knot. Join
// the loaded position and its one-sided velocity to the interior cubic.
static V stationAt(const Link& l,double t) {
    const Frame& f=model.at(t);
    Body body{};
    Sole feet[2]{};
    seedAt(body,feet,f,t);
    const Sole& sole=feet[l.i];
    V local=sole.position;
    if (!model.drag) {
        local.sub(body.center);
        return V(local.x,local.z,local.y);
    }
    inverse.set(f.qx,f.qy,f.qz,f.qw).invert();
    local.y-=f.y;
    local.applyQuaternion(inverse);
    return V(local.x,local.z,rimClearance(sole.position,sole.quaternion,inverse,f.y,l.i ? -1 : 1,model.settings.shoe));
}

static Tangent boundary(const Link& l,double t,double direction) {
    const V at=stationAt(l,t);
    V slope=stationAt(l,t-direction);
    for (int j=0;j<3;++j) slope[j]=(at[j]-slope[j])*direction;
    return {at,slope};
}

void joins(int n) {
    stride=n;
    edges.clear();
    ends.clear();
    if (!model.trick) return;
    for (const Link& l:pose.links) for (const Swing& s:swings[l.i]) {
        const double lo=floor(s.off),hi=ceil(s.on);
        if (hi-lo<=1) continue;
        const int index=l.station[0]->index;
        if (!model.drag) {
            const int left=int(ceil(lo/dt))+4;
            if (left*dt+dt<hi) edges.push({lo,left*dt-lo,index,left,boundary(l,lo,1)});
            continue;
        }
        const Tangent a=boundary(l,lo,1), b=boundary(l,hi,-1);
        if (hi-lo<2*dt) edges.push({lo,hi-lo,index,0,a,&ends.push(b)});
        else {
            const int mid=round((lo+hi)/(2*dt));
            const int left=int(min(mid,ceil(lo/dt)+(lo<model.release ? 2 : 3)));
            const int right=int(max(mid,floor(hi/dt)-(hi<model.release ? 1 : 3)));
            edges.push({lo,left*dt-lo,index,left,a});
            edges.push({hi,right*dt-hi,index,right,b});
        }
    }
}

void join(double time,const double* path,double* seed) {
    for (const Edge& e:edges) {
        const double v=(time-e.t)/e.width;
        if (v<=0 || v>=1) continue;
        for (int k=0;k<3;++k) {
            const int m=e.knot*stride+e.index+k;
            const double to=e.end ? e.end->at[k] : path[m];
            const double rate=e.end ? e.end->slope[k] : (path[m+stride]-path[m-stride])/(2*dt);
            const double at=e.from.at[k];
            seed[e.index+k]=at+(to-at)*ease(v)+e.width*v*(1-v)*((1-v)*e.from.slope[k]-v*rate);
        }
    }
}

} // namespace contact
} // namespace rider
