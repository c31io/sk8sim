#pragma once
#include "core.h"

namespace rider {
namespace contact {

V normal;
static Q deck,inverse;
static double frameY;
static double rearLoad,rearLift,guideLift;
static bool flip,shove;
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
    frameY=0;
    flip=model.trick==3 || model.trick==2;
    shove=model.scoop!=nullptr;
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
            // Release the outgoing guide before the next moving contact.
            if (!l.i && flip && !model.settings.sliding) {
                for (const Stroke& p:model.pulses) if (p.strike && !p.foot) {
                    const double from=model.snap+model.overlap,engage=model.strike+p.start-.25;
                    if (engage>from) intervals.push({from,engage});
                    break;
                }
            }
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
    rearLoad=shove && t>=model.snap && t<model.grips[1].free ? frame.right : 0;
    rearLift=0;
    if (model.drag || flip || shove) {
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
        if (model.drag && !l.i) {
            // Between pressure intervals the guide travels with the
            // rider. Only the rear shoe follows the deck during the pull.
            local.subVectors(sole.position,body.center);
        } else if (model.drag) {
            // A planted rear toe is a pivot, not a welded shoe. Transfer
            // to the free station as the pressure disappears.
            const double unload=ease((l.off-t)/30);
            l.rollRoom=.32*ease((t-model.snap+60)/62)*unload;
            if (l.rollRoom) {
                l.pad.copy(g.anchor);
                l.pivot.copy(l.pad).applyQuaternion(sole.quaternion);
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
            const double recover=min(95,(g.meet-g.free)/2);
            const double lead=l.i ? 100 : 50;
            const double load=ease((t-model.snap+lead)/(lead+35));
            // A sustained scoop keeps a wider loaded patch than a flick.
            // Give the two sweep directions the same rolling freedom.
            const double pivot=flip ? 1 : shove ? (l.i ? .4 : .25) : 0;
            const double bearing=1-ease((t-g.free)/recover);
            l.rollRoom=pivot*load*bearing;
            if (l.rollRoom) {
                // The rolling patch ceases to be a pivot on separation.
                // Carry ball velocity, not rotation about the departed pad.
                l.pad.copy(t>g.free ? g.releaseAnchor : g.anchor).multiplyScalar(bearing);
                l.pivot.copy(l.pad).applyQuaternion(sole.quaternion);
            }
        }
        if (!l.freedom) {
            x.low=x.high=local.x;
            z.low=z.high=local.z;
            h.low=h.high=local.y;
        } else if (model.drag && !l.i) {
            x.low=z.low=h.low=-inf;
            x.high=z.high=h.high=inf;
        } else if (model.drag) {
            const double radius=forefoot.x*shoe;
            // A departing toe can overhang the tail; don't teleport the
            // ball inward by a whole forefoot radius at separation.
            x.low=-.390;
            x.high=0;
            z.low=-railWidth+radius/2;
            z.high=-z.low;
            h.low=.0004;
            h.high=.034;
            x.axis.copy(X).applyQuaternion(deck);
            z.axis.copy(Z).applyQuaternion(deck);
            h.axis.copy(normal);
        } else {
            // A free station moves with the rider. Reach opens extra
            // lateral room; it never prescribes a direction or a path.
            const double room=ease(slack/55);
            // A heel-led kick can carry the ankle a shin length away
            // from the release-to-catch chord before the knee folds back.
            const double span=trick==3 && !l.i && t>g.free ? 1.5*shoe : trick ? .35*shoe : .015;
            const double along=trick ? span*room : span*ease(min(t-g.free,g.meet-t-40)/55);
            const double width=along+(g.kick && model.settings.reach ? .5*shoe*room : 0);
            const double lift=.075*room;
            const double down=trick ? 1 : 1-ease((t-g.free)/120)*ease((g.meet-t)/120);
            x.low=local.x-along; x.high=local.x+along;
            z.low=local.z-width; z.high=local.z+width;
            h.low=local.y-lift*down; h.high=local.y+lift;
            // Preserve solved tangents between planning knots at both
            // ends; clipping them back into the seed makes a velocity step.
            const bool departing=flip && t<(g.free+g.meet)/2;
            if (trick && !planning && (departing || slack<5*dt)) {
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
        if (model.drag && l.i) {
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
    if (!l.i) guideLift=0;
    const bool approaching=(flip || shove) && model.grips[l.i].seat && !l.rollRoom &&
        l.freedom && l.freedom<.5 && normal.y>.5;
    const bool rolling=l.rollRoom && (shove || (l.i && !l.freedom) || (flip && !l.i && normal.y>.5));
    if (approaching || rolling) {
        // The turning rail can still touch the shoe just after toe-off.
        const double gap=rimClearance(l.ball,l.foot,inverse,deckY,l.i ? -1 : 1,shoe,&lever,l.freedom!=0);
        l.support=clamp((.0015-gap)/.002,0,1);
        if (l.support) {
            l.lever.copy(lever).applyQuaternion(deck);
            if (l.rollRoom) l.lever.sub(lever.copy(l.pad).applyQuaternion(l.foot));
            const double lift=l.support==1 ? .0005-gap : .001*sq(l.support);
            l.ball.addScaledVector(normal,lift);
            if (l.i && rearLoad) rearLift=lift;
            if (!l.i) guideLift=lift;
        }
    }
}

void derivative(Link& l,const V& axis,V& out) {
    V lever=l.rig.offset;
    if (l.rollRoom) lever.sub(l.pad);
    out.crossVectors(axis,lever.applyQuaternion(l.foot));
    if (l.support) out.addScaledVector(normal,-l.support*lever.crossVectors(axis,l.lever).dot(normal));
    if (model.drag && l.i && l.freedom) out.addScaledVector(normal,-lever.crossVectors(axis,l.lever).dot(normal));
}

// Near inversion the sole can pass from one face to the other only
// around an edge. Measure both the finite rail and the graphic, using
// the active surface normal for the angular and positional Jacobians.
double laminateGap(const Link& l,V& lever,V& outward,double clearance) {
    V origin=l.ball;
    origin.y-=frameY;
    origin.applyQuaternion(inverse);
    const Q relative=Q().multiplyQuaternions(inverse,l.foot);
    const double shoe=model.settings.shoe;
    double gap=inf;
    const double bias=railWidth*max(0,normal.y);
    auto test=[&](const V& arm) {
        const V point=V(origin).add(arm);
        const double x=endOffset(point.x);
        const double edge=railWidth*(sqrt(sq(x/endRadius)+sq(point.z/railWidth))-1);
        if (edge>=min(gap,2*clearance)) return;
        const double y=point.y-profile(point.x,point.z);
        // While the grip faces up the shoe approaches from that face.
        // As it turns edge-on, let the shorter escape around the rail
        // take over before allowing the opposite face to carry the gap.
        const double face=abs(y+bias)-bias-.006;
        if (face>=gap) return;
        gap=max(edge,face);
        lever=arm;
        if (edge>face) outward.set(x/sq(endRadius),0,point.z/sq(railWidth)).normalize().applyQuaternion(deck);
        else outward.copy(normal).multiplyScalar(y< -bias ? -1 : 1);
    };
    test(V());
    for (const RimPoint& p:rim)
        test(V((l.i ? -1 : 1)*p.x*shoe,0,p.z*shoe).applyQuaternion(relative));
    return gap-clearance;
}

// Linearize clearance at the nearest rim point about the shoe pivot.
int clearRail(Link& l,int row,double* r,bool refining) {
    if (!flip && !shove && !(model.drag && !l.i)) return row;
    const bool corner=flip && !l.i && l.rollRoom;
    if (!l.freedom && !corner) return row;
    // The rising rail needs full sole clearance well before the leg
    // finishes releasing its contact constraint.
    const double clearance=max(corner ? .0013 : 0,.008*min(1,4*l.freedom));
    V lever{},outward=normal;
    // Penalize a loaded pad's uncorrected gap. The unilateral lift
    // protects the rim, but cannot carry the pressure point with it.
    const double gap=normal.y<.5 ? laminateGap(l,lever,outward,clearance) :
        rimClearance(l.ball,l.foot,inverse,frameY,l.i ? -1 : 1,model.settings.shoe,&lever,true)-clearance
            -(corner ? guideLift : 0);
    // A late flick can leave the moving rail within one solve step of
    // the unloaded toe. Fade out its normal stiffness across one more
    // clearance width instead of dropping the row the instant it clears.
    // This damps the step only: never attract the shoe back to the deck.
    const double band=refining && l.freedom ? clearance : 0;
    if (gap>=band) return row;
    const double stiffness=gap>0 ? 1-ease(gap/band) : 1;
    lever.applyQuaternion(deck);
    if (l.rollRoom) lever.sub(V(l.pad).applyQuaternion(l.foot));
    lever.cross(outward);
    for (Param* p:params) p->jac[row]=0;
    const double pivot=corner ? (l.freedom ? l.rollRoom : 1) : 0;
    const double weight=stiffness*(14+86*pivot);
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
    if (!model.drag || !l.i) {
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
            const int left=int(ceil(lo/dt))+4,right=int(floor(hi/dt))-4;
            if (left*dt+dt<hi) edges.push({lo,left*dt-lo,index,left,boundary(l,lo,1)});
            if (right>=left && model.grips[l.i].seat)
                edges.push({hi,right*dt-hi,index,right,boundary(l,hi,-1)});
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
