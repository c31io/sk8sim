#pragma once
#include "core.h"

namespace rider {
namespace gripPlan {
// Assumed active ankle recovery speed, radians per millisecond.
constexpr double ankleRate=.010;

// Integrate two linear velocity ramps with a constant-speed crossing
// between them. Solve the crossing speed from the distance (m, ms).
struct Glide {
    double duration,turn,start,end,v0,v1,brake,v;
    double operator()(double t) const {
        if (t<turn) return start+t*(v0+.5*(v-v0)*t/turn);
        const double left=duration-t;
        if (left<brake) return end-left*(v1+.5*(v-v1)*left/brake);
        return start+v*t+.5*turn*(v0-v);
    }
};
Glide glide(double duration,double turn,double start,double end,double v0,double v1,double braking=.20) {
    const double brake=braking*duration;
    const double v=(end-start-.5*(turn*v0+brake*v1))/(duration-.5*(turn+brake));
    return {duration,turn,start,end,v0,v1,brake,v};
}

Q board(const Frame& f) { return Q(f.qx,f.qy,f.qz,f.qw); }

// A grip describes release, task-space planning cues and reattachment.
// Only the contact phases run at playback. Flight is solved in joint space.
struct Plan {
    int i;
    double side,shoe,hand;
    const Foot *foot,*target;
    const Stroke *guide,*rear,*intercept;
    const RimPoint *bearing,*edge;
    bool flip,bone,sliding,shove,scooping,descending;
    double initial,finalHeading,slideStart,engage,off,flick,twist,leave,lead,scoopHeading,startToe;
    V tip,firstAnchor,anklePivot,approach,rails[4],toePad;
    Sole first,take,from,to,grip;
    Q startRotation,catchPose,airborne;
    double plantedLift,tipHeight,releaseY,startX,startZ,endX,endZ,duration;
    // Continuous drag and pull.
    const Stroke* stroke;
    double pullStart,flatten,lean,outward,towardToe,pocket;
    // Free swing and interception.
    Glide reachX,reachZ;
    double vy,crest,peak,alignFrom,alignUntil,lift,sideReach,alongReach,ankleFlick,bankFlick;

    Grip& stages() const { return model.grips[i]; }
    double heading(const Foot& f,double h) const { return (h<0 ? pi : 0)+side*f.angle*pi/180; }
    bool catchesFlip() const { return flip && intercept; }

    void planted(Sole& out,const Frame& f,double x,double z,double angle,bool setup=false) const {
        const Q q=board(f);
        out.position.set(x,profile(x,z)+.008,z).applyQuaternion(q);
        out.position.y+=f.y;
        // A planted shoe bridges the concave. Pitch with the kick, but
        // don't tip across the board on the tangent beneath the ball.
        const double d=bone ? .10*shoe : .0005;
        V normal(profile(x-d,z)-profile(x+d,z),2*d,setup ? 0 : profile(x,z-d)-profile(x,z+d));
        normal.normalize();
        out.quaternion.copy(q).multiply(Q().setFromUnitVectors(Y,normal));
        out.quaternion.multiply(Q().setFromAxisAngle(Y,angle));
    }

    // A tangent at the ball cuts into the concave when the shoe flattens
    // across a kick. Support the rigid outline on the high part of the grip.
    bool clearRim(Sole& out,const Frame& f,bool locked) {
        double rise=plantedLift;
        const Q q=board(f);
        if (!locked || rise<0) {
            Q rotation=q;
            rotation.invert();
            V normal=out.position;
            normal.y-=f.y;
            normal.applyQuaternion(rotation);
            rotation.multiply(out.quaternion);
            rise=0;
            // Include the small patch between rim samples at a rail.
            const double skin=bone ? .008 : shove && !foot->pop && !locked ? .009 : .0076;
            for (const auto& p:rim) {
                V shift(side*p.x*shoe,0,p.z*shoe);
                shift.applyQuaternion(rotation).add(normal);
                if (abs(shift.z)<=halfWidth(shift.x)) rise=max(rise,skin+profile(shift.x,shift.z)-shift.y);
            }
            if (locked) plantedLift=rise;
        }
        if (rise>0) out.position.add(V(0,rise+.00001,0).applyQuaternion(q));
        return rise>0;
    }

    // Move the pressure across the sole as it banks, lifting the ball
    // by the full rotated edge height even partway through the transfer.
    void bank(Sole& out,double x,double z,double amount,const Q& rotation) const {
        V shift(side*x,0,z);
        shift.applyQuaternion(rotation);
        shift.x*=amount;
        shift.z*=amount;
        stages().anchor.copy(shift).multiplyScalar(shoe).applyQuaternion(Q(rotation).invert());
        out.position.sub(shift.multiplyScalar(shoe).applyQuaternion(out.quaternion));
        out.quaternion.multiply(rotation);
    }

    // Roll onto the anatomical outside edge, then around the corner of
    // the sole for a flick. The ball marker rises away from the grip.
    void drag(Sole& out,double roll,double corner,double bankAngle) const {
        // The toe-down pitch supplies part of the slope toward the
        // loaded corner, so the bank alone aims less far around the toe.
        const double a=mix(bearing->a,stages().kick ? .78 : edge->a,corner);
        const V axis(sin(a),0,-side*cos(a));
        const double angle=roll*mix(bankAngle,.53,corner);
        bank(out,mix(bearing->x,edge->x,corner),mix(bearing->z,edge->z,corner),roll,Q().setFromAxisAngle(axis,angle));
    }

    void contact(Sole& out,const Frame& f,double time) {
        const double snap=model.snap,strike=model.strike;
        const int end=model.end;
        auto& anchor=stages().anchor;
        double x=foot->x,z=foot->z,angle=initial,progress=0;
        // Roll the staggered setup onto the loaded toe before lifting
        // the heel. The scoop starts from the actual pressure point.
        const double pad=shove && foot->pop ? ease((time-snap+110)/80) : 0;
        if (pad) {
            const double u=pow(max(0,(time-strike)/rear->width),3);
            x+=rear->slide*u;
            z=mix(z,rear->point.z+rear->across*(u-.5),pad);
        }
        if (sliding) {
            const double u=(time-slideStart)/(engage-slideStart);
            progress=clamp((time-strike-guide->start+.25)/guide->width,0,1);
            x=mix(x,guide->point.x-guide->slide/2,ease(u))+progress*guide->slide;
            z=mix(z,guide->point.z,ease((u-.3)/.7));
            angle+=twist*ease((time-snap)/(off-snap));
        }
        const bool setup=!sliding || shove || time<=snap;
        planted(out,f,x,z,angle,setup);
        if (sliding && !shove && time>=engage) {
            // Use the same chord across the pocket as the force integrator.
            const double dy=guide->point.y-.024+guide->rise*(progress-.5)-profile(x,z);
            out.position.add(V(0,dy,0).applyQuaternion(board(f)));
        }
        if (foot->pop && model.settings.legPop) {
            const auto& frame=rear::trace.samples[round(2*clamp(time-snap,0,model.popWidth))];
            if (time>=snap) {
                out.position.set(f.riderX-f.x,f.riderY,f.riderZ-f.z).add(frame.ball);
                out.quaternion=frame.shoe;
                if (f.right) {
                    anchor.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ).sub(out.position)
                        .applyQuaternion(Q(frame.shoe).invert());
                    anchor.y=0;
                } else anchor=rear::trace.releasePad;
                return;
            }
            const double load=ease((time-snap+100)/100);
            out.quaternion.slerp(frame.shoe,load);
            V point=model.pulses[i].point;
            point.y-=.018;
            point.applyQuaternion(board(f));
            point.y+=f.y;
            anchor.copy(toePad).multiplyScalar(load);
            out.position.lerp(point,load).sub(V(anchor).applyQuaternion(out.quaternion));
        } else if (foot->pop) {
            // Plantarflex into the rebound. Do not drive the entire ankle
            // through the kick's pitch change when the wood hits the floor.
            const double rise=shove ? ease((time-snap+82)/95) : ease((time-snap+60)/102);
            // Bank toward the loaded toe and raise the heel over it. Shorten
            // the ankle's moment arm without moving the board pressure point.
            const double bankAngle=-f.pitch*(bone ? .32 : .55)-end*.09*rise;
            out.quaternion.premultiply(Q().setFromAxisAngle(Z,bankAngle));
            out.quaternion.multiply(Q().setFromAxisAngle(X,(shove ? .96 : .52)*rise));
            // Roll over the toe pad instead of driving it through the wood
            // as the heel rises. The scoop continues from that same pivot.
            anchor.set(0,0,shove ? shoe*.26*pad : shoe*popToeFraction*rise);
            out.position.sub(V(anchor).applyQuaternion(out.quaternion));
        } else if (shove && time>=strike) {
            // Press the rising pocket with the outside forefoot, not the
            // middle of a flat sole forced to follow the entire kick angle.
            out.quaternion.premultiply(Q().setFromAxisAngle(Z,end*.38));
            anchor.set(side*.17*shoe,0,0);
            out.position.sub(V(anchor).applyQuaternion(out.quaternion));
        }
        if (setup) clearRim(out,f,false);
        if (sliding && !shove) {
            const double u=(time-slideStart)/(engage-slideStart);
            const double corner=flick ? ease((u-.45)/.55)*min(1,abs(flick)) : 0;
            drag(out,ease((time-snap)/(engage-snap)),corner,bone ? 1.02 : .86);
            if (flick && time>=engage) {
                // Pitch about the outer toe rather than swinging it through
                // the kick. Keep that pivot as the grip starts to roll away.
                const V& pivot=stages().kick ? anchor : tip;
                out.position.add(V(pivot).applyQuaternion(out.quaternion));
                if (stages().kick) out.quaternion.multiply(Q().setFromAxisAngle(X,.46*corner));
                if (time>engage) out.quaternion.slerp(first.quaternion,.65*(time-engage)/guide->width);
                out.position.sub(V(pivot).applyQuaternion(out.quaternion));
            }
        }
    }

    void scoopThrough(Sole& out,const Frame& f,double time) {
        auto& g=stages();
        const double u=ease((time-off)/(g.free-off)),offset=pow((time-model.strike)/rear->width,3)-.5;
        const double x=rear->point.x+rear->slide*offset,z=rear->point.z+rear->across*offset;
        // Turn the tail under the ankle. The backside sweep rolls back
        // onto the forefoot; frontside comes off the tip of the toe.
        const bool backside=model.trick==5;
        planted(out,f,x,z,scoopHeading-f.yaw,true);
        out.quaternion.multiply(Q().setFromAxisAngle(X,backside ? .18 : .60));
        if (u<1) out.quaternion.slerp(board(f).multiply(first.quaternion),1-u);
        g.anchor.set(0,0,mix(startToe,(backside ? .08 : popToeFraction)*shoe,u));
        out.position.sub(V(g.anchor).applyQuaternion(out.quaternion));
        clearRim(out,f,false);
    }

    // Bank about the loaded shoe, then swing from the actual release
    // position to first contact. Interpolating in the rotating deck frame
    // instead would add the board's angular velocity to the ankle's.
    void pushOff(Sole& out,const Frame& f,double time) {
        const double snap=model.snap;
        if (scooping && time>off) return scoopThrough(out,f,time);
        if (!sliding || time<=snap || time>=engage) return contact(out,f,time);
        const double u=(time-snap)/(engage-snap);
        // Keep the guide flat until late in the handoff, then bank
        // steadily into the short shove stroke.
        const double a=shove ? max(0,(time-snap-14)/(engage-snap-14)) : ease(u);
        const double v=max(0,(time-leave)/(engage-leave));
        // Blend a constant-speed crossing with smoothstep to ease both
        // ends without stopping the foot at the rising pocket.
        const double travel=shove ? v+.24*v*(1-v)*(2*v-1) : v*mix(lead,1,v);
        if (time<=leave) planted(out,f,foot->x,foot->z,initial,true);
        else out.position.lerpVectors(take.position,first.position,travel);
        out.quaternion.slerpQuaternions(startRotation,first.quaternion,a);
        auto& anchor=stages().anchor;
        anchor.copy(firstAnchor).multiplyScalar(a);
        out.position.sub(V(anchor).applyQuaternion(out.quaternion).multiplyScalar(1-travel));
        // Match the incoming toe tangent to the moving pocket.
        if (stages().kick) out.position.addScaledVector(approach,v*v*(1-v));
        if (model.trick==3) out.position.x-=model.end*.010*sq(sin(pi*u));
        clearRim(out,f,false);
    }

    void launch(Sole& out,const Frame& f,double time) {
        if (sliding && model.settings.sliding && time>=leave)
            return slide::shoe(out,stages().anchor,f,time);
        pushOff(out,f,time);
        auto& g=stages();
        if (g.kick && time<engage) g.anchor.lerp(V(0,0,shoe*.265),1-ease((time-leave)/(engage-leave)));
    }

    // Meet the rising rail in a reachable world orientation. As the roll
    // slows, transfer from that orientation to the loaded deck tangent.
    void seat(Sole& out,const Frame& f,double time) {
        planted(out,f,target->x,target->z,finalHeading);
        if (!catchesFlip()) {
            clearRim(out,f,true);
            return;
        }
        const double angle=catchPose.angleTo(out.quaternion);
        const double reach=ankleRate*(time-stages().meet);
        // The coarse stroke estimate uses a constant angular speed. On
        // the millisecond mesh brake into the moving tangent instead of
        // stopping at full speed. Limit the blend to a quarter of the
        // available travel so a short intercept still respects the rate.
        const double brake=model.refine ? min(.25*reach,5*ankleRate) : 0;
        const double gap=angle-reach;
        if (gap> -brake) {
            const double remaining=gap>=brake ? 1-reach/angle : .25*sq(gap+brake)/(brake*angle);
            out.quaternion.slerp(catchPose,remaining);
        }
        clearRim(out,f,gap<=-brake);
    }

    // At interception an ankle stop can turn the opposite edge back
    // through the grip. Re-seat only during approach, never on the
    // inverted board or on a missed catch.
    bool support(Sole& out,const Frame& f,double time,const Q& requested,const V& origin) {
        const double meet=stages().meet;
        if (!catchesFlip() || time<meet-40 || time>meet+15) return false;
        const V previous=out.position;
        if (!clearRim(out,f,false)) return false;
        // Reapply the lift to the requested pose. Feeding the already
        // corrected bank back to the IK creates a jump at first contact.
        out.position.sub(previous).multiplyScalar(1.2).add(origin);
        out.quaternion.copy(requested);
        return true;
    }

    void init(int index,const Stroke* guideStroke,const Stroke* rearStroke) {
        i=index;
        auto& g=stages();
        const double strike=model.strike,snap=model.snap,spinScale=model.settings.spinScale;
        const int trick=model.trick,end=model.end;
        hand=model.settings.hand;
        shoe=model.settings.shoe;
        side=i==0 ? 1 : -1;
        foot=&model.feet[i];
        if (model.settings.legPop && foot->pop) {
            toePad=rear::trace.startPad;
        }
        guide=guideStroke;
        rear=rearStroke;
        flip=trick==2 || trick==3;
        bone=model.drag!=nullptr;
        plantedLift=-1;
        initial=heading(*foot,hand);
        // Begin rolling and sliding as the guide unloads, not in a rush
        // after its last newton of support. The hippie jump has no slide.
        slideStart=snap+model.overlap*(end ? .5 : 1);
        sliding=!foot->pop && guide && strike>slideStart;
        // The saved force for pose t comes from the t + .25 ms substep.
        engage=sliding && trick==2 ? strike+guide->start-.25 : strike;
        // Keep the transfer bank on the original motor clock. The first
        // touch can move all the way back to the end of transfer.
        if (sliding && model.settings.sliding) engage=guide->rollIn;
        shove=rear && strike>slideStart;
        off=shove || sliding ? strike+guide->start+guide->width : foot->pop ? snap+model.popWidth : slideStart;
        flick=sliding && flip ? (trick==2 ? -1 : 1)*hand*spinScale : 0;
        g.kick=trick==2 && flick!=0;
        twist=end*flick*(g.kick ? .15 : .30);
        bearing=bone ? &forefoot : &outside;
        edge=trick==2 ? &toe : trick==3 ? &heel : bearing;
        tip.set(side*edge->x*shoe,0,edge->z*shoe);
        if (model.catchTime>=0) for (const auto& p:model.returns) {
            if (p.foot==i) { intercept=&p; break; }
        }
        target=model.landing ? &model.landing->feet[i] : bone ? &model.drag->feet[i] : intercept ? intercept->grip : nullptr;
        g.seat=target!=nullptr;
        finalHeading=target ? heading(*target,model.landing ? model.landing->hand : shove ? -hand : hand) : initial;
        g.meet=intercept ? strike+intercept->start : target && target->plant>=0 ? target->plant : model.land;
        const auto& release=model.at(off);
        releaseY=release.riderY;
        // During the approach the far rail can still be higher than the catch
        // point. Bound the grip under this shoe by its four outer corners.
        if (catchesFlip()) for (int j=0;j<4;++j) {
            const double x=intercept->point.x+(j<2 ? -.05 : .05),z=(j&1) ? railWidth : -railWidth;
            rails[j].set(x,.006+profile(x,z),z);
        }
        // The farther-back shove guide starts rolling toward the nose
        // during the last part of unloading, not after pressure has vanished.
        leave=snap+model.overlap-(shove ? 4 : 0);
        lead=bone || trick==3 ? .88 : g.kick ? .77 : .79;
        if (sliding) {
            contact(first,model.at(engage),engage);
            firstAnchor=g.anchor;
            const auto& departure=model.at(leave);
            planted(take,departure,foot->x,foot->z,initial,true);
            clearRim(take,departure,false);
            if (g.kick) {
                // The bank has zero angular rate at engagement. The
                // remaining derivative is travel times the pivot span.
                V pivot=V(firstAnchor).applyQuaternion(first.quaternion).add(first.position);
                Sole next;
                contact(next,model.at(engage+1),engage+1);
                V step=V(firstAnchor).applyQuaternion(next.quaternion).add(next.position).sub(pivot);
                approach.subVectors(pivot,take.position).multiplyScalar(2-lead).addScaledVector(step,leave-engage);
            }
        }
        if (sliding && model.settings.sliding) slide::shoe(from,g.anchor,release,off);
        else contact(from,release,off);
        // Once the guide lifts, the same toe contact rolls toward the bolts.
        scooping=shove && foot->pop;
        // Seed the foot along the shove, not the turning deck. A heel-side
        // drag reverses the force, not the shoe. Preserve setup at zero spin.
        g.free=scooping ? strike+rear->width : off;
        scoopHeading=initial;
        if (scooping) {
            double x=0,z=0;
            for (int t=round(off);t<g.free && t<=model.finish;t++) {
                const Frame& f=model.at(t);
                x+=f.rightForceX;
                z+=f.rightForceZ;
            }
            if (z) scoopHeading=atan(x/z);
        }
        const auto& unload=scooping ? model.at(g.free) : release;
        startToe=g.anchor.z;
        double vx=0,vz=0;
        if (scooping) {
            first.quaternion=board(release).invert().multiply(from.quaternion);
            if (intercept) {
                const auto& before=model.at(g.free-1);
                scoopThrough(from,before,g.free-1);
                vx=from.position.x+before.x-before.riderX;
                vy=from.position.y;
                vz=from.position.z+before.z-before.riderZ;
            }
            scoopThrough(from,unload,g.free);
            if (intercept) {
                vx=from.position.x+unload.x-unload.riderX-vx;
                vy=from.position.y-vy;
                vz=from.position.z+unload.z-unload.riderZ-vz;
            }
        }
        tipHeight=from.position.y+V(tip).applyQuaternion(from.quaternion).y;
        g.releaseAnchor=g.anchor;
        if (sliding) {
            Sole start{};
            planted(start,model.at(snap),foot->x,foot->z,initial,true);
            startRotation=start.quaternion;
        }
        if (bone) {
            g.meet=model.drag->plant;
            const auto& pull=model.returns[0];
            pullStart=strike+pull.start;
            duration=pullStart-off;
            flatten=min(120,g.meet-pullStart-pull.width);
            lean=.5*atan2(end*pull.force.x,-pull.force.y);
            outward=side*cos(bearing->a);
            towardToe=sin(bearing->a);
            V shift=from.position;
            shift.y-=release.y;
            shift.applyQuaternion(board(release).invert());
            startX=shift.x;
            startZ=shift.z;
            // Warm start the joint search from contact geometry. No free
            // sample of this estimate is a position constraint on the fit.
            stroke=foot->pop ? &pull : guide;
            pocket=stroke->point.x+stroke->slide*(foot->pop ? -.5 : .5);
            return;
        }
        const auto& touchdown=model.at(g.meet);
        if (catchesFlip()) {
            catchPose=board(touchdown);
            catchPose.multiply(Q().setFromAxisAngle(X,target->bank));
            catchPose.multiply(Q().setFromAxisAngle(Y,finalHeading));
        }
        if (target) seat(to,touchdown,g.meet);
        else {
            // A missed board doesn't carry the feet with it. Bring the unplanted
            // shoes back under the departing rider, with clearance over the rails.
            to.position.set(touchdown.riderX-touchdown.x+side*hand*.18,touchdown.y+.08,
                touchdown.riderZ-touchdown.z+hand*.025);
            to.quaternion.setFromAxisAngle(Y,initial);
        }
        // Track the hips in free flight, then match the moving grip before
        // contact. Keep the sole clear until the deck has finished flipping.
        descending=target && !intercept && g.meet==model.land;
        duration=g.meet-g.free;
        if (target) {
            const Q inverse=board(touchdown).invert();
            grip.position=to.position;
            grip.position.y-=touchdown.y;
            grip.position.applyQuaternion(inverse);
            grip.quaternion.multiplyQuaternions(inverse,to.quaternion);
        }
        airborne.setFromAxisAngle(Y,initial+twist);
        startX=unload.x-unload.riderX;
        startZ=unload.z-unload.riderZ;
        endX=touchdown.x-touchdown.riderX;
        endZ=touchdown.z-touchdown.riderZ;
        anklePivot.set(0,.075,-.35*shoe);
        const double sweep=scooping ? (trick==5 ? hand : -hand)*.115*spinScale : 0;
        if (shove && intercept) {
            // The guide clears the pocket first. The rear toe leaves the rising
            // tail later, sometimes already on the side it needs to clear.
            const double x0=from.position.x+startX,z0=from.position.z+startZ;
            const bool sweptOutside=scooping && sweep*z0>0;
            crest=scooping ? (sweptOutside ? .31 : .46) : .53;
            peak=to.position.y+(scooping ? .32 : .38)*shoe;
            // Aim at the incoming grip in the rider frame. The rotating truck
            // is not a support before interception, even directly below the shoe.
            reachZ=glide(duration,.22*duration,z0,to.position.z+endZ,vz,0,.35);
            reachX=glide(duration,duration*(sweptOutside ? .375 : .10),x0,to.position.x+endX,vx,0);
            return;
        }
        alignFrom=descending ? .5 : flip ? 1-48/duration : .60;
        alignUntil=descending ? .82 : 1;
        const double apex=end ? model.height+(flip ? .15 : .18) : from.position.y+9.81*sq((model.land-off)/1000)/8;
        lift=apex-(from.position.y+to.position.y)/2;
        // Follow the outside toe past the heel-side corner before drawing
        // it back over the rising rail. Reach is relative to the rider.
        if (!g.kick || model.settings.reach) {
            sideReach=(g.kick ? .175 : .12)*flick+sweep;
            alongReach=(g.kick ? -.22 : -.275)*end*abs(flick);
        }
        ankleFlick=trick==3 ? -.24*hand*flick : 0;
        bankFlick=trick==3 ? -.45*end*flick : 0;
    }

    void pullPrior(Sole& out,const Frame& f,double time) {
        const auto& pull=model.returns[0];
        auto& g=stages();
        const double reach=ease((time-off)/duration),recover=ease((time-pullStart)/(g.meet-pullStart));
        const double x=mix(mix(startX,pocket,reach),target->x,recover);
        const double z=mix(mix(startZ,stroke->point.z,reach),target->z,recover);
        planted(out,f,x,z,mix(initial,finalHeading,reach));
        if (foot->pop) {
            const double dt=time-pullStart;
            const double bankIn=dt<=pull.width ? ease((dt+132)/132) : 1-ease((dt-pull.width)/flatten);
            if (bankIn) {
                const double shiftY=V(outward,0,towardToe).applyQuaternion(out.quaternion).y;
                const double normalY=V(Y).applyQuaternion(out.quaternion).y;
                drag(out,bankIn,0,atan2(shiftY,normalY)+lean);
            }
        } else {
            const double level=model.level>=0 ? model.level : pullStart;
            const double extend=ease((time-level+45)/(pullStart-level+65))*(1-ease((time-pullStart-20)/(g.meet-pullStart-20)));
            const double roll=side*(.45*extend-1.02*(1-ease((time-off)/(.57*duration))));
            out.quaternion.multiply(Q().setFromAxisAngle(X,-.62*extend));
            out.quaternion.multiply(Q().setFromAxisAngle(Z,roll));
        }
        const double leaving=1-ease((time-off)/(foot->pop ? 85 : 25));
        out.quaternion.slerp(from.quaternion,leaving);
        g.anchor.copy(g.releaseAnchor).multiplyScalar(leaving);
        clearRim(out,f,false);
    }

    void freeAnkle(double u) const {
        auto& g=stages();
        g.anchor.copy(g.releaseAnchor).lerp(anklePivot,ease(u/.2)).multiplyScalar(1-ease((u-.5)/.35));
    }

    void shovePrior(Sole& out,const Frame& f,double time) const {
        const auto& g=stages();
        const double dt=time-g.free,u=dt/duration,drift=ease(u);
        const double rise=u/crest,fall=(u-crest)/(1-crest);
        freeAnkle(u);
        const Q q=board(f);
        const double z=V(grip.position).applyQuaternion(q).z;
        out.position.x=f.riderX-f.x+reachX(dt);
        // Pick up the grip's lateral velocity only as the pad engages.
        const double engage=ease(1-(g.meet-time)/25);
        out.position.z=mix(f.riderZ-f.z+reachZ(dt),z,engage);
        // Carry the loaded toe's vertical speed into a single lift, with
        // zero vertical speed at the crest and no pause on the way down.
        if (fall>=0) out.position.y=mix(peak,to.position.y,fall*fall);
        else if (scooping) out.position.y=mix(from.position.y,peak,ease(rise))+vy*dt*sq(1-rise);
        else out.position.y=mix(peak,from.position.y,sq(1-rise));
        out.quaternion.slerpQuaternions(from.quaternion,airborne,ease(u/(scooping ? .5 : .45))).slerp(to.quaternion,drift);
        if (engage) out.quaternion.slerp(Q().multiplyQuaternions(q,grip.quaternion),engage);
    }

    void prior(Sole& out,const Frame& f,double time) {
        if (bone) return pullPrior(out,f,time);
        if (shove && intercept) return shovePrior(out,f,time);
        const auto& g=stages();
        const int trick=model.trick,end=model.end;
        const double u=min(1,(time-g.free)/duration);
        freeAnkle(u);
        const double reach=ease(u/.24)*(1-ease((u-.24)/.56));
        // The heel follows through past the nose after the side stroke
        // has peaked. Keep the shin extending forward as the board rolls.
        const double forward=trick==3 ? ease(u/.39)*(1-ease((u-.39)/.45)) : reach;
        const double drift=ease(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(startX,endX,drift)+f.riderX-f.x+alongReach*forward;
        out.position.z+=mix(startZ,endZ,drift)+f.riderZ-f.z+sideReach*reach;
        const double tuck=foot->pop && flip ? 1-.87*pow(1-u,4) : 1;
        const double arc=4*u*(1-u)*tuck;
        // Lead knee folds first. The trailing leg stays tucked a little
        // longer; both straighten again before taking the rider's weight.
        double gap=arc*lift;
        if (foot->pop && trick==3) {
            // Delay the rear tuck until the kicking hip has opened.
            gap*=1-.40*ease(u/.26)*(1-ease((u-.26)/.46));
        }
        if (!end) {
            const double phase=u+.022*side*hand*model.direction*arc;
            gap+=.48*sq(4*phase*(1-phase));
        }
        out.position.y=mix(from.position.y,to.position.y,u)+gap;
        // The turned-out toe needs the whole interval after unbanking to
        // return to its catch heading on a short flight.
        const double unbank=.41,recover=g.kick ? unbank : .48;
        out.quaternion.copy(from.quaternion).slerp(airborne,ease(u/unbank));
        if (ankleFlick) {
            out.quaternion.multiply(Q().setFromAxisAngle(X,reach*ankleFlick));
            out.quaternion.multiply(Q().setFromAxisAngle(Z,reach*bankFlick));
        }
        out.quaternion.slerp(to.quaternion,ease((u-recover)/(1-recover)));
        if (target && u>alignFrom) {
            const double align=ease((u-alignFrom)/(alignUntil-alignFrom));
            const Q q=board(f);
            V shift=grip.position;
            shift.applyQuaternion(q);
            shift.y+=f.y;
            if (descending) {
                // Horizontal placement finishes before the vertical descent.
                // A hippie jump retains its ballistic fall to the rolling deck.
                const double rise=end ? gap*(1-ease((u-.5)/.5)) : gap;
                shift.addScaledVector(V(Y).applyQuaternion(q),rise);
            } else shift.y+=gap*(1-align);
            out.position.lerp(shift,align);
            // A free foot aims at the interception pose, not the current
            // roll angle of the still-flipping deck underneath it.
            if (!flip) out.quaternion.slerp(Q().multiplyQuaternions(q,grip.quaternion),align);
        }
        if (flick && !g.kick) {
            // On a high jump the heel drives down relative to the
            // rising skater. Holding it near the floor locks the knee.
            const double progress=ease(u/.24)*(1-ease((u-.24)/.33));
            const double offset=V(tip).applyQuaternion(out.quaternion).y;
            const double rise=f.riderY-releaseY;
            const double strength=min(1,abs(flick));
            out.position.y=mix(out.position.y,tipHeight-.05-offset+rise,progress*strength);
            out.position.y+=.145*strength*ease((u-.18)/.19)*(1-ease((u-.37)/.31));
        }
        // Keep the other shoe clear while the first one arrests the
        // rotation. Both ends of this tuck follow solved contact times.
        if (flip && model.catchTime>=0 && g.meet>model.catchTime && time>model.catchTime-80) {
            out.position.y+=.044*ease((time-model.catchTime+80)/56)*ease((g.meet-time)/40);
        }
        if (catchesFlip() && u>.50) {
            const Q q=board(f);
            const V normal=V(Y).applyQuaternion(out.quaternion);
            double rise=0;
            for (const auto& rail:rails) {
                V shift=rail;
                shift.applyQuaternion(q).sub(out.position);
                shift.y+=f.y;
                rise=max(rise,shift.dot(normal)/normal.y);
            }
            out.position.y+=ease((u-.50)/.12)*(rise+.018*ease((g.meet-time)/24));
        }
    }
};

static Plan plans[2];
} // namespace gripPlan

void initGrips() {
    const Stroke *guide=nullptr,*rear=nullptr;
    for (const auto& p:model.pulses) if (p.strike) {
        if (!model.feet[p.foot].pop) {
            if (!guide) guide=&p;
        } else if (model.trick>=4 && !rear) rear=&p;
    }
    for (int i=0;i<2;++i) {
        model.grips[i]={};
        auto& plan=gripPlan::plans[i];
        plan={};
        plan.init(i,guide,rear);
    }
}

void launch(int i,Sole& out,const Frame& f,double t) { gripPlan::plans[i].launch(out,f,t); }
void seat(int i,Sole& out,const Frame& f,double t) { gripPlan::plans[i].seat(out,f,t); }
void prior(int i,Sole& out,const Frame& f,double t) { gripPlan::plans[i].prior(out,f,t); }
bool support(int i,Sole& out,const Frame& f,double t,const Q& heading,const V& origin) {
    return gripPlan::plans[i].support(out,f,t,heading,origin);
}
} // namespace rider
