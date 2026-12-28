#pragma once
#include "core.h"

namespace rider {
namespace gripPlan {
// Assumed active ankle recovery speed, radians per millisecond.
constexpr double ankleRate=.010;

Q board(const Frame& f) { return Q(f.qx,f.qy,f.qz,f.qw); }

// Cast upwards through the moving laminate in board coordinates. Bound
// each remaining part of the ray by the highest kick, lowest concave and
// widest section it spans. Both faces and the rounded ends participate,
// even when the grip is vertical or underneath the graphic.
struct Sweep {
    V point,up;
    double low=-inf,high=inf;
    void clip(double p,double v,double a,double b) {
        if (!v) {
            if (p<a || p>b) high=-inf;
            return;
        }
        const double u=(a-p)/v,w=(b-p)/v;
        low=max(low,min(u,w));
        high=min(high,max(u,w));
    }
    double rise(double margin,double best) {
        const double skin=.006+margin;
        clip(point.y,up.y,-skin,.052+skin);
        clip(point.z,up.z,-railWidth-margin,railWidth+margin);
        clip(point.x,up.x,-.390-margin,.415+margin);
        for (int j=0;j<3 && high>best && low<=high;j++) {
            const double a=point.x+low*up.x,b=point.x+high*up.x;
            const double c=point.z+low*up.z,d=point.z+high*up.z;
            const double x=clamp(0,min(a,b),max(a,b)),z=clamp(0,min(c,d),max(c,d));
            const double width=halfWidth(x)+margin;
            clip(point.z,up.z,-width,width);
            const double far=min(railWidth,max(abs(c),abs(d)));
            clip(point.y,up.y,profile(x,z)-skin,max(profile(a,far),profile(b,far))+skin);
        }
        return low<=high ? max(high,best) : best;
    }
};
constexpr int step=5;
struct Lift { double time,height; };

// A grip describes release, task-space planning cues and reattachment.
// Only the contact phases run at playback. Flight is solved in joint space.
struct Plan {
    int i;
    double side,shoe,hand;
    const Foot *foot,*target;
    const Stroke *guide,*rear,*intercept;
    const RimPoint *bearing,*edge;
    bool flip,bone,sliding,shove,scooping;
    double initial,finalHeading,slideStart,engage,off,flick,twist,leave,lead,scoopHeading,startToe;
    V tip,firstAnchor,anklePivot,approach,toePad;
    Sole first,take,from,to,grip;
    Q startRotation,catchPose,airborne;
    Q tangent,braking;
    double settle;
    double plantedLift,startX,startZ,endX,endZ,duration;
    // Continuous drag and pull.
    const Stroke* stroke;
    double pullStart,flatten,lean,outward,towardToe,pocket;
    // Free swing and interception.
    double lift;
    V departure,arrival,velocity;
    List<Lift,maxTime/step+2> envelope;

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
        // Keep the pad on the same travelling chord as the pressure.
        // Project rim support with the leg so the leverage cost sees
        // any separation, rather than hiding it in a pre-lifted shoe.
        out.position.set(x,rear->point.y-.018+rear->rise*offset,z).applyQuaternion(board(f));
        out.position.y+=f.y;
        out.quaternion.multiply(Q().setFromAxisAngle(X,backside ? .18 : .60));
        if (u<1) out.quaternion.slerp(board(f).multiply(first.quaternion),1-u);
        g.anchor.set(0,0,mix(startToe,(backside ? .08 : popToeFraction)*shoe,u));
        out.position.sub(V(g.anchor).applyQuaternion(out.quaternion));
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
        clearRim(out,f,false);
    }

    void launch(Sole& out,const Frame& f,double time) {
        if (sliding && model.settings.sliding && time>=leave)
            return slide::shoe(out,stages().anchor,f,time);
        pushOff(out,f,time);
        auto& g=stages();
        if (g.kick && time<engage) g.anchor.lerp(V(0,0,shoe*.265),1-ease((time-leave)/(engage-leave)));
    }

    // Find the first moving tangent the ankle can reach and match in
    // velocity. A straight turn followed by a quadratic blend spends
    // the last few milliseconds braking into that tangent, not chasing
    // the instantaneous slope as it passes under the pad.
    static constexpr double brake=8;
    void interceptRail() {
        const double meet=stages().meet;
        for (settle=brake;meet+settle<model.finish;settle++) {
            Sole at{},next{};
            planted(at,model.at(meet+settle),target->x,target->z,finalHeading);
            planted(next,model.at(meet+settle+1),target->x,target->z,finalHeading);
            tangent=at.quaternion;
            if (tangent.angleTo(next.quaternion)>ankleRate) continue;
            braking.copy(tangent).slerp(next.quaternion,-brake/2);
            if (catchPose.angleTo(braking)<=ankleRate*(settle-brake/2)) return;
        }
        // A truncated attempt can end before the shoe has flattened.
        settle=inf;
    }

    void seat(Sole& out,const Frame& f,double time) {
        planted(out,f,target->x,target->z,finalHeading);
        const double dt=time-stages().meet;
        const bool locked=!catchesFlip() || dt>=settle;
        if (!locked) {
            if (settle==inf) {
                const double angle=catchPose.angleTo(out.quaternion);
                if (angle>ankleRate*dt) out.quaternion.slerp(catchPose,1-ankleRate*dt/angle);
            } else {
                const double turn=settle-brake;
                out.quaternion.slerpQuaternions(catchPose,braking,min(turn,dt)/(turn+brake/2));
                if (dt>turn) {
                    const double u=(dt-turn)/brake;
                    out.quaternion.slerp(braking,u).slerp(Q(braking).slerp(tangent,u),u);
                }
            }
        }
        clearRim(out,f,locked);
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
        twist=g.kick ? end*flick*.15 : 0;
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
        // The farther-back shove guide starts rolling toward the nose
        // during the last part of unloading, not after pressure has vanished.
        leave=snap+model.overlap-(shove ? 4 : 0);
        lead=bone ? .88 : .79;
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
        if (scooping) {
            first.quaternion=board(release).invert().multiply(from.quaternion);
            scoopThrough(from,unload,g.free);
        }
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
            interceptRail();
        }
        if (target) seat(to,touchdown,g.meet);
        else {
            // A missed board doesn't carry the feet with it. Bring the unplanted
            // shoes back under the departing rider, with clearance over the rails.
            to.position.set(touchdown.riderX-touchdown.x+side*hand*.18,touchdown.y+.08,
                touchdown.riderZ-touchdown.z+hand*.025);
            to.quaternion.setFromAxisAngle(Y,initial);
        }
        duration=g.meet-g.free;
        if (target) {
            const Q inverse=board(touchdown).invert();
            grip.position=to.position;
            grip.position.y-=touchdown.y;
            grip.position.applyQuaternion(inverse);
            grip.quaternion.multiplyQuaternions(inverse,to.quaternion);
        }
        anklePivot.set(0,.075,-.35*shoe);
        if (flip || shove) {
            if (duration<=0) return;
            // Measure release in the rider's translating frame. A scoop
            // carries its own exit velocity; the deck cannot keep driving
            // the free foot through the rest of the turn.
            departure=relative(from,unload);
            arrival=relative(to,touchdown);
            Sole previous{};
            const Frame& before=model.at(g.free-1);
            launch(previous,before,g.free-1);
            velocity.subVectors(departure,relative(previous,before));
            g.anchor=g.releaseAnchor;
            sweep();
            return;
        }
        airborne.setFromAxisAngle(Y,initial);
        startX=unload.x-unload.riderX;
        startZ=unload.z-unload.riderZ;
        endX=touchdown.x-touchdown.riderX;
        endZ=touchdown.z-touchdown.riderZ;
        const double apex=end ? model.height+.18 : from.position.y+9.81*sq((model.land-off)/1000)/8;
        lift=apex-(from.position.y+to.position.y)/2;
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

    static V relative(const Sole& sole,const Frame& f) {
        return V(sole.position).add(V(f.x-f.riderX,-f.riderY,f.z-f.riderZ));
    }

    void crossing(Sole& out,const Frame& f,double time) const {
        const double dt=time-stages().free,left=duration-dt,u=dt/duration;
        const double blend=min(95,duration/2);
        // Ease from the outgoing tangent to the chord, then towards
        // the actual incoming grip. Do not chase it through the spin.
        out.position.lerpVectors(departure,arrival,ease(u));
        out.position.addScaledVector(velocity,dt*sq(max(0,1-dt/blend)));
        out.position.add(V(f.riderX-f.x,f.riderY,f.riderZ-f.z));
        out.quaternion.slerpQuaternions(from.quaternion,to.quaternion,ease(u));
        if (target && left<blend) {
            V meeting=V(grip.position).applyQuaternion(board(f));
            meeting.y+=f.y;
            out.position.lerp(meeting,ease(1-left/blend));
        }
    }

    // The least concave majorant of the swept gaps anticipates the
    // rising rail and carries the motion across changes of closest point.
    // It seeds the joint spline only; it never offsets a rendered shoe.
    void sweep() {
        const Grip& g=stages();
        envelope.push({g.free,0});
        for (double t=g.free+step;t<g.meet+step;t+=step) {
            const double time=min(t,g.meet);
            double rise=0;
            if (time<g.meet) {
                const Frame& f=model.at(time);
                Sole sole;
                crossing(sole,f,time);
                const Q inverse=board(f).invert();
                const Q rotation=Q().multiplyQuaternions(inverse,sole.quaternion);
                const V up=V(Y).applyQuaternion(inverse);
                V origin=sole.position;
                origin.y-=f.y;
                origin.applyQuaternion(inverse);
                const double margin=.010*ease(min(time-g.free,g.meet-time)/40);
                rise=Sweep{origin,up}.rise(margin,0);
                for (const RimPoint& p:rim) {
                    V point(side*p.x*shoe,0,p.z*shoe);
                    point.applyQuaternion(rotation).add(origin);
                    rise=Sweep{point,up}.rise(margin,rise);
                }
            }
            while (envelope.length>1) {
                const Lift &a=envelope[envelope.length-2], &b=envelope[envelope.length-1];
                if ((b.height-a.height)*(time-b.time)>(rise-b.height)*(b.time-a.time)) break;
                --envelope.length;
            }
            envelope.push({time,rise});
        }
    }

    void prior(Sole& out,const Frame& f,double time) {
        if (bone) return pullPrior(out,f,time);
        const auto& g=stages();
        const double u=min(1,(time-g.free)/duration);
        freeAnkle(u);
        if (flip || shove) {
            crossing(out,f,min(time,g.meet));
            for (int j=1;j<envelope.length;j++) {
                const Lift &a=envelope[j-1], &b=envelope[j];
                if (time>b.time) continue;
                out.position.y+=mix(a.height,b.height,(time-a.time)/(b.time-a.time));
                break;
            }
            return;
        }
        const int end=model.end;
        const double drift=ease(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(startX,endX,drift)+f.riderX-f.x;
        out.position.z+=mix(startZ,endZ,drift)+f.riderZ-f.z;
        const double arc=4*u*(1-u);
        double gap=arc*lift;
        if (!end) {
            const double phase=u+.022*side*hand*model.direction*arc;
            gap+=.48*sq(4*phase*(1-phase));
        }
        out.position.y=mix(from.position.y,to.position.y,u)+gap;
        out.quaternion.copy(from.quaternion).slerp(airborne,ease(u/.41));
        out.quaternion.slerp(to.quaternion,ease((u-.48)/.52));
        if (target) {
            const bool descending=!intercept && g.meet==model.land;
            const double align=descending ? ease((u-.5)/.32) : ease((u-.60)/.40);
            if (!align) return;
            const Q q=board(f);
            V shift=V(grip.position).applyQuaternion(q);
            shift.y+=f.y;
            if (descending) {
                // A hippie jump retains its ballistic fall to the rolling deck.
                const double rise=end ? gap*(1-ease((u-.5)/.5)) : gap;
                shift.addScaledVector(V(Y).applyQuaternion(q),rise);
            } else shift.y+=gap*(1-align);
            out.position.lerp(shift,align);
            out.quaternion.slerp(Q().multiplyQuaternions(q,grip.quaternion),align);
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
