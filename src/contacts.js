import { Quaternion, Vector3 } from 'three/webgpu';
import { forefoot, rimClearance } from './sole.js';
import { railWidth } from './geometry.js';

const clamp=(x,l,h)=>Math.max(l,Math.min(x,h));
const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
const axes=[new Vector3(1,0,0),new Vector3(0,0,1),new Vector3(0,1,0)];

// A contact belongs to one shoe. Wheels leaving the ground do not free
// the scooping foot, and intercepting a rail doesn't lock its partner.
export function contactPaths(model,links,variable,dt,feet,frame) {
  const {drag,grips,strike,settings:{shoe},trick}=model;
  const heel=trick===3, flip=heel || trick===2, shove=trick>=4;
  const deck=new Quaternion(), inverse=new Quaternion(), normal=new Vector3();
  const local=new Vector3(), lever=new Vector3();
  const strokes=drag && [...model.pulses,...model.returns].filter(p=>p.strike).sort((a,b)=>a.start-b.start);
  for (const l of links) {
    const g=grips[l.i];
    l.swings=[];
    if (drag) {
      const side=model.feet[l.i].side;
      let off=model.snap;
      while (off<strike && model.at(off+1,frame)[side]>0) off++;
      l.off=off;
      for (const p of strokes) if (p.foot===l.i) {
        // The pressure sampler evaluates a quarter ms into the step.
        const start=strike+p.start-.25;
        if (start>=drag.plant) break;
        if (start>off) l.swings.push({off,on:start,rollIn:p.rollIn});
        off=Math.max(off,start+p.width);
      }
      if (drag.plant>off) l.swings.push({off,on:drag.plant});
    } else if (trick!==1 && g.meet>g.free && (!model.end || strike>0)) {
      l.swings.push({off:g.free,on:g.meet});
    } else continue;
    l.station=axes.map((axis,j)=>{
      const p=variable(0,0,j===2 ? .012 : .008);
      p.spatial=true;
      p.axis.copy(axis);
      return p;
    });
    l.pad=new Vector3();
    l.pivot=new Vector3();
  }
  function limits(t,body,soles,deckY,seed,planning) {
    if (drag || flip || shove) {
      deck.set(frame.qx,frame.qy,frame.qz,frame.qw);
      inverse.copy(deck).invert();
      normal.copy(axes[2]).applyQuaternion(deck);
    }
    for (const l of links) {
      if (!l.station) continue;
      const {position,quaternion}=soles[l.i], g=grips[l.i];
      const [x,z,h]=l.station;
      let slack=0;
      for (const {off,on,rollIn=95} of l.swings)
        slack=Math.max(slack,Math.min(t-off,(on-t)*(95/rollIn)));
      l.freedom=ease(slack/95);
      if (drag) {
        // A planted rear toe is a pivot, not a welded shoe. Transfer
        // to the free station after the loaded ankle reaches extension.
        if (l.i) {
          const unload=ease((l.off-t)/30);
          l.rollRoom=.32*ease((t-model.snap+60)/62)*unload;
          if (l.rollRoom) {
            l.pad.copy(g.anchor).multiplyScalar(unload);
            l.pivot.copy(l.pad).applyQuaternion(quaternion);
          }
        }
        const active=t>=l.off-2*dt && t<=drag.plant+2*dt;
        local.copy(position); local.y-=deckY; local.applyQuaternion(inverse);
        local.y=active && (!seed || !l.freedom) ? rimClearance(position,quaternion,inverse,deckY,l.i?-1:1,shoe) : 0;
      } else {
        local.subVectors(position,body.center);
        // Roll the ankle about the pressure point, not the origin of
        // the shoe. Unwind that pivot as the shoe leaves the grip.
        const recover=heel ? 145 : 80;
        const lead=l.i ? 100 : 50;
        const load=heel ? ease((t-model.snap)/model.popWidth) : ease((t-model.snap+lead)/(lead+35));
        // Frontside swivels on the toe tip. Backside braces the
        // forefoot until the tail rebounds, then rolls onto the ball.
        let pivot=0;
        if (flip) pivot=heel && !l.i ? .25 : 1;
        if (shove) pivot=!l.i ? .25 : trick===4 ? .4 : .3*ease((t-strike+10)/55);
        l.rollRoom=pivot*load*ease(1+(g.free-t)/recover);
        if (l.rollRoom) {
          l.pad.copy(t>g.free ? g.releaseAnchor : g.anchor).multiplyScalar(ease(1+(g.free-t)/(recover-15)));
          l.pivot.copy(l.pad).applyQuaternion(quaternion);
        }
      }
      if (!l.freedom) {
        x.low=x.high=local.x; z.low=z.high=local.z; h.low=h.high=local.y;
      } else if (drag) {
        const radius=forefoot.x*shoe;
        x.low=l.i ? -.390+radius : 0; x.high=l.i ? 0 : .415-radius;
        z.low=-railWidth+radius/2; z.high=-z.low;
        h.low=.0004; h.high=.034;
        x.axis.copy(axes[0]).applyQuaternion(deck);
        z.axis.copy(axes[1]).applyQuaternion(deck);
        h.axis.copy(normal);
      } else {
        // Free stations use the translating COM, never the spinning deck.
        // On a shove, settle onto the lateral line of travel first.
        // Keep longitudinal reach free until the incoming grip arrives.
        const align=shove ? 30 : trick ? 0 : 40;
        // Trust region around the joint-space seed. The heel has a
        // longer lever than the toe, and less room beside the rising rail.
        const reach=heel ? (l.i ? .115 : .030) : trick ? .065 : .015;
        const width=reach*ease(Math.min(t-g.free,g.meet-t-align)/55);
        const lift=(heel ? (l.i ? .105 : .025) : .075)*ease(slack/55);
        // Keep some lift in reserve for the turning rail so the rear
        // shoe can descend into the catch without a second pickup.
        const down=flip ? ease((g.meet-t-90)/85) : trick>=4 ? .84 : trick ? 1 :
          1-ease((t-g.free)/120)*ease((g.meet-t)/120);
        const along=shove ? reach*ease(slack/55) : width;
        x.low=local.x-along; x.high=local.x+along;
        z.low=local.z-width; z.high=local.z+width;
        h.low=local.y-lift*down; h.high=local.y+lift;
        // During replay retain the solved departure tangent, rather than
        // clipping it back into the seed envelope between planning knots.
        if (trick && !planning && t<g.free+5*dt) {
          x.low=z.low=h.low=-Infinity;
          x.high=z.high=h.high=Infinity;
        }
      }
      x.value=clamp(local.x,x.low,x.high);
      z.value=clamp(local.z,z.low,z.high);
      h.value=clamp(local.y,h.low,h.high);
    }
  }
  function project(l,body,deckY,sole) {
    if (l.freedom) {
      const [x,z,h]=l.station;
      if (drag) {
        local.set(x.value,0,z.value).applyQuaternion(deck);
        local.y+=deckY;
        const gap=rimClearance(local,l.foot,inverse,deckY,l.i?-1:1,shoe,l.lever,false,.0006);
        l.lever.applyQuaternion(deck);
        l.ball.copy(local).addScaledVector(normal,h.value-gap);
      } else l.ball.set(x.value,h.value,z.value).add(body.center);
    } else l.ball.copy(sole.position);
    if (l.rollRoom) l.ball.add(l.pivot).sub(lever.copy(l.pad).applyQuaternion(l.foot));
    // A rolling contact can seat the rim before the pressure pad.
    // Close the unilateral gap and differentiate about the loaded pad.
    l.support=0;
    if (l.rollRoom && (shove || (trick===2 && l.i && !l.freedom))) {
      // The turning rail can still touch the shoe just after toe-off.
      const gap=rimClearance(l.ball,l.foot,inverse,deckY,l.i ? -1 : 1,shoe,lever,!!l.freedom);
      l.support=clamp((.0015-gap)/.002,0,1);
      if (l.support) {
        l.lever.copy(lever).applyQuaternion(deck).sub(local.copy(l.pad).applyQuaternion(l.foot));
        l.ball.addScaledVector(normal,l.support===1 ? .0005-gap : .001*l.support**2);
      }
    }
  }
  function derivative(l,axis,out) {
    lever.copy(l.rig.offset);
    if (l.rollRoom) lever.sub(l.pad);
    out.crossVectors(axis,lever.applyQuaternion(l.foot));
    if (l.support) out.addScaledVector(normal,-l.support*lever.crossVectors(axis,l.lever).dot(normal));
    if (drag && l.freedom) out.addScaledVector(normal,-lever.crossVectors(axis,l.lever).dot(normal));
  }

  // During the first quarter turn the rising rail can reach either
  // free shoe, even when its ball has already cleared the deck. Linearize
  // clearance at the nearest rim point about the current shoe pivot.
  function clearRail(l,row,r,params) {
    if (!flip || !l.freedom || Math.abs(frame.roll)>Math.PI/2) return row;
    // The rising rail needs full sole clearance well before the leg
    // finishes releasing its contact constraint.
    const clearance=.008*Math.min(1,4*l.freedom);
    const gap=rimClearance(l.ball,l.foot,inverse,frame.y,l.i?-1:1,shoe,lever,true)-clearance;
    if (gap>=0) return row;
    lever.applyQuaternion(deck);
    if (l.rollRoom) lever.sub(local.copy(l.pad).applyQuaternion(l.foot));
    lever.cross(normal);
    for (const p of params) p.jac[row]=0;
    const weight=6;
    for (const p of l.station) p.jac[row]=weight*p.axis.dot(normal);
    for (const p of l.boot) p.jac[row]=weight*p.axis.dot(lever);
    r[row]=weight*gap;
    return row+1;
  }

  // A pressure interval need not start or end on a planning knot. Join
  // the loaded position and its one-sided velocity to the interior cubic.
  function joins(n) {
    const edges=[];
    function stationAt(l,t) {
      const body=model.poseAt(feet,model.at(t,frame),t);
      const {position,quaternion}=feet[l.i];
      if (!drag) {
        local.subVectors(position,body.center);
        return [local.x,local.z,local.y];
      }
      inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert();
      local.copy(position);
      local.y-=frame.y;
      local.applyQuaternion(inverse);
      return [local.x,local.z,rimClearance(position,quaternion,inverse,frame.y,l.i?-1:1,shoe)];
    }
    function boundary(l,t,sign) {
      const at=stationAt(l,t), slope=stationAt(l,t-sign);
      for (let j=0;j<3;j++) slope[j]=(at[j]-slope[j])*sign;
      return {t,at,slope,index:l.station[0].index};
    }
    if (trick) for (const l of links) for (const {off,on} of l.swings) {
      const lo=Math.floor(off), hi=Math.ceil(on);
      if (hi-lo<=1) continue;
      if (!drag) {
        const left=Math.ceil(lo/dt)+4;
        if (left*dt+dt<hi) edges.push({...boundary(l,lo,1),width:left*dt-lo,knot:left});
        continue;
      }
      const a=boundary(l,lo,1), b=boundary(l,hi,-1);
      if (hi-lo<2*dt) edges.push({...a,width:hi-lo,end:b});
      else {
        const mid=Math.round((lo+hi)/(2*dt));
        const left=Math.min(mid,Math.ceil(lo/dt)+(lo<model.release ? 2 : 3));
        const right=Math.max(mid,Math.floor(hi/dt)-(hi<model.release ? 1 : 3));
        edges.push({...a,width:left*dt-lo,knot:left},{...b,width:right*dt-hi,knot:right});
      }
    }
    return (time,path,seed)=>{
      for (const {t,width,knot,at,slope,index,end} of edges) {
        const v=(time-t)/width;
        if (v<=0 || v>=1) continue;
        for (let k=0;k<3;k++) {
          const m=knot*n+index+k;
          const to=end ? end.at[k] : path[m];
          const rate=end ? end.slope[k] : (path[m+n]-path[m-n])/(2*dt);
          seed[index+k]=at[k]+(to-at[k])*ease(v)+width*v*(1-v)*((1-v)*slope[k]-v*rate);
        }
      }
    };
  }
  return {normal,limits,project,derivative,clearRail,joins};
}
