import { axleX, boltOffset, innerBolt, mount, outerBolt, profile, railWidth } from './geometry.js';
import { leadingEdge, outside } from './sole.js';
import { thigh, shin, halfPelvis } from './anthropometry.js';

const g=9.81;
const detectionLoad=5, minWidth=28; // N, ms
const variable=(value,scale,lo=-Infinity,hi=Infinity)=>({value,scale,lo,hi});
const reach=thigh+shin;
const clamp=(t,lo,hi)=>Math.max(lo,Math.min(hi,t));

// Estimate connected support in each foot's load field independently.
// A grid coefficient is an impulse; threshold its peak in N, not N s,
// so changing the time resolution doesn't change what counts as loaded.
function regions(grid,minimumLoad) {
  const active=[], last=[null,null];
  for (const {foot,start,width,down,along,force} of grid) {
    if (-force[1]<minimumLoad) {
      last[foot]=null;
      continue;
    }
    let region=last[foot];
    if (!region) {
      region=last[foot]={foot,down:0,along:0,center:0,width:0};
      active.push(region);
    }
    region.down+=down;
    region.along+=along;
    region.center+=down*(start+width/2);
    region.width+=width;
  }
  for (const p of active) {
    p.center/=p.down;
    // Seed a smooth pulse around the pressure centroid. Start, duration,
    // impulse and contact path are all free again in the continuous fit.
    p.width=clamp(.6*p.width,40,70);
  }
  return active.sort((a,b)=>a.center-b.center);
}

// Reduced shooting: every grid time can load either, both or neither
// shoe. The number of contacts is a result, not a control dimension.
export function ollieFlight(run,settings,articulate,{gridMs=50,minimumLoad=detectionLoad}={}) {
  const {strike,at,optimizer}=run, initial=at(Math.ceil(strike));
  const {shoe,landing}=settings;
  const speed=initial.riderVx, rise=1000*initial.riderVy/g;
  const wheelTime=1000*axleX/speed;
  const height=8*railWidth;
  const flight=2*rise+1000*(initial.riderY-.082-reach)/initial.riderVy;
  const T=clamp(flight,480,740);
  const apex=rise+wheelTime/3;
  // Reserve the planted approach to wheel contact for landing.
  const available=T-55, cells=Math.ceil(available/gridMs);
  if (!(cells>=1 && cells<=optimizer.maxCells && minimumLoad>0))
    throw new RangeError('Ollie search needs a positive load threshold and a grid that fits the shooting workspace');
  const dt=available/cells;
  // Start the ball over the axle relative to the chosen stance, with
  // the guide one baseplate farther up the kick. Only the grid uses a
  // fixed lever; refinement is free to move the patch along either end.
  const pads=landing.map(({x,angle},i)=>x+axleX-mount+shoe*leadingEdge(angle)+(i ? 0 : outerBolt-innerBolt));
  const handoff=initial.riderX+speed*apex/1000+reach*.21;
  // The guide can finish braking on the outer ball without first
  // planting the toe and then moving the entire shoe across the grip.
  const front=landing[0], heading=front.angle*Math.PI/180;
  const edgeX=shoe*(outside.x*Math.cos(heading)+outside.z*Math.sin(heading));
  const edgeZ=shoe*(outside.z*Math.cos(heading)-outside.x*Math.sin(heading));
  const frame={}, other={};
  function sample(t) {
    const ms=t+strike, a=Math.floor(ms), u=ms-a;
    at(a,frame);
    if (u) {
      at(a+1,other);
      for (const k of ['x','y','z','riderX','riderY','riderZ','pitch','roll','yaw','lz','lx','ly','vy','qx','qy','qz','qw'])
        frame[k]+=u*(other[k]-frame[k]);
    }
    return frame;
  }
  function optimize(selection,warm) {
    const contacts=[], variables=[];
    const grid=!selection;
    const count=grid ? 2*cells : selection.length;
    for (let j=0;j<count;j++) {
      const prior=selection?.[j], i=prior?.foot ?? j%2;
      const sign=i ? -1 : 1;
      const center=prior?.center ?? (Math.floor(j/2)+.5)*dt;
      const width=prior?.width ?? dt;
      const start=Math.max(0,center-width/2);
      const pocket=sign*pads[i];
      const slide=grid ? 0 : .25*shoe*Math.tanh(prior.along);
      // Start from the impulse needed to absorb the *incoming* angular
      // momentum, at whichever pocket is rising. Not a force target.
      const J=grid && j<2 ? Math.max(0,sign*initial.lz/pads[i]) : 0;
      const k=variables.length;
      variables.push(variable(prior?.down ?? J*Math.cos(initial.pitch),1,0,8),
        variable(prior?.along ?? J*Math.sin(initial.pitch),1,-6,6));
      if (!grid) variables.push(variable(0,.15,-.8,.8),variable(0,.003,-.03,.03),
        variable(start,12,0,available),variable(width,8,minWidth,110),
        variable(pocket,.01,i ? -landing[i].x-shoe/2 : 0,i ? 0 : landing[i].x+shoe/2),
        variable(slide,.015,-shoe*.35,shoe*.35));
      contacts.push({k,foot:i,start,width,center,point:[pocket,0,0],slide,force:[0,0,0],strike:true,brakeRadius:.29*shoe});
    }
    // Only a separate return stroke can roll onto the landing edge.
    // Do not impose a contact count or turn the initial drag into a brake.
    const brake=grid ? null : contacts.findLast(p=>!p.foot);
    if (brake && brake!==contacts.find(p=>!p.foot)) {
      // One shoe width at the same 2 m/s grip speed used below.
      brake.rollIn=1000*.39*shoe/2;
    }
    const final=variables.length;
    variables.push(variable(T,15,T-50,T+50));
    if (warm) variables.forEach((v,i)=>v.value=warm[i]);
    function evaluate(x,r,linear,pass) {
      r.length=0;
      const end=x[final];
      for (const p of contacts) {
        const {k,point,force}=p;
        p.down=x[k]; p.along=x[k+1];
        if (!grid) {
          point[2]=x[k+3]; p.start=x[k+4]; p.width=x[k+5]; point[0]=x[k+6]; p.slide=x[k+7];
        }
        const {slide}=p;
        point[1]=.024+profile(point[0],point[2]);
        p.rise=profile(point[0]+slide/2,point[2])-profile(point[0]-slide/2,point[2]);
        const peak=Math.PI*500/p.width;
        force[0]=p.along*peak; force[1]=-p.down*peak; force[2]=grid ? 0 : x[k+2]*peak;
      }
      run.flight(contacts,Math.ceil(strike+T+52),linear);
      // Unwrap pitch so the optimizer cannot buy a cheap landing by
      // allowing the deck to turn upside down and complete a rotation.
      let theta=initial.pitch, last=theta;
      for (let j=1;j<=8;j++) {
        const f=sample(end*j/8);
        const a=Math.atan2(2*(f.qx*f.qy+f.qw*f.qz),1-2*(f.qy*f.qy+f.qz*f.qz));
        theta+=Math.atan2(Math.sin(a-last),Math.cos(a-last)); last=a;
      }
      const f=frame;
      // Estimate the time reserved for planting over the last deck
      // width of descent. Playback uses the integrated wheel gap.
      const settle=2*railWidth/Math.abs(f.vy);
      const hard=grid ? 1 : Math.min(30,(warm ? 8 : 1)+pass*3);
      const close=hard/.01;
      r.push(theta*close*.4,f.lz*close*.25,(f.y-.082)*close,
        (f.x-f.riderX)*close,(f.riderY-.082-reach-.10)/.025);
      if (!grid) r.push(f.roll*close*.2,f.lx*close,f.ly*close,f.yaw*close*.2,(f.z-f.riderZ)*close);
      const target=height+.016;
      for (const sign of [1,-1]) {
        let t=apex-sign*wheelTime;
        for (let i=0;i<3;i++) {
          const q=sample(t);
          const gap=handoff-q.x-sign*axleX*Math.cos(q.pitch)-.055*Math.sin(q.pitch);
          t=clamp(t+1000*gap/speed,apex-2*wheelTime,apex+2*wheelTime);
        }
        const q=sample(t);
        const bottom=q.y+sign*axleX*Math.sin(q.pitch)-.055*Math.cos(q.pitch)-.027;
        r.push(Math.min(0,bottom-target)/.002);
      }
      const crest=sample(apex);
      r.push((crest.y-height-.065)/.012,crest.vy/1.5);
      // Boned style: reach the leading leg out and keep the trailing
      // ankle tucked. Express the task in the moving rider frame.
      const fold=sample(apex+wheelTime*1.7);
      r.push((fold.x-fold.riderX-reach*.30)/.012,
        (2*mount*Math.sin(fold.pitch)+shoe*.73)/.012,
        (fold.riderY-fold.y-reach*.69)/.045);
      if (!grid) r.push((fold.z-fold.riderZ-.30*halfPelvis)/.003,fold.roll/.018,fold.yaw/.013);
      const rising=sample(2*wheelTime);
      r.push((rising.x-rising.riderX-halfPelvis)/.025,Math.max(0,rising.pitch-.72)/.025);
      let knot=0;
      for (const p of contacts) {
        const {k,point:[a,,c],down,along,start,width,center}=p;
        let flex,bend,bank;
        if (p.rollIn) {
          // Charge both the free recovery speed and the loaded slide
          // speed. Otherwise the optimizer can simply move the snap
          // into the pressure interval. Keep trial costs finite at impact.
          const time=Math.max(.02,(end-start-width)/1000-settle);
          const dx=a+p.slide/2-front.x-edgeX, dz=c-front.z-edgeZ;
          r.push(dx/(.35*time),dz/(.35*time),p.slide*1000/width);
        }
        const side=grid ? 0 : x[k+2];
        r.push(down/4,along/4);
        if (!grid) r.push(side/.4,c/.012,(start+width/2-center)/50,(width-variables[k+5].value)/25,
          Math.max(0,start+width-end+85)/3,
          // Local pressure trust radius: half a mounting-hole span.
          (a-variables[k+6].value)/boltOffset,(p.slide-variables[k+7].value)/.035,
          Math.max(0,Math.abs(p.slide)*1000/width-2)/.25);
        for (const u of [.1,.5,.9]) {
          const q=sample(start+width*u);
          const px=a+p.slide*(u-.5), h=.0001;
          const slope=Math.atan((profile(px+h,c)-profile(px-h,c))/(2*h))+q.pitch;
          const normal=down*Math.cos(slope)+along*Math.sin(slope);
          const shear=along*Math.cos(slope)-down*Math.sin(slope);
          r.push(Math.max(0,Math.hypot(shear,side)-.78*normal)/(grid ? .12 : .025));
          if (warm) {
            const [gap,limit,knee,ankle,q,b,h]=optimizer.leg(knot++,strike+start+width*u,u,!linear && !pass);
            r.push(gap/.001,limit/.015,knee/settings.kneeTorque,ankle/settings.ankleTorque);
            if (flex!==undefined) {
              const rate=(q-flex)*2500/width;
              const swing=Math.hypot((b-bend)*Math.cos((h+bank)/2),h-bank)*2500/width;
              r.push(rate/settings.kneeSpeed,Math.max(0,Math.abs(rate)-settings.kneeSpeed)/.25,
                swing/settings.ankleSpeed,Math.max(0,swing-settings.ankleSpeed)/.25);
            }
            flex=q; bend=b; bank=h;
          }
        }
      }
    }
    const x=optimizer.shoot(variables,evaluate,warm ? 8 : 18);
    return {contacts,x};
  }
  // A wide grid cell can carry enough impulse for a shorter, stronger
  // stroke. Screen at the grid's noise floor or the least peak that
  // could reach the requested load at minWidth, whichever is higher.
  const threshold=Math.min(minimumLoad,Math.max(detectionLoad,minimumLoad*minWidth/dt));
  let active=regions(optimize().contacts,threshold);
  refit: while (active.length) {
    let fit=optimize(active);
    for (let block=0;;block++) {
      // Reject a vanished support before fitting the leg to it. Even a
      // tiny touch imposes a full reattachment and can reverse the knee.
      if (fit.contacts.some(p=>-p.force[1]<minimumLoad)) {
        active=fit.contacts.filter(p=>-p.force[1]>=minimumLoad);
        continue refit;
      }
      if (block===2) return fit.contacts.sort((a,b)=>a.start-b.start);
      articulate(fit.contacts);
      optimizer.collocate(fit.contacts,optimizer.supports);
      fit=optimize(active,fit.x);
    }
  }
  return [];
}
