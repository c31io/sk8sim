import { axleX, mount, profile, railWidth } from './geometry.js';
import { collocate } from './actuation.js';
import { thigh, shin, halfPelvis } from './anthropometry.js';

const g=9.81;
const variable=(value,scale,lo=-Infinity,hi=Infinity)=>({value,scale,lo,hi});
const reach=thigh+shin;
const clamp=(t,lo,hi)=>Math.max(lo,Math.min(hi,t));

// Reduced single shooting. The controls are impulses (N s), pressure
// coordinates (m), timing and duration (ms). No board state is assigned.
// The two shoes compete for each support interval in the first solve.
export function ollieFlight(run,settings,articulate) {
  const {strike,at,optimizer}=run, initial=at(Math.ceil(strike));
  const {shoe,landing}=settings;
  const speed=initial.riderVx, rise=1000*initial.riderVy/g;
  const wheelTime=1000*axleX/speed;
  const height=8*railWidth;
  const flight=2*rise+1000*(initial.riderY-.082-reach)/initial.riderVy;
  const T=clamp(flight,480,740);
  const apex=rise+wheelTime/3;
  const centers=[0,apex-wheelTime,apex+wheelTime,(apex+T+wheelTime)/2];
  const windows=[.72*wheelTime,wheelTime,.8*wheelTime,.65*wheelTime];
  const near=clamp(mount+.36*shoe,.275,.32);
  const handoff=initial.riderX+speed*apex/1000+reach*.21;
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
    const both=!selection;
    for (let j=0;j<4;j++) for (let i=0;i<2;i++) {
      const prior=selection?.[j];
      if (prior && prior.foot!==i) continue;
      const sign=i ? -1 : 1;
      const pocket=j===0 ? near : j===1 ? near+.04 : landing[i].x+(j===2 ? .24 : .20)*shoe;
      const slide=sign*(j===3 ? -.20 : j===1 ? .12 : .25)*shoe;
      const start=Math.max(0,centers[j]-windows[j]/2);
      // Start from the impulse needed to absorb the *incoming* angular
      // momentum, at whichever pocket is rising. Not a force target.
      const J=j===0 ? Math.max(0,sign*initial.lz/near) : 0;
      const k=variables.length;
      variables.push(variable(prior?.down ?? J*Math.cos(initial.pitch),1,0,8),
        variable(prior?.along ?? J*Math.sin(initial.pitch),1,-6,6));
      if (!both) variables.push(variable(0,.15,-.8,.8),variable(0,.003,-.03,.03),
        variable(start,12,j ? start-45 : 0,j ? start+45 : 0),variable(windows[j],8,28,90),
        variable(sign*pocket,.01,sign*pocket-.024,sign*pocket+.024),variable(slide,.015,-shoe*.35,shoe*.35));
      contacts.push({j,k,foot:i,start,width:windows[j],point:[sign*pocket,0,0],slide,force:[0,0,0],strike:true,brakeRadius:.29*shoe});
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
        if (!both) {
          point[2]=x[k+3]; p.start=x[k+4]; p.width=x[k+5]; point[0]=x[k+6]; p.slide=x[k+7];
        }
        const {slide}=p;
        point[1]=.024+profile(point[0],point[2]);
        p.rise=profile(point[0]+slide/2,point[2])-profile(point[0]-slide/2,point[2]);
        const peak=Math.PI*500/p.width;
        force[0]=p.along*peak; force[1]=-p.down*peak; force[2]=both ? 0 : x[k+2]*peak;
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
      const hard=both ? 1 : Math.min(30,(warm ? 8 : 1)+pass*3);
      const close=hard/.01;
      r.push(theta*close*.4,f.lz*close*.25,(f.y-.082)*close,
        (f.x-f.riderX)*close,(f.riderY-.082-reach-.10)/.025);
      if (!both) r.push(f.roll*close*.2,f.lx*close,f.ly*close,f.yaw*close*.2,(f.z-f.riderZ)*close);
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
      if (!both) r.push((fold.z-fold.riderZ-.30*halfPelvis)/.003,fold.roll/.018,fold.yaw/.013);
      const rising=sample(2*wheelTime);
      r.push((rising.x-rising.riderX-halfPelvis)/.025,Math.max(0,rising.pitch-.72)/.025);
      let knot=0;
      for (const p of contacts) {
        const {k,point:[a,,c],down,along,start,width,j}=p;
        let flex;
        const side=both ? 0 : x[k+2];
        r.push(down/4,along/4);
        if (!both) r.push(side/.4,c/.012,(start+width/2-centers[j])/30,(width-windows[j])/14,
          (a-variables[k+6].value)/.015,(p.slide-variables[k+7].value)/.02,
          Math.max(0,Math.abs(p.slide)*1000/width-2)/.25);
        for (const u of [.1,.5,.9]) {
          const q=sample(start+width*u);
          const px=a+p.slide*(u-.5), h=.0001;
          const slope=Math.atan((profile(px+h,c)-profile(px-h,c))/(2*h))+q.pitch;
          const normal=down*Math.cos(slope)+along*Math.sin(slope);
          const shear=along*Math.cos(slope)-down*Math.sin(slope);
          r.push(Math.max(0,Math.hypot(shear,side)-.78*normal)/(both ? .12 : .025));
          if (warm) {
            const [gap,angle,knee,ankle]=optimizer.leg(knot++,strike+start+width*u,u);
            r.push(Math.max(0,gap)/.002,Math.max(0,angle-150*Math.PI/180)/.01,
              knee/settings.kneeTorque,ankle/settings.ankleTorque);
            if (flex!==undefined) {
              const rate=(angle-flex)*2500/width;
              r.push(rate/settings.kneeSpeed,Math.max(0,Math.abs(rate)-settings.kneeSpeed)/.25);
            }
            flex=angle;
          }
        }
      }
    }
    const x=optimizer.shoot(variables,evaluate,both ? 10 : warm ? 12 : 18);
    return {contacts,x};
  }
  const {contacts}=optimize();
  const active=centers.map((_,j)=>contacts[2*j+(contacts[2*j+1].down>contacts[2*j].down ? 1 : 0)]);
  const trial=optimize(active);
  const body=articulate(trial.contacts);
  collocate(body,trial.contacts,optimizer.supports);
  return optimize(trial.contacts,trial.x).contacts;
}
