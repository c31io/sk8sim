import { Quaternion, Vector3 } from 'three/webgpu';
import { profile } from './geometry.js';

// Reduced 1.70 m rider. Hip, knee and ankle are joint centers, not
// skin markers. Segment mass fractions are per leg; the rest includes
// the pelvis, trunk, head and both arms.
const thigh=.42, shin=.43, halfPelvis=.095;
export const shinShare=.0465, footShare=.0145;
const thighShare=.10;
const upperShare=1-2*(thighShare+shinShare+footShare);
const rad=Math.PI/180;
const reach=flex=>Math.sqrt(thigh**2+shin**2+2*thigh*shin*Math.cos(flex*rad));
const shortest=reach(150), longest=reach(5);
const clamp=(v,min,max)=>Math.max(min,Math.min(max,v));
const vec=()=>new Vector3();
const up=new Vector3(0,1,0), across=new Vector3(1,0,0);

// In the tracking camera's coordinates: world axes, deck X/Z removed.
// Sit back as the legs tuck, rather than driving both knees straight
// through the toes. This is a posture preference, never a COM correction.
function pelvis(out,f,hand,soleHeight) {
  let u=clamp((1.08-(f.riderY-soleHeight))/.66,0,1);
  u=u*u*(3-2*u);
  // Hinge through the middle of the squat. The hip moves heelward
  // before the knee folds fully so a planted shin needn't over-flex.
  const hinge=Math.sin(Math.PI*u);
  const back=.075+.18*u+.18*hinge;
  // Lengthen through the trunk before touchdown instead of locking the
  // knees to reach the falling deck.
  const extend=clamp((f.riderY-soleHeight-.96)/.145,0,1);
  return out.set(f.riderX-f.x,f.riderY-.187+.067*u+.06*hinge-.066*extend,f.riderZ-f.z-hand*back);
}

function leg() {
  return {hip:vec(),knee:vec(),ankle:vec(),heel:vec(),toe:vec(),flex:0,bend:0,bank:0};
}

export function bodyFrame() {
  return {center:vec(),pelvis:vec(),legs:[leg(),leg()],upper:vec(),
    legP:vec(),upperP:vec(),legL:vec(),upperL:vec(),upperSpin:vec()};
}

// Solve in shoe coordinates. The knee lies on the intersection circle of
// two spheres about hip and ankle. Choose the forward, slightly splayed
// solution, then enforce flexion and side bend relative to the shin.
export function legSolver({settings,trick,snap,end,catchTime}) {
  const {hand,shoe,high,boned}=settings;
  // Stance-independent posture controls, fitted against the knee and
  // ankle envelope. The high jump hikes the leading hip while the rear
  // toe is still pushing. The classic jump needs more trunk extension.
  const shift=high && boned ? .073 : .042;
  const extend=!high ? .023 : boned ? .079 : trick===1 ? .119 : .095;
  const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
  const ankleOffset=new Vector3(0,.075,-.35*shoe);
  const axis=vec(),pole=vec(),tibia=vec(),limited=vec(),delta=vec();
  const arm=vec(),pivotToHip=vec(),target=vec(),inverse=new Quaternion(),turn=new Quaternion();
  const pivot=vec(), hipAxis=vec(), facing=vec();
  // The shoe angles are outward from across the board, so the toe
  // bisector uses their difference. A stagger turns the hip line too.
  const [left,right]=settings.feet;
  const stance=(left.angle-right.angle)*rad/2-
    .4*Math.atan2(hand*(left.z-right.z),Math.abs(left.x-right.x));
  const highBone=boned && high;
  const kick=trick===2 ? Math.min(1,settings.spinScale) : 0;
  function solve(leg,foot,i,anchor,fold,load,sweep) {
    const {position,quaternion:q}=foot;
    const sign=i ? -1 : 1;
    leg.hip.addScaledVector(hipAxis,sign);
    inverse.copy(q).invert();
    axis.subVectors(leg.hip,position).applyQuaternion(inverse).sub(ankleOffset);
    const distance=axis.length();
    const d=clamp(distance,shortest,longest);
    axis.normalize();
    if (distance!==d) position.addScaledVector(delta.copy(axis).applyQuaternion(q),distance-d);
    const along=(d*d+shin*shin-thigh*thigh)/(2*d);
    // Blend the foot's bend plane with the pelvis heading, so the knee
    // does not whip around with a rolling, flicking or swivelling shoe.
    const tuck=clamp((.86-leg.hip.y+position.y)/.5,0,1);
    // Open the knee toward the kick as the leg lengthens. A tucked
    // knee follows the toe line instead of forcing the ankle to its stop.
    const opening=fold ? fold*(.12+ease((d-.45)/.34)) : 0;
    const splay=sign*(.35*tuck-.16+opening);
    delta.set(facing.x+splay*facing.z,.35*fold,facing.z-splay*facing.x);
    pole.set(sign*.21,1-.65*fold,.47).addScaledVector(delta.applyQuaternion(inverse),1.55);
    // In a kickflip the knee leads the toe. Open the thigh from
    // across the board toward the raised end, then let the foot pass
    // it. These are preferred bend planes, not prescribed joint angles.
    if (kick && sign*hand!==end) {
      if (load) pole.lerp(delta.set(0,.72,hand*2).applyQuaternion(inverse),load);
      if (sweep) pole.lerp(delta.set(-end*2,.5,hand*.86).applyQuaternion(inverse),sweep);
    }
    pole.addScaledVector(axis,-pole.dot(axis)).normalize();
    tibia.copy(axis).multiplyScalar(along).addScaledVector(pole,Math.sqrt(shin*shin-along*along)).divideScalar(shin);
    if (fold && sign*hand===end) {
      // With near-equal links the shin sweeps about half the knee angle.
      // Bias the tuck toward that bend, offset by the inclined leg line.
      // Swivelling about hip–ankle keeps both lengths and the edge contact
      // fixed. This is a preference; the anatomical stops still apply.
      const flex=Math.acos((d*d-thigh*thigh-shin*shin)/(2*thigh*shin));
      const targetBend=.5*flex-33*rad;
      const error=targetBend-Math.atan2(tibia.z,tibia.y);
      tibia.applyAxisAngle(axis,sign*1.25*fold*error);
    }
    const bend=Math.atan2(tibia.z,tibia.y), bank=Math.asin(clamp(tibia.x,-1,1));
    leg.bend=clamp(bend,-50*rad,38*rad);
    leg.bank=clamp(bank,-30*rad,30*rad);
    if (leg.bend!==bend || leg.bank!==bank) {
      const c=Math.cos(leg.bank);
      limited.set(Math.sin(leg.bank),Math.cos(leg.bend)*c,Math.sin(leg.bend)*c);
      // Swivel the shoe about its contact (about the ankle when free).
      // With shin direction now fixed in the shoe, pivot-to-knee is a
      // rigid arm. Rotate that arm just enough to preserve thigh length.
      pivot.subVectors(ankleOffset,anchor);
      arm.copy(pivot).addScaledVector(limited,shin);
      pivotToHip.copy(pivot).addScaledVector(axis,d);
      const length=arm.length(), radius=pivotToHip.length();
      const cos=clamp((radius*radius+length*length-thigh*thigh)/(2*radius*length),-1,1);
      arm.divideScalar(length);
      pivotToHip.divideScalar(radius);
      target.copy(pivotToHip).addScaledVector(arm,-arm.dot(pivotToHip)).normalize();
      target.multiplyScalar(Math.sqrt(1-cos*cos)).addScaledVector(arm,cos);
      turn.setFromUnitVectors(target,pivotToHip);
      position.add(delta.copy(anchor).applyQuaternion(q));
      q.multiply(turn);
      position.sub(delta.copy(anchor).applyQuaternion(q));
      tibia.copy(limited);
    }
    leg.ankle.copy(ankleOffset).applyQuaternion(q).add(position);
    tibia.applyQuaternion(q);
    leg.knee.copy(tibia).multiplyScalar(shin).add(leg.ankle);
    // The ankle correction can itself run into a knee stop. In that
    // case the foot target must yield, not the length of either link.
    axis.subVectors(leg.hip,leg.knee);
    const length=axis.length();
    axis.divideScalar(length);
    const cos=axis.dot(tibia);
    const bounded=clamp(cos,Math.cos(150*rad),Math.cos(5*rad));
    if (bounded!==cos || Math.abs(length-thigh)>1e-8) {
      axis.addScaledVector(tibia,-cos).normalize().multiplyScalar(Math.sqrt(1-bounded*bounded)).addScaledVector(tibia,bounded);
      delta.copy(leg.hip).addScaledVector(axis,-thigh).sub(leg.knee);
      leg.knee.add(delta); leg.ankle.add(delta); position.add(delta);
    }
    leg.flex=Math.acos(bounded);
    leg.heel.set(0,.035,-.7*shoe).applyQuaternion(q).add(position);
    leg.toe.set(0,.035,.26*shoe).applyQuaternion(q).add(position);
  }
  return (body,feet,anchors,f,time)=>{
    body.center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    const l=feet[0].position, r=feet[1].position;
    const soleHeight=(l.y+r.y)/2;
    pelvis(body.pelvis,f,hand,soleHeight);
    const t=time-snap;
    // Unwind for the snap. Once the shoes have left their setup,
    // face the midpoint of their reach relative to the rider, biased
    // by the line between the balls. Do not follow a spinning deck.
    const follow=ease((t-64)/135);
    const ahead=hand*((l.x+r.x)/2-body.center.x);
    const stagger=Math.atan2(hand*(l.z-r.z),Math.max(2*halfPelvis,hand*(l.x-r.x)));
    // Transfer onto the reaching hip before the snap. Unwind the
    // pelvis sooner than the shoe so the kick can follow through.
    const load=kick*(1-ease((t+190)/105));
    const sweep=kick*ease((t+86)/134)*(1-ease((t-103)/135));
    const yaw=stance*(1-ease((t+120)/110))-end*hand*.14*sweep+
      follow*((highBone ? .88 : .24)*Math.atan(ahead/.32)-.14*stagger);
    facing.set(hand*Math.sin(yaw),0,hand*Math.cos(yaw));
    let tilt=0;
    if (end && t>-115 && t<265) {
      const drive=ease((t+115)/105)*(1-ease((t-90)/175));
      const reach=Math.exp(-(((t-66)/39)**2));
      arm.set(end*shift*reach,-.153-extend*reach,-hand*(.192-.041*reach));
      // Rotate the drive about the midsole at ankle height. Translating
      // the hips straight over the toes re-flexes the ankles mid-push.
      // Release the hinge as the kicking hip opens and the feet unload.
      const hinge=.28*(1-sweep)*(1-ease((t+8)/115));
      if (hinge) {
        const c=Math.cos(hinge), s=Math.sin(hinge);
        const height=f.riderY+arm.y-f.y-.083, offset=hand*arm.z+.2*shoe;
        arm.y+=height*(c-1)+offset*s;
        arm.z+=hand*(offset*(c-1)-height*s);
      }
      body.pelvis.lerp(delta.copy(body.center).add(arm),drive);
      if (high) {
        // Rotate the rigid pelvis about its center; never lengthen a leg
        // or translate the integrated rider COM to close a reach error.
        tilt=-end*hand*.59*Math.exp(-(((t-58)/36)**2));
      }
    }
    // Hike the guide hip as the feet reach away and the rear shoe
    // rises. A low landing squat alone must not trigger the extension.
    let fold=0;
    if (highBone) {
      const rearHeight=body.center.y-(end*hand>0 ? l.y : r.y);
      const reach=-end*hand*ahead;
      fold=follow*ease(reach/.08)*ease((.89-rearHeight)/.30);
      const stretch=follow*ease((reach-.045)/.13)*ease((.94-rearHeight)/.39);
      tilt-=end*hand*.52*stretch;
      body.pelvis.x+=end*.061*stretch;
      body.pelvis.y+=(.052+.038*ease((.68-body.center.y+f.y)/.10))*stretch;
    }
    const width=halfPelvis*Math.cos(tilt);
    hipAxis.set(facing.z*width,halfPelvis*Math.sin(tilt),-facing.x*width);
    body.pelvis.x-=end*(high ? .14 : .126)*sweep;
    body.pelvis.y-=.10*fold+(high ? .083 : .054)*sweep;
    body.pelvis.z+=hand*.03*fold;
    if (boned || !end) {
      // As both feet reach down together, retain a heelward hip offset
      // proportional to the reach. Blend back into the squat under load.
      const height=f.riderY-soleHeight;
      const extension=(end ? follow : 1)*ease((height-.70)/.18);
      const back=.09+.25*height;
      body.pelvis.z+=extension*(body.center.z-hand*back-body.pelvis.z);
    }
    if (trick>=4 && catchTime!==null) {
      // As the turning truck arrives, a raised toe rail uses up ankle
      // bend. Hinge back over the heels rather than rolling the shoe off
      // its pressure point. Unwind as the deck levels and the legs reach.
      const catchLoad=ease((time-catchTime+130)/135);
      const tuck=1-ease((f.riderY-soleHeight-.48)/.37);
      body.pelvis.z-=hand*.14*catchLoad*tuck*ease((.1+hand*f.roll)/.28);
    }
    body.upper.copy(body.center);
    for (let i=0;i<2;i++) {
      const l=body.legs[i];
      l.hip.copy(body.pelvis);
      solve(l,feet[i],i,anchors[i],fold,load,sweep);
      // Uniform links. Solve the upper mass position so articulation
      // cannot move the rider COM, including when only one knee tucks.
      body.upper.addScaledVector(l.hip,-thighShare/2).addScaledVector(l.knee,-(thighShare+shinShare)/2)
        .addScaledVector(l.ankle,-shinShare/2).addScaledVector(l.heel,-footShare/2).addScaledVector(l.toe,-footShare/2);
    }
    body.upper.divideScalar(upperShare);
  };
}

// A requested contact must fit the leg before it can exert a force.
// Predict the hip height with the opposite sole over the deck. The full
// paired solve uses both shoe heights and the actual concave contact.
export function canPlant(f,settings,grip,i,headingHand,bank=grip.bank??0) {
  const q=new Quaternion(f.qx,f.qy,f.qz,f.qw);
  const point=new Vector3(grip.x,.008+profile(grip.x,grip.z),grip.z).applyQuaternion(q);
  point.y+=f.y;
  const hip=pelvis(vec(),f,settings.hand,(f.y+point.y)/2);
  hip.x+=(i?-1:1)*settings.hand*halfPelvis;
  const yaw=(headingHand<0 ? Math.PI : 0)+(i?-1:1)*grip.angle*rad;
  const ankle=new Vector3(0,.075,-.35*settings.shoe).applyAxisAngle(up,yaw)
    .applyAxisAngle(across,bank).applyQuaternion(q).add(point);
  const d=hip.distanceTo(ankle);
  return d>=shortest && d<=longest;
}

// All angular momenta below use the moving whole-rider COM as origin.
// Integrate r × v along each uniform rod, including its own rotation.
// Endpoint velocities are relative to the COM, not the tracking camera.
export function momentumSolver(mass) {
  const a=vec(),b=vec(),va=vec(),vb=vec(),tmp=vec(),cross=vec();
  return (body,prev,next,dt,f)=>{
    const {legP,upperP,legL,upperL,upperSpin}=body;
    legP.set(0,0,0); legL.set(0,0,0);
    function link(i,start,end,share) {
      const l=body.legs[i], p=prev.legs[i], n=next.legs[i];
      const m=mass*share;
      a.subVectors(l[start],body.center); b.subVectors(l[end],body.center);
      va.subVectors(n[start],p[start]).sub(next.center).add(prev.center).divideScalar(dt);
      vb.subVectors(n[end],p[end]).sub(next.center).add(prev.center).divideScalar(dt);
      legP.addScaledVector(va,m/2).addScaledVector(vb,m/2);
      legL.addScaledVector(cross.crossVectors(a,tmp.copy(va).multiplyScalar(2).add(vb)),m/6);
      legL.addScaledVector(cross.crossVectors(b,tmp.copy(vb).multiplyScalar(2).add(va)),m/6);
    }
    for (let i=0;i<2;i++) {
      link(i,'hip','knee',thighShare);
      link(i,'knee','ankle',shinShare);
      link(i,'heel','toe',footShare);
    }
    upperL.set(f.riderLx,f.riderLy,f.riderLz).sub(legL);
    upperSpin.copy(upperL).add(cross.crossVectors(tmp.subVectors(body.upper,body.center),legP));
    tmp.set(f.riderVx,f.riderVy,f.riderVz).multiplyScalar(mass);
    legP.addScaledVector(tmp,1-upperShare);
    upperP.subVectors(tmp,legP);
  };
}
