import { Quaternion, Vector3 } from 'three/webgpu';
import { profile } from './geometry.js';
import { upperPoints, massArms } from './centroid.js';
import { thigh, shin, halfPelvis } from './anthropometry.js';

// Segment mass fractions are per leg; the rest includes the pelvis,
// trunk, head and both arms.
export const shinShare=.0465, footShare=.0145;
export const thighShare=.10;
export const upperShare=1-2*(thighShare+shinShare+footShare);
const rad=Math.PI/180;
const reach=flex=>Math.sqrt(thigh**2+shin**2+2*thigh*shin*Math.cos(flex*rad));
const shortest=reach(150), longest=reach(5);
// Preferred pop-leg direction cosines and signed hip hike (fraction of
// pelvis width) before and after guide transfer. Mirror with end/hand.
// These tune posture, not the launch impulse or the time of impact.
const drivePose=[
  null,
  {forward:.32, side:-.18, from:.88, to:-.34, lead:-.25},
  {forward:.301, side:-.203, from:.93, to:-.281, lead:-.348},
  {forward:.45, side:-.03, from:.84, to:-.27, lead:-.02},
];
const transfer=t=>t<=-2 ? 0 : t<2 ? (t+2)**2/8 : t;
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
    legP:vec(),upperP:vec(),legL:vec(),upperL:vec(),upperSpin:vec(),points:upperPoints()};
}

// Solve in shoe coordinates. The knee lies on the intersection circle of
// two spheres about hip and ankle. Choose the forward, slightly splayed
// solution, then enforce flexion and side bend relative to the shin.
export function legSolver({settings,trick,snap,end,strike,overlap,catchTime,landing},supports) {
  const {hand,shoe}=settings;
  // Stance-independent posture controls, fitted against the knee and
  // ankle envelope. The high jump hikes the leading hip while the rear
  // toe is still pushing.
  const bone=trick===1;
  let returning=0;
  const shift=bone ? .073 : .042;
  const extend=bone ? .079 : .095;
  const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
  const ankleOffset=new Vector3(0,.075,-.35*shoe);
  const axis=vec(),pole=vec(),tibia=vec(),limited=vec(),delta=vec();
  const arm=vec(),pivotToHip=vec(),target=vec(),inverse=new Quaternion(),turn=new Quaternion();
  const pivot=vec(), hipAxis=vec(), facing=vec();
  const requested=new Quaternion(), origin=vec();
  // The shoe angles are outward from across the board, so the toe
  // bisector uses their difference. A stagger turns the hip line too.
  const [left,right]=settings.feet;
  const stance=(left.angle-right.angle)*rad/2-
    .4*Math.atan2(hand*(left.z-right.z),Math.abs(left.x-right.x));
  const kick=trick===2 ? Math.min(1,settings.spinScale) : 0;
  const pop=end*hand>0 ? 0 : 1;
  const drive=strike>0 && drivePose[trick];
  const toePad=new Vector3(0,0,.269*shoe);

  // Keep the toe fixed in the requested sole path. Open the leg in its
  // current bend plane, and solve back up to the hip from that contact.
  // Both anatomical stops are reached at the integrated ground strike.
  function extendPop(leg,foot,amount) {
    const q=foot.quaternion;
    const flex=leg.flex+amount*(5*rad-leg.flex);
    const length=Math.sqrt(thigh*thigh+shin*shin+2*shin*thigh*Math.cos(flex));
    axis.subVectors(leg.hip,leg.ankle).normalize();
    pole.subVectors(leg.knee,leg.ankle);
    pole.addScaledVector(axis,-pole.dot(axis)).normalize();
    axis.x+=amount*(-end*drive.forward-axis.x);
    axis.z+=amount*(hand*drive.side-axis.z);
    axis.y=Math.sqrt(1-axis.x*axis.x-axis.z*axis.z);
    pole.addScaledVector(axis,-axis.dot(pole)).normalize();
    const along=(length*length+shin*shin-thigh*thigh)/(2*length);
    tibia.copy(axis).multiplyScalar(along).addScaledVector(pole,Math.sqrt(shin*shin-along*along)).divideScalar(shin);

    const local=delta.copy(tibia).applyQuaternion(inverse.copy(q).invert());
    const angle=Math.atan2(local.z,local.y);
    leg.bend=angle-amount*(angle+50*rad);
    const bank=Math.asin(clamp(local.x,-1,1));
    leg.bank=clamp(bank,-30*rad,30*rad);
    pivot.copy(toePad).applyQuaternion(q).add(foot.position);
    q.multiply(turn.setFromAxisAngle(across,angle-leg.bend));
    if (leg.bank!==bank) {
      target.set(0,Math.sin(leg.bend),-Math.cos(leg.bend));
      q.multiply(turn.setFromAxisAngle(target,bank-leg.bank));
    }
    foot.position.copy(pivot).sub(delta.copy(toePad).applyQuaternion(q));
    leg.ankle.copy(ankleOffset).applyQuaternion(q).add(foot.position);
    leg.knee.copy(tibia).multiplyScalar(shin).add(leg.ankle);
    leg.hip.copy(axis).multiplyScalar(length).add(leg.ankle);
    leg.flex=flex;
  }

  function setHipAxis(tilt) {
    const width=halfPelvis*Math.cos(tilt);
    hipAxis.set(facing.z*width,halfPelvis*Math.sin(tilt),-facing.x*width);
  }
  function solve(leg,foot,i,anchor,fold,load,sweep,thrust,pointToe,tracking=false,planted=false) {
    const {position,quaternion:q}=foot;
    const sign=i ? -1 : 1;
    if (!tracking) leg.hip.addScaledVector(hipAxis,sign);
    inverse.copy(q).invert();
    axis.subVectors(leg.hip,position).applyQuaternion(inverse).sub(ankleOffset);
    const distance=axis.length();
    const d=clamp(distance,shortest,longest);
    axis.normalize();
    if (distance!==d) position.addScaledVector(delta.copy(axis).applyQuaternion(q),distance-d);
    const along=(d*d+shin*shin-thigh*thigh)/(2*d);
    if (tracking) {
      // A support constraint acts on the existing swing. Preserve the
      // planned knee plane instead of choosing another one from the shoe.
      pole.subVectors(leg.knee,leg.hip).applyQuaternion(inverse);
    } else {
      bendPlane(sign,position,d,leg.hip.y,fold,load,sweep,thrust);
    }
    pole.addScaledVector(axis,-pole.dot(axis)).normalize();
    tibia.copy(axis).multiplyScalar(along).addScaledVector(pole,Math.sqrt(shin*shin-along*along)).divideScalar(shin);
    if (fold && sign*hand===end) {
      // Leave ankle travel for the return instead of pinning a tightly
      // folded leg at its dorsiflexion stop through the whole pull.
      // Swivelling about hip–ankle keeps both lengths and the edge contact
      // fixed. This is a preference; the anatomical stops still apply.
      const flex=Math.acos((d*d-thigh*thigh-shin*shin)/(2*thigh*shin));
      const targetBend=.5*flex-33*rad+returning*(.25*flex-37*rad);
      const error=targetBend-Math.atan2(tibia.z,tibia.y);
      tibia.applyAxisAngle(axis,sign*(1.25+.55*returning)*fold*error);
    }
    // At the incoming truck, use the knee's remaining swivel before
    // rolling the sole through the rail at the lateral ankle stop.
    if (planted && Math.abs(tibia.x)>.5) {
      const center=axis.x*axis.dot(tibia);
      const a=tibia.x-center, b=delta.crossVectors(axis,tibia).x;
      const radius=Math.hypot(a,b);
      if (radius>1e-8) {
        const root=Math.acos(clamp((Math.sign(tibia.x)*.5-center)/radius,-1,1));
        const phase=Math.atan2(b,a);
        tibia.applyAxisAngle(axis,clamp(phase-Math.sign(phase)*root,-.15,.15));
      }
    }
    const bend=Math.atan2(tibia.z,tibia.y), bank=Math.asin(clamp(tibia.x,-1,1));
    leg.bend=clamp(bend,-50*rad,38*rad);
    if (pointToe) leg.bend-=pointToe*(leg.bend+50*rad);
    leg.bank=clamp(bank,-30*rad,30*rad);
    const limitedAnkle=leg.bend!==bend || leg.bank!==bank;
    if (limitedAnkle) {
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
      if (pointToe) {
        // Retain the knee's bend plane when pointing the toe around a
        // loaded corner. A shortest turn toward the hip alone can swing
        // the knee behind the skater as the ankle passes through neutral.
        target.copy(pivot).addScaledVector(tibia,shin);
        target.addScaledVector(pivotToHip,-target.dot(pivotToHip)).normalize();
        target.multiplyScalar(Math.sqrt(1-cos*cos)).addScaledVector(pivotToHip,cos);
        turn.setFromUnitVectors(arm,target);
      } else {
        target.copy(pivotToHip).addScaledVector(arm,-arm.dot(pivotToHip)).normalize();
        target.multiplyScalar(Math.sqrt(1-cos*cos)).addScaledVector(arm,cos);
        turn.setFromUnitVectors(target,pivotToHip);
      }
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
    return limitedAnkle;
  }
  function bendPlane(sign,position,d,hipY,fold,load,sweep,thrust) {
    const tuck=clamp((.86-hipY+position.y)/.5,0,1);
    const opening=fold ? fold*(.12+ease((d-.45)/.34)) : 0;
    const splay=sign*(.35*tuck-.16+opening);
    delta.set(facing.x+splay*facing.z,.35*fold,facing.z-splay*facing.x);
    pole.set(sign*.21,1-.65*fold,.47).addScaledVector(delta.applyQuaternion(inverse),1.55);
    // Lead the flick with the knee, then let the toe or heel pass it.
    if (kick && sign*hand!==end) {
      if (load) pole.lerp(delta.set(0,.72,hand*2).applyQuaternion(inverse),load);
      if (sweep) pole.lerp(delta.set(-end*2,1.788,hand*.32).applyQuaternion(inverse),sweep);
    }
    if (thrust && sign*hand!==end) pole.lerp(delta.set(end*.4,.4,hand).applyQuaternion(inverse),.4*thrust);
  }
  function constrain(leg,foot,i,anchor,pointToe) {
    return solve(leg,foot,i,anchor,0,0,0,0,pointToe,true,trick>=4 && !anchor.lengthSq());
  }
  function posture(body,feet,anchors,f,time,pointToe) {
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
    const guide=end*hand<0 ? l : r;
    const thrust=trick===3 ? ease((-end*(guide.x-body.center.x)-.24)/.21) : 0;
    const yaw=stance*(1-ease((t+120)/110))-end*hand*.14*sweep+
      follow*((bone ? .80 : .24)*Math.atan(ahead/.32)-.14*stagger);
    facing.set(hand*Math.sin(yaw),0,hand*Math.cos(yaw));
    let tilt=0;
    if (end && t>-115 && t<265) {
      const drive=ease((t+115)/105)*(1-ease((t-(bone ? 66 : 90))/175));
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
      // Rotate the rigid pelvis about its center; never lengthen a leg
      // or translate the integrated rider COM to close a reach error.
      tilt=-end*hand*.59*Math.exp(-(((t-58)/36)**2));
    }
    // A low landing squat alone must not trigger the extension.
    let fold=0;
    if (bone) {
      // Keep the knee tucked out over the rear shoe until the pull back.
      if (catchTime!==null) returning=ease((time-catchTime-10)/40);
      const rearHeight=body.center.y-(end*hand>0 ? l.y : r.y);
      const reach=-end*hand*ahead;
      fold=follow*ease(reach/.08)*ease((.89-rearHeight)/.30);
      const stretch=follow*ease((reach-.045)/.13)*ease((.94-rearHeight)/.39);
      // Sit toward the raised kick rather than dropping that hip. The
      // rolled shoe lifts the rear ankle; leave room for the folded knee
      // so the outside forefoot can stay on the grip throughout the pull.
      body.pelvis.x+=end*.104*stretch;
      body.pelvis.y+=(.060+.038*ease((.68-body.center.y+f.y)/.10))*stretch;
    }
    if (trick>=4 && catchTime!==null) {
      // Give the trailing knee room while the guide takes pressure.
      // The grip and joint limits determine the actual knee bends.
      const t=time-catchTime;
      const unwind=1-ease((t-35)/175);
      const tuck=ease((t+105)/105)*unwind;
      fold=.22*tuck;
      tilt-=end*hand*.45*tuck;
      body.pelvis.x+=end*.14*tuck;
      body.pelvis.y-=.028*tuck;
      // Sit back before the incoming truck passes under the tucked
      // heel, preserving knee travel as the feet close on their grips.
      body.pelvis.z+=hand*(.03*fold-.44*shoe*ease((t+150)/85)*unwind);
    }
    // Seed the whole scoop with a bent knee. Hike the opposite hip
    // as the guide rides up the kick, then fold under the rider.
    const dt=time-strike;
    const press=trick>=4 && strike>0 ? ease(1+dt/150)*(1-ease(dt/155)) : 0;
    if (press) {
      const start=snap+overlap-2;
      const v=(transfer(time-start)-transfer(dt-3))/(strike+3-start);
      tilt+=press*(end*hand*(.93-1.50*v)-tilt);
    }
    setHipAxis(tilt);
    if (press) {
      const foot=feet[pop];
      target.copy(ankleOffset).applyQuaternion(foot.quaternion).add(foot.position);
      target.x-=end*.23;
      target.y+=.65;
      target.z-=hand*.245;
      target.addScaledVector(hipAxis,pop ? 1 : -1);
      body.pelvis.lerp(target,press);
    }
    body.pelvis.x-=end*.14*sweep;
    body.pelvis.y-=.10*fold+.083*sweep;

    if (trick===1 || !end) {
      // As both feet reach down together, retain a heelward hip offset
      // proportional to the reach. Blend back into the squat under load.
      const height=f.riderY-soleHeight;
      const extension=(end ? follow : 1)*ease((height-.70)/.18);
      const back=.09+.25*height;
      body.pelvis.z+=extension*(body.center.z-hand*back-body.pelvis.z);
    }
    if (trick===3 && catchTime!==null) {
      // Sit back over the catching heel so the ankle can follow the
      // rising rail without peeling the sole off the pressure point.
      const t=time-catchTime;
      body.pelvis.z-=hand*.045*ease((t+104)/95)*(1-ease((t-10)/95));
    }
    if (trick>=4 && catchTime!==null) {
      // As the turning truck arrives, a raised toe rail uses up ankle
      // bend. Hinge back over the heels rather than rolling the shoe off
      // its pressure point. Unwind as the deck levels and the legs reach.
      const catchLoad=ease((time-catchTime+130)/135);
      const tuck=1-ease((f.riderY-soleHeight-.48)/.37);
      body.pelvis.z-=hand*.14*catchLoad*tuck*ease((.1+hand*f.roll)/.28);
    }
    if (landing && time>landing.rolling) {
      // Bring the hips over the ankles as the legs extend. Release the
      // trick-specific landing hinge without moving either planted ball.
      const u=ease((time-landing.rolling)/landing.rise);
      body.pelvis.y+=u*(body.center.y-.083-body.pelvis.y);
      body.pelvis.z+=u*(body.center.z-hand*.12-body.pelvis.z);
    }
    const extension=drive ? (dt<0 ? ease(1+dt/(kick ? 132 : 172)) : (1-ease(dt/(kick ? 170 : 191)))**2) : 0;
    for (let j=0;j<2;j++) {
      const i=j ? 1-pop : pop;
      const l=body.legs[i];
      l.hip.copy(body.pelvis);
      const point=i===pop ? 0 : pointToe;
      if (supports[i]) {
        requested.copy(feet[i].quaternion);
        origin.copy(feet[i].position);
      }
      const planted=trick>=4 && catchTime!==null && time>=catchTime;
      const limited=solve(l,feet[i],i,anchors[i],fold,load,sweep,thrust,point,false,planted);
      if (limited && supports[i]?.(feet[i],f,time,requested,origin)) {
        // Rebuild the chain around the corrected contact, not a visual
        // translation of the sole away from the solved ankle.
        l.hip.copy(body.pelvis);
        solve(l,feet[i],i,anchors[i],fold,load,sweep,thrust,point);
      }
      if (i===pop && extension) {
        extendPop(l,feet[i],extension);
        // Pivot the rigid pelvis about the extended hip before solving
        // the other leg. The guide rises with its unloading stroke.
        const start=snap+overlap-2;
        const finish=kick ? 1 : 2;
        const v=(transfer(time-start)-transfer(dt-finish))/(strike+finish-start);
        let hike=drive.from+(drive.to-drive.from)*v*(1+drive.lead*(1-v));
        if (trick===3) hike+=1.23*ease(dt/60);
        setHipAxis(tilt+extension*(end*hand*Math.asin(hike)-tilt));
        body.pelvis.copy(l.hip).addScaledVector(hipAxis,i?1:-1);
      }
    }
  }
  return {posture,constrain};
}

// Uniform links. Close the first moment after the final joint and grip
// projection, never against the initial guesses for the feet.
export function balanceMass(body,feet,shoe) {
  body.upper.copy(body.center);
  for (let i=0;i<2;i++) {
    const l=body.legs[i], {position,quaternion:q}=feet[i];
    if (!body.articulation) {
      l.heel.set(0,.035,-.7*shoe).applyQuaternion(q).add(position);
      l.toe.set(0,.035,.26*shoe).applyQuaternion(q).add(position);
    }
    body.upper.addScaledVector(l.hip,-thighShare/2).addScaledVector(l.knee,-(thighShare+shinShare)/2)
      .addScaledVector(l.ankle,-shinShare/2).addScaledVector(l.heel,-footShare/2).addScaledVector(l.toe,-footShare/2);
  }
  body.upper.divideScalar(upperShare);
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
  const weights=upperPoints();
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
    if (body.articulation) {
      // Independent measurement, not the angular impulse left over
      // after subtracting the legs. Samples own their endpoint data.
      massArms(weights,body.points,body.armFraction);
      upperL.set(0,0,0);
      for (let i=0;i<weights.length;i++) {
        va.subVectors(next.points[i],prev.points[i]);
        upperL.addScaledVector(cross.crossVectors(weights[i],va),mass/dt);
      }
    }
    // Desired spin for the arm planner, not a measurement of the arms.
    upperSpin.set(f.riderLx,f.riderLy,f.riderLz).sub(legL)
      .add(cross.crossVectors(tmp.subVectors(body.upper,body.center),legP));
    tmp.set(f.riderVx,f.riderVy,f.riderVz).multiplyScalar(mass);
    legP.addScaledVector(tmp,1-upperShare);
    upperP.subVectors(tmp,legP);
  };
}
