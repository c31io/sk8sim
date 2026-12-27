// One two-foot drive, then a crossfade to the popping foot. All times in ms.
export const snap=280, overlap=20, popWidth=46;
const ease=u=>u*u*(3-2*u);

// Normalize each foot separately: the share slider apportions impulse,
// not instantaneous pressure. The zero-slope rise u^p(1+p−pu) has
// mean 2/(p+2); the release and transfer use ordinary smoothstep.
function drive(crest,shoulder,p=2) {
  const area=(4*crest/(p+2)+(snap-crest)*(1+shoulder)+overlap*shoulder)/2;
  return t=>{
    if (t<crest) {
      const u=t/crest;
      return u**p*(1+p*(1-u))/area;
    }
    if (t<snap) return (1-(1-shoulder)*ease((t-crest)/(snap-crest)))/area;
    return shoulder/area;
  };
}
// The guide starts faster and recedes as the rear foot reaches full load.
const jumpGuide=drive(100,.78), jumpRear=drive(170,1);
const popGuide=drive(160,.84,3), ollie=drive(237,1,4), flip=drive(253,1,4), shove=drive(264,1,5.13);

// Hold the snap through early extension, then roll off the toe. This
// pulse has zero slope at each end and mean 5/7 over the release.
function unload(u) {
  return u>=1 ? 0 : 1-u**5*(6-5*u);
}

export function takeoff(weight,impulse,share,lead,peak,trick,support,rollOff=0,leg=false) {
  const transfer=snap+overlap, release=popWidth-overlap;
  const duration=trick ? snap+popWidth : transfer;
  // A shove retains a small fraction of toe pressure into the rebound.
  const follow=trick>=4 ? 20 : 0, fraction=.08;
  const snapArea=overlap/2+(release+fraction*follow+(1-fraction)*rollOff)*5/7;
  const extra=1000*impulse+weight*(duration-snap-overlap/2)-peak*snapArea;
  const guide=trick ? popGuide : jumpGuide;
  const rear=!trick ? jumpRear : trick===1 ? ollie : trick>=4 ? shove : flip;
  // Reserve the reference snap's share of the jump for the joint motors.
  // Only the double-support part remains in the sampled drive.
  const front=new Float64Array(2*(leg ? transfer : duration+follow)), back=new Float64Array(front.length);
  const frontShare=lead ? 1-share : share;
  // Unload the standing bias as active extension builds. Account for
  // its exact midpoint-sampled area in the impulse split below.
  const preload=weight*((lead ? 1-support : support)-.5);
  const engage=trick ? snap : 80;
  for (let i=0;i<2*transfer;i++) {
    const t=i*.5+.25, blend=t<snap ? 0 : ease((t-snap)/overlap);
    const a=guide(t), b=rear(t);
    const staticLoad=t<engage ? preload*(1-ease(t/engage)) : 0;
    front[i]=(weight+extra*a)*.5*(1-blend)+staticLoad;
    back[i]=(weight+extra*b)*.5*(1-blend)+(leg ? 0 : peak*blend)-staticLoad;
    // Bring the two drives closer in time for the straight ollie.
    // The profiles have equal areas: neither lift nor share changes.
    if (trick===1) {
      const change=.2*extra*(a-b)*.5*(1-blend);
      front[i]-=change;
      back[i]+=change;
    }
  }
  for (let i=2*transfer;i<back.length;i++) {
    const t=i*.5+.25-transfer;
    let kick=unload(t/(release+rollOff));
    if (follow) kick+=fraction*(unload(t/(release+follow))-kick);
    back[i]=peak*kick;
  }
  // Redistribute the shared impulse while BOTH shoes bear load. No
  // change to total lift, snap, or the single-support part of the push.
  const bias=frontShare-.5-preload*engage*.5/(weight*(snap+overlap/2)+extra);
  if (bias) {
    // The scoop has a later crest. Putting the entire correction on
    // the guide early would wind up the torso before the pop.
    const power=trick===1 ? 4.5 : trick>=4 ? 10 : 3;
    const count=2*snap;
    let remaining=2*bias*(weight*(snap+overlap/2)+extra);
    // If a shoe unloads at an extreme slider setting, move the
    // unassigned impulse to samples that still have both contacts.
    const source=bias>0 ? back : front;
    while (Math.abs(remaining)>1e-7) {
      let area=0;
      for (let j=0;j<count;j++) if (source[j]) {
        const u=(j+.5)/count;
        area+=(front[j]+back[j])*u**power*(1-u)**2;
      }
      if (!area) break;
      const impulse=remaining;
      remaining=0;
      for (let j=0;j<count;j++) if (source[j]) {
        const u=(j+.5)/count;
        const transfer=impulse*(front[j]+back[j])*u**power*(1-u)**2/area;
        const move=Math.min(back[j],Math.max(-front[j],transfer));
        front[j]+=move;
        back[j]-=move;
        remaining+=transfer-move;
      }
    }
  }
  // The rear limb takes the whole load at handover, including during
  // the last part of double support. Do not add a sampled rear push.
  if (leg) back.fill(0,2*snap);
  return lead ? [back,front] : [front,back];
}
