// One two-foot drive, then a crossfade to the popping foot. All times in ms.
export const snap=280, overlap=20, popWidth=46;
const ease=u=>u*u*(3-2*u);

// Normalize each foot separately: the share slider apportions impulse,
// not instantaneous pressure. Smoothstep averages half its endpoint sum.
function drive(crest,shoulder) {
  const area=(crest+(snap-crest)*(1+shoulder)+overlap*shoulder)/2;
  return t=>{
    if (t<crest) return ease(t/crest)/area;
    if (t<snap) return (1-(1-shoulder)*ease((t-crest)/(snap-crest)))/area;
    return shoulder/area;
  };
}
// The guide starts faster and recedes as the rear foot reaches full load.
const guide=drive(100,.78), rear=drive(170,1);

// Hold the snap through early extension, then roll off the toe. This
// pulse has zero slope at each end and mean 5/7 over the release.
function unload(u) {
  return u>=1 ? 0 : 1-u**5*(6-5*u);
}

export function takeoff(weight,impulse,share,lead,peak,trick) {
  const transfer=snap+overlap, release=popWidth-overlap;
  const duration=trick ? snap+popWidth : transfer;
  // A shove retains a small fraction of toe pressure into the rebound.
  const follow=trick>=4 ? 20 : 0, fraction=.08;
  const snapArea=overlap/2+(release+fraction*follow)*5/7;
  const extra=1000*impulse+weight*(duration-snap-overlap/2)-peak*snapArea;
  const front=new Float64Array(2*(duration+follow)), back=new Float64Array(front.length);
  const frontShare=lead ? 1-share : share;
  for (let i=0;i<2*transfer;i++) {
    const t=i*.5+.25, blend=t<snap ? 0 : ease((t-snap)/overlap);
    front[i]=(weight+extra*guide(t))*frontShare*(1-blend);
    back[i]=(weight+extra*rear(t))*(1-frontShare)*(1-blend)+peak*blend;
  }
  for (let i=2*transfer;i<back.length;i++) {
    const t=i*.5+.25-transfer;
    let kick=unload(t/release);
    if (follow) kick+=fraction*(unload(t/(release+follow))-kick);
    back[i]=peak*kick;
  }
  return lead ? [back,front] : [front,back];
}
