// One two-foot drive, then a crossfade to the popping foot. All times in ms.
export const snap=280, overlap=20, popWidth=46;
const crest=110, shoulder=.6;
const ease=u=>u*u*(3-2*u);

// The mean of a smoothstep ramp is the mean of its endpoints. Count the
// snap once in the rider's impulse budget, not on top of a full jump.
export function takeoff(weight,impulse,share,pop,peak,shove,high,classic) {
  const duration=snap+(pop<0 ? overlap : popWidth);
  // For a shove, fade the last fraction of toe pressure more slowly.
  // It overlaps the rebound without extending full body support.
  const follow=shove ? 20 : 0, fraction=.08;
  const area=crest/2+(snap-crest)*(1+shoulder)/2+overlap*shoulder/2;
  const extra=(1000*impulse+weight*(duration-snap-overlap/2)-peak*(popWidth+fraction*follow)/2)/area;
  // Keep a flexed knee at the strike. Spread the high classic's larger
  // impulse over nearly the whole drive instead of a narrow late burst.
  const delayed=!high || classic;
  const start=high ? 20 : 100, stop=high ? snap : 230;
  let removed=0;
  const left=new Float64Array(2*(duration+follow)), right=new Float64Array(left.length);
  for (let i=0;i<left.length;i++) {
    const t=i*.5+.25;
    const push=t<crest ? ease(t/crest) : t<snap ? 1-(1-shoulder)*ease((t-crest)/(snap-crest)) : shoulder;
    const blend=t<snap ? 0 : t<snap+overlap ? ease((t-snap)/overlap) : 1;
    let drive=(weight+extra*push)*(1-blend);
    if (delayed && t<stop) {
      const ramp=ease(Math.max(0,(t-start)/(stop-start)));
      removed+=push*(1-ramp);
      drive=weight+extra*push*ramp;
    }
    let kick=blend;
    if (t>=snap+overlap) {
      const release=popWidth-overlap;
      kick=ease(Math.max(0,duration-t)/release);
      if (shove) kick+=fraction*(ease((duration+follow-t)/(release+follow))-kick);
    }
    kick*=peak;
    left[i]=drive*share+(pop===0 ? kick : 0);
    right[i]=drive*(1-share)+(pop===1 ? kick : 0);
  }
  // The sum of sin² on a full cycle of half-ms midpoints is N/2.
  if (delayed) for (let i=2*start;i<2*stop;i++) {
    const u=(i*.5+.25-start)/(stop-start);
    const load=extra*removed/(stop-start)*Math.sin(Math.PI*u)**2;
    left[i]+=share*load;
    right[i]+=(1-share)*load;
  }
  return [left,right];
}
