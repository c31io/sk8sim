// One two-foot drive, then a crossfade to the popping foot. All times in ms.
export const snap=280, overlap=20, popWidth=46;
const crest=110, shoulder=.6;
const ease=u=>u*u*(3-2*u);

// The mean of a smoothstep ramp is the mean of its endpoints. Count the
// snap once in the rider's impulse budget, not on top of a full jump.
export function takeoff(weight,impulse,share,pop,peak) {
  const duration=snap+(pop<0 ? overlap : popWidth);
  const area=crest/2+(snap-crest)*(1+shoulder)/2+overlap*shoulder/2;
  const extra=(1000*impulse+weight*(duration-snap-overlap/2)-peak*popWidth/2)/area;
  const left=new Float64Array(2*duration), right=new Float64Array(2*duration);
  for (let i=0;i<left.length;i++) {
    const t=i*.5+.25;
    const push=t<crest ? ease(t/crest) : t<snap ? 1-(1-shoulder)*ease((t-crest)/(snap-crest)) : shoulder;
    const blend=t<snap ? 0 : t<snap+overlap ? ease((t-snap)/overlap) : 1;
    const drive=(weight+extra*push)*(1-blend);
    const kick=peak*(t<snap+overlap ? blend : ease((duration-t)/(popWidth-overlap)));
    left[i]=drive*share+(pop===0 ? kick : 0);
    right[i]=drive*(1-share)+(pop===1 ? kick : 0);
  }
  return [left,right];
}
