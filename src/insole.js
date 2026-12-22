// Landing only. Approximate rolling ollie insole readings from The Daily
// Push (Leuchanka, Ewen & Cooper, 2017), relative to impact: ms, front/back N.
const trace = [
  [-100,65,55],[-10,70,60],[60,330,500],[130,650,845],
  [190,770,830],[250,670,765],[330,390,635],[430,125,410],[520,45,290],
];

// Shape-preserving cubic Hermite: flatten at extrema, harmonic slope on
// monotone intervals. No negative loads or spline ringing during flight.
function curve(column) {
  const slopes=trace.map(([t],i)=>{
    if (!i || i===trace.length-1) return 0;
    const prev=trace[i-1], next=trace[i+1], value=trace[i][column];
    const a=(value-prev[column])/(t-prev[0]), b=(next[column]-value)/(next[0]-t);
    return a*b<=0 ? 0 : 2*a*b/(a+b);
  });
  const values=new Float64Array(recovery+1);
  for (let i=1;i<trace.length;i++) {
    const start=trace[i-1][0], dt=trace[i][0]-start;
    const left=trace[i-1][column], right=trace[i][column];
    for (let j=Math.max(0,-start);j<=dt && j+start<=recovery;j++) {
      const u=j/dt;
      values[start+j]=left+(right-left)*smooth(u)+dt*u*(1-u)*((1-u)*slopes[i-1]-u*slopes[i]);
    }
  }
  return values;
}
const smooth = t => t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
export const recovery=460;
const front=curve(1), back=curve(2);

// Remove the in-shoe flight offset. Blend late balance shifts into even
// support and preserve the required stopping impulse above body weight.
export function landingLoads(weight,impact,pop) {
  const loads=[new Float64Array(recovery*2),new Float64Array(recovery*2)];
  let area=0, support=0;
  for (let i=0;i<recovery*2;i++) {
    const t=i*.5+.25, k=Math.floor(t), u=t%1;
    const f=front[k]+u*(front[k+1]-front[k]);
    const b=back[k]+u*(back[k+1]-back[k]);
    const blend=smooth((recovery-t)/120);
    const baseline=weight*smooth(t/95);
    const shape=((f+b)*smooth(t/40)-baseline)*blend;
    loads[pop][i]=.5+(b/(f+b)-.5)*blend;
    loads[1-pop][i]=shape;
    area+=shape;
    support+=baseline;
  }
  const scale=(impact*2000+weight*recovery*2-support)/area;
  for (let i=0;i<recovery*2;i++) {
    const total=weight*smooth((i*.5+.25)/95)+loads[1-pop][i]*scale;
    loads[pop][i]*=total;
    loads[1-pop][i]=total-loads[pop][i];
  }
  return loads;
}
