// Approximate readings from the rolling ollie plot reproduced by The Daily
// Push (Leuchanka, Ewen & Cooper, 2017). Time in ms, front and back in N.
// These are landmarks read off the figure, not the 50 Hz sensor samples.
const trace = [
  [0,285,335],[140,360,305],[280,445,295],[400,560,40],[480,635,130],
  [550,605,260],[600,510,290],[700,245,240],[840,45,230],[920,230,290],
  [1040,580,500],[1110,665,560],[1200,635,620],[1310,590,585],[1370,590,610],
  [1430,420,700],[1480,150,740],[1530,15,600],[1580,0,260],[1630,0,20],
  [1740,0,55],[1820,65,55],[1910,70,60],[1980,330,500],[2050,650,845],
  [2110,770,830],[2170,670,765],[2250,390,635],[2350,125,410],[2440,45,290],
  [2570,235,495],[2650,300,445],[2730,480,235],[2810,605,10],[2920,680,0],
  [3020,610,30],[3140,490,70],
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
  const values=new Float64Array(trace.at(-1)[0]+1);
  for (let i=1;i<trace.length;i++) {
    const start=trace[i-1][0], dt=trace[i][0]-start;
    const left=trace[i-1][column], right=trace[i][column];
    for (let j=0;j<=dt;j++) {
      const u=j/dt;
      values[start+j]=left+(right-left)*smooth(u)+dt*u*(1-u)*((1-u)*slopes[i-1]-u*slopes[i]);
    }
  }
  return values;
}
const smooth = t => t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
export const front=curve(1), back=curve(2);
export const transfer=1400;
export const snapWidth=46;
export const recovery=460;

// Convert insole timing to applied loads, not a direct sensor replay. Keep
// the center of pressure inside the trucks while crouching on the kicks.
// Normalize only the two-leg drive so the prescribed jump impulse survives.
export function takeoff(weight,impulse,share,pop,peak) {
  const duration=transfer+snapWidth;
  const loads=[new Float64Array(2*duration),new Float64Array(2*duration)];
  const rearShare=pop ? 1-share : share;
  let area=0, drive=0;
  for (let i=0;i<loads[0].length;i++) {
    const t=i*.5+.25, j=Math.min(transfer,Math.floor(t));
    const u=Math.min(t,transfer)-j, f=front[j]+u*(front[j+1]-front[j]), b=back[j]+u*(back[j+1]-back[j]);
    const release=t<transfer ? 1 : 1-smooth((t-transfer)/20);
    const bias=b/(f+b)-.5;
    const rear=.5+(bias<0 ? bias : bias/Math.hypot(1,bias/.095));
    const fraction=rear*rearShare/(rear*rearShare+(1-rear)*(1-rearShare));
    const total=(f+b)*release;
    const ramp=smooth((t-920)/160)*release;
    loads[pop][i]=total*fraction;
    loads[1-pop][i]=total*(1-fraction);
    area+=total;
    drive+=ramp;
  }
  const correction=((impulse+weight*transfer/1000)*2000-area)/drive;
  for (let i=0;i<loads[0].length;i++) {
    const t=i*.5+.25;
    if (t>920) {
      const ramp=smooth((t-920)/160)*(t<transfer ? 1 : 1-smooth((t-transfer)/20));
      const a=loads[0][i], b=loads[1][i];
      if (a+b>0) {
        const gain=1+correction*ramp/(a+b);
        loads[0][i]*=gain;
        loads[1][i]*=gain;
      }
    }
    if (t>=transfer) loads[pop][i]+=peak*smooth(t<transfer+20 ? (t-transfer)/20 : (duration-t)/(snapWidth-20));
  }
  return loads;
}

// Remove the in-shoe flight offset. Blend late balance shifts into even
// support and preserve the required stopping impulse above body weight.
export function landingLoads(weight,impact,pop) {
  const loads=[new Float64Array(recovery*2),new Float64Array(recovery*2)];
  let area=0, support=0;
  for (let i=0;i<recovery*2;i++) {
    const t=i*.5+.25, k=1920+Math.floor(t), u=t%1;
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
