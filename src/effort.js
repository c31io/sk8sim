// The film can cut at the end of absorption. Keep its graph, cursor and
// energy accounting on the same clock as the interactive recording.
export function effortProfile(model,finish=model.finish) {
  const {snap,overlap,land}=model;
  const strike=Math.round(model.strike);
  const onset=model.pulses.find(p=>p.onset!==undefined)?.onset;
  const takeoff=Math.min(land,!model.end ? model.release : strike>=0 ? Math.round(onset??strike) : Math.ceil(snap+model.popWidth));
  // A joint stop can cut absorption short. Only use the plan to locate
  // the boundary; never include expenditure past the stop.
  const landing=model.landing ?? model.requested?.landing;
  const rolling=finish>land ? Math.min(finish,landing.rolling) : land;
  const stroke=model.trick===1 ? 'Lift' : model.trick>=4 ? 'Shove' : 'Flick';
  const recovery=model.trick===1 ? 'Return' : 'Catch';
  const caught=model.catchTime===null ? land : Math.min(land,Math.round(model.catchTime));
  const transfer=model.end ? Math.max(0,Math.min(overlap,takeoff-snap)) : 0;
  const phases=[],{energy}=model.joints;
  function phase(name,start,end,part=false) {
    const left=energy(end,0)-energy(start,0), right=energy(end,1)-energy(start,1);
    phases.push({name,start,end,part,left,right});
  }
  phase('Takeoff',0,takeoff);
  if (transfer) {
    phase('Jump',0,snap,true);
    phase('Transfer',snap,snap+transfer,true);
    if (takeoff>snap+transfer) phase('Pop',snap+transfer,takeoff,true);
  }
  let airborne=takeoff;
  if (strike>=0 && strike<caught) {
    for (const p of model.pulses) if (p.strike) {
      airborne=Math.max(airborne,Math.min(caught,Math.round(model.strike+p.start+p.width)));
    }
    if (airborne>takeoff) phase(stroke,takeoff,airborne);
  }
  if (caught>airborne) phase('Flight',airborne,caught);
  if (caught<land) phase(recovery,caught,land);
  if (rolling>land) phase('Landing',land,rolling);
  if (finish>rolling) phase('Roll away',rolling,finish);

  // Preserve every change in either shoe's load. A run of identical
  // samples needs just its endpoints, including at the end of roll-away.
  const values=new Float64Array((finish+1)*3), sample={};
  let low=0, high=0, count=0, flat=false;
  for (let t=0;t<=finish;t++) {
    model.at(t,sample);
    const a=sample.left, b=sample.right;
    const same=count>0 && a===values[count-2] && b===values[count-1];
    if (flat && same) count-=3;
    values[count++]=t;
    values[count++]=a;
    values[count++]=b;
    flat=same;
    low=Math.min(low,a,b,a+b);
    high=Math.max(high,a,b,a+b);
  }

  // Budget plot width in equivalent milliseconds. Keep the transfer,
  // pop and airborne pushes at full scale, without retiming playback.
  const compressed=[];
  let span=Math.max(1,finish);
  function compress(start,end,width) {
    const saved=end-start-width;
    if (saved<=0) return;
    compressed.push({start,end,saved});
    span-=saved;
  }
  compress(0,Math.min(snap,finish),48);
  for (let i=3;i<count;i+=3) {
    const start=Math.max(snap,values[i-3]), end=Math.min(land,values[i]);
    if (end-start>40) compress(start,end,18);
  }
  compress(land,rolling,34);
  compress(rolling,finish,16);
  function progress(t) {
    let visual=t;
    for (const {start,end,saved} of compressed) {
      if (t<=start) break;
      visual-=saved*Math.min(1,(t-start)/(end-start));
    }
    return visual/span;
  }
  const unit=high-low>100 ? 25 : high-low>10 ? 5 : .5;
  const step=unit*Math.max(1,Math.ceil((high-low)/(4*unit)));
  const min=Math.floor(low/step)*step, max=Math.max(min+step,Math.ceil(high/step)*step);
  return {phases,transfer,takeoff,strike,stroke,caught,recovery,rolling,values:values.subarray(0,count),
    compressed,progress,min,max,step};
}
