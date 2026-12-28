// Common two-shoe extension. Transfer changes the motor command, not
// the contact state. The native solve returns each actual separation.
export const snap=280;
export const driveRange={min:500,max:950};

export function takeoff(pulses,settings,commands) {
  const {drive,share}=settings;
  const {crest,split,burst,brake,sustain,shear}=commands;
  const pop=settings.feet.some(f=>f.pop);
  for (const p of pulses) {
    const {foot}=p, {hip,knee,ankle}=settings.motors[foot];
    const preload=-p.force[1], transfer=crest*(foot ? 1-split : split);
    const bias=(foot ? 1-share : share)*drive-.5*(preload+transfer);
    const fire=settings.feet[foot].pop ? burst*settings.popScale : 0;
    const along=pop ? (foot ? shear*settings.popScale : 0) : shear;
    p.actuator=[preload,transfer,bias,fire,fire ? sustain : brake,along*settings.travelScale,
      Math.min(settings.kneeTorque,180),Math.min(settings.ankleTorque,90),hip,knee,ankle];
    p.width=0;
    p.force[1]=0;
    p.flat=false;
  }
}

export function measureDrive(config,run,articulate) {
  const {legs}=run;
  const front=legs[5] || run.duration, rear=legs[20] || run.duration;
  const off=Math.max(front,rear);
  // Frame t averages the impulses at t−0.5 and t. The first completely
  // unloaded frame follows separation even when it lands on an integer.
  config.overlap=Math.max(0,Math.floor(config.end ? front : off)+1-snap);
  config.popWidth=config.end ? Math.max(0,rear-snap) : config.overlap;
  config.jumpImpulse=legs[11]+legs[26]-.001*off*config.riderMass*9.81;
  config.travel=legs[10]+legs[25];
  if (articulate) {
    config.motors=[0,15].map(i=>({off:legs[i+5] || null,hip:legs[i+6],knee:legs[i+7],ankle:legs[i+8],
      rate:legs[i+9],travel:legs[i+10],impulse:legs[i+11]}));
  }
}
