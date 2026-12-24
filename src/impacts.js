// CC0 recordings, EQ and short room reverb baked into the shared WAVs:
// mbezzola (impacts, mid channel) https://freesound.org/s/105077/
// Lanterr (rolling, crossfaded loop) https://freesound.org/s/688733/
export function boardTrack(model) {
  const hits=[],rolls=[],frame={};
  if (model.end && model.strike>=0) hits.push({sound:'pop',time:model.strike});
  if (model.airborne && model.landing) hits.push({sound:'land',time:model.land});

  // A tail strike isn't wheel contact. Follow the truck loads instead of
  // the rider's flight, bridging brief wheel rebounds at touchdown.
  let span;
  for (let t=0;t<=model.finish;t++) {
    model.at(t,frame);
    if (!(frame.noseLoad>0 || frame.tailLoad>0)) continue;
    if (!span || t-span.end>12) {
      span={start:t,end:t+1};
      rolls.push(span);
    } else span.end=t+1;
  }
  // On a hippie jump the wheels support just the deck between release
  // and replant. Keep the loop running under the quieter, unloaded board.
  const unloaded=!model.end ? {
    start:model.release,end:model.landing ? model.land : model.finish+1,gain:.25
  } : null;
  return {hits,rolls,unloaded};
}
