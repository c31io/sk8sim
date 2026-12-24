// Mid channel, trimmed and leveled from mbezzola's Skateboard_Pop_Shove-It.wav
// (CC0, https://freesound.org/people/mbezzola/sounds/105077/).
export function impacts(model) {
  const events=[];
  if (model.end && model.strike>=0) events.push({sound:'pop',time:model.strike});
  // The sound is wheel impact, not the rider's feet returning to the deck.
  if (model.airborne && model.landing) events.push({sound:'land',time:model.land});
  return events;
}
