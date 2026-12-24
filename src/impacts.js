// Mid channel, trimmed and leveled from mbezzola's Skateboard_Pop_Shove-It.wav
// (CC0, https://freesound.org/people/mbezzola/sounds/105077/).
export function impacts(model) {
  const events=[];
  if (model.end && model.strike>=0) events.push({sound:'pop',time:model.strike});
  // A simulation cut short by a joint limit has a finish, not a landing.
  // On a hippie jump the wheels never leave the ground; the shoes return.
  if (model.landing) events.push({sound:'land',time:model.land});
  return events;
}
