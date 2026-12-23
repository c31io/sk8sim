import { height, riderMass } from './anthropometry.js';

// SI units. Steering is opposite at the two ends. Use the full cylindrical
// wheel envelope against the lowest plane of the wood: ignore any extra
// relief from rounded shoulders and concave. The axle is 55 mm below the
// deck center plane; the nearest outer wheel lip is 76 + 15 mm outboard.
export const steering=.45;
export const progression=12;
export const axleInertia=.0015; // kg m², wheels and hanger about the pivot
export const dampingRatio=.8;
export function wheelGap(lean) {
  return .055-.006-.091*Math.sin(Math.abs(lean))-.027*Math.cos(lean);
}

// Proof load: put a truck's entire share of a two-truck landing on ONE
// wheel. Use the jump's takeoff speed as the descent speed in a 160 ms
// half-sine proof pulse. Select the lightest 5 N·m/rad step
// with 1 mm reserve at peak load, not a hard stop on simulated travel.
export const proofLoad=riderMass/2*(9.81+Math.sqrt(2*9.81*height*.15)*Math.PI/(2*.160));
function proofStiffness() {
  let low=0, high=.5;
  for (let i=0;i<24;i++) {
    const lean=(low+high)/2;
    if (wheelGap(lean)>.001) low=lean;
    else high=lean;
  }
  const moment=proofLoad*.076*Math.cos(low);
  return 5*Math.ceil(moment/(low*(1+progression*low*low))/5);
}
export const stockStiffness=proofStiffness();
