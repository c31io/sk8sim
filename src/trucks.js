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

// First 5 N·m/rad step without bite in the two-foot rail landing replay
// (scripts/physics.js). Keep the reference fixed across user experiments.
export const stockStiffness=80;
