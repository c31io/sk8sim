// Takeoff and contact geometry for regular, nose-first riding on smooth ground.
// Airborne impulses only initialize the coupled shooting solve. Snap in N,
// offsets in m, forward/down ratio unitless, other loads in N·s.
// Mirror only the starting guess. Each direction gets its own joint
// loads, airborne fit and velocity-dependent rear contact.
function shove(sign) {
  return {
    snapForce:992.286922725154, travel:-5.95, guide:.797264029090, forward:10.441049116949,
    pocket:.338174946520, edge:sign*.024066045910, side:-sign*2.443890002472,
    rear:4.019198157398, push:-.722072050092, scoop:sign*2.897876187375,
    slide:.062631149187, scoopZ:-sign*.023963132936,
    front:3.832095159422, back:4.145411444167, frontX:.684510442794, frontZ:sign*2.453021147187,
    frontPressure:sign*.022723410004, backPressure:-sign*.024
  };
}

const reference=[
  {travel:.2},
  {snapForce:1038,travel:-1.024},
  { // Kickflip
    snapForce:1025.679516266802, travel:-1.17680664337, guide:3.040725728188, forward:.752948196561,
    edge:-.05336687422679, side:-.035849477648, rear:1.7665508544, front:1.2046322371,
    rearSide:.4949128277, frontSide:-.418854375, rearZ:.070, frontZ:.070
  },
  { // Heelflip
    snapForce:994.744130066403, travel:-2.975163740563, guide:1.789129284599, forward:2.190980138412,
    edge:.04642309730193, side:.313432259191, rear:1.964206573333, front:.812684020007,
    rearSide:-.277908000375, frontSide:.136728039223, balance:.009774564363635, rearZ:-.085, frontZ:-.085
  },
  shove(1), shove(-1)
];

export function inputs(trick) {
  return reference[trick];
}
