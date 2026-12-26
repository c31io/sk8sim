// Takeoff and contact geometry for regular, nose-first riding on smooth ground.
// Airborne impulses only initialize the coupled shooting solve. Snap in N,
// offsets in m, forward/down ratio unitless, other loads in N·s.
// Start the pressure search from rideable trajectories. A mirrored
// scoop is not a mirrored catch with velocity-dependent rear friction.
const shove={snapForce:992.286922725154,rollOff:0,travel:-5.95,pocket:.338174946520,slide:.062631149187};

const reference=[
  {travel:.2},
  {snapForce:1038,travel:-1.024},
  { // Kickflip
    snapForce:1025.679516266802, travel:-1.17680664337, guide:3.040725728188, forward:.752948196561,
    edge:-.05336687422679, side:-.035849477648, rear:1.7665508544, front:1.2046322371,
    rearSide:.4949128277, frontSide:-.418854375, rearZ:.070, frontZ:.070
  },
  { // Heelflip
    snapForce:994.744130066403, travel:-2.975163740563, guide:1.811058169185123, forward:2.162579733248013,
    edge:.04642309730193, side:.359797339505497, rear:1.959714410737884, front:.818154270727672,
    rearSide:-.287136187239486, frontSide:.236303027511201, balance:.009774564363635, rearZ:-.085, frontZ:-.085
  },
  { ...shove, guide:1.239419463934222, forward:6.454634797008946, edge:.022777758000502,
    side:-2.422859294999642, rear:3.770409095951230, push:-.586714530555640,
    scoop:2.796321216054956, scoopZ:-.026971025006948, front:3.608906758068291,
    back:4.013901596655951, frontX:.773156994736089, frontZ:2.639450777710300,
    frontPressure:.016593984144063, backPressure:-.017378703638472 },
  { ...shove, guide:1.242378256100795, forward:6.439262729136941, edge:-.022800207435126,
    side:2.421470032093606, rear:3.773555556671393, push:-.564178263540116,
    scoop:-2.781661976572611, scoopZ:.026898974629898, front:3.622071298145328,
    back:3.980205506504418, frontX:.738731979414206, frontZ:-2.633694073725418,
    frontPressure:-.021414303498913, backPressure:.021881874584439 }
];

export function inputs(trick) {
  return reference[trick];
}
