// Open-loop reference inputs for regular, nose-first riding on smooth ground.
// Snap force in N, delay in ms, offsets in m, forward/down ratio unitless,
// all other loads in N·s. These are fitted commands, not contact measurements.
const reference=[
  {travel:.2},
  { // Boned ollie
    snapForce:1038, travel:-1.023741957793, guide:3.842948377877, forward:.813833167362,
    edge:-.000982831124106, side:.147765992502, rear:3.102494128344, front:2.078669153917,
    rearSide:-.356404293588, frontSide:-.154384675924, pull:3.841791362113, delay:360,
    rearZ:.002157516839648, frontZ:.001833396407484, checkAlong:-.400530905947,
    press:1.009430068198, push:1.240456428401, pressZ:-.001058756931697, pressSide:.025200897899
  },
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
  { // FS pop shove-it
    snapForce:992.286922725154, travel:-5.343804720903, guide:1.307734916797, forward:5.343809535697,
    edge:.025161185528997, side:-2.344689412623, scoop:.475892475096, rear:.565296855102,
    check:2.979466877094, push:.180524095098, sweep:2.231824447295, checkZ:-.028458569093844,
    front:5.40234328, back:6.643503453, frontX:-2.295898917, backX:2.147943258,
    frontZ:2.40184623, backZ:-2.716409784, frontPressure:.019979550708, backPressure:-.021093362751
  },
  { // BS pop shove-it
    snapForce:992.809728395516, travel:-5.316633745319, guide:1.311222363535, forward:5.34842444507,
    edge:-.025105577084093, side:2.351152096206, scoop:-.470951071149, rear:.580761662478,
    check:2.958808295832, push:.125908540826, sweep:-2.21904575353, checkZ:.027976997175311,
    front:5.402383859, back:6.496133, frontX:-2.321757842, backX:2.110082662,
    frontZ:-2.376770828, backZ:2.648197132, frontPressure:-.020203240364, backPressure:.021583028985
  }
];

export function inputs(trick) {
  return reference[trick];
}
