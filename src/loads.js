// Example shoe commands fitted offline by varying applied loads and measuring
// the resulting first contact. These are not empirical force-plate data.
// Each row: [pop peak N, guide N·s, guide contact across deck mm,
//            guide lateral N·s, pop lateral N·s]. Signed in popping-end frame.
// Groups are smooth then rough; order within each: regular, switch, fakie, nollie.
const loads = [
  [], // No snap or guide pulse in a hippie jump.
  [ // Ollie
    [620,3.05,0,0,0], [535,2.918,0,0,0], [620,3.343,-.011,0,0], [535,2.9,0,0,0],
    [620,4.223,.013,.04,0], [535,2.786,-.562,-.041,0], [620,3.967,-1.9,.049,0], [565,3.15,.671,-.085,0],
  ],
  null, null, // Flips use the airborne contact schedules below.
  [ // FS pop shove-it
    [650,1.172,70.001,.172,-9.531511], [575,1.159,83.63,-.165,8.952395], [620,1.161,-9.37,-1.021,-6.607248], [500,1.15,1.52,-1.234,-7.880944],
    [620,1.15,57.107,.176,-7.676202], [565,1.363022,46.615435,.197724,9.443115], [620,1.315,21.533,-.185,-3.531578], [515,1.312,0,-1.485,-8.463431],
  ],
  [ // BS pop shove-it
    [620,1.15,-71.963,-.342,9.597665], [535,1.15,-91.39,.45,-8.563879], [620,1.15,-22.636,.325,5.405226], [535,1.243,-15.302,1.566,7.657547],
    [620,1.419,-44.427,.084,8.324244], [535,1.468,-82.259,1.138,-6.824201], [620,1.435,-16.343,.621,5.007188], [535,1.155,1.226,1.163,7.446701],
  ],
];

// Offline fits to the same rigid body, not target poses. Ordered by stance
// on smooth, rough, mirrored rough, then mirrored smooth for the bone.
// The residual lateral velocity at takeoff affects the return impulse.
// Down impulse, across mm, toe impulse, rear down, rear and front lateral,
// rear pressure mm. Front down at the return is 1.45 N·s. Torques from the
// two opposing kicks arrest pitch while both shoes reverse lateral drift.
const bone = [
  [2.83404,-4.753,.31631,4.02156,-.21477,-.80025,7.064],
  [2.39276,-5.845,.32783,3.60911,-.13926,-.74438,6.768],
  [2.99482,-4.538,.31589,3.80839,-.17233,-.71962,6.559],
  [2.57899,-4.269,.25796,3.50990,-.16692,-.61085,6.160],
  [3.67511,-3.823,.32175,5.02713,-.30514,-1.13745,7.889],
  [2.63354,-5.599,.30379,4.23248,-.22633,-.93381,7.471],
  [3.33999,-5.321,.23232,3.77671,-.18397,-.64222,6.465],
  [2.92638,-4.456,.13339,3.80958,-.25095,-.61014,6.636],
  [3.68576,-4.926,.43056,5.02638,-.28181,-1.15053,8.136],
  [2.63994,-6.697,.43308,4.19569,-.16784,-.98727,7.796],
  [3.34711,-2.982,.42702,3.78104,-.12310,-.74928,6.121],
  [2.94305,-3.518,.42451,3.81483,-.14719,-.79539,6.495],
  [2.83502,-4.235,.28816,4.02134,-.23940,-.76672,7.006],
  [2.39518,-3.760,.22552,3.60646,-.22708,-.62659,6.591],
  [2.99279,-4.998,.35520,3.80878,-.14692,-.75725,6.643],
  [2.57684,-4.819,.29941,3.51017,-.13947,-.65041,6.237],
];
// Guide down (N·s), edge reach (mm), outward impulse (N·s), then the two
// catch impulses (N·s). The back foot meets the rising rail first.
const toe = [
  [2.57416,91.533,.22363,2.43778,.49524], [2.17519,95.891,.19870,2.15401,.43612],
  [2.81619,80.993,.21613,2.37452,.45555], [2.42310,86.975,.20258,2.17877,.42378],
  [3.39332,82.310,.30713,2.90237,.58550], [2.29165,97.515,.25171,2.30064,.45448],
  [3.21759,72.457,.25976,2.39762,.44567], [2.59732,92.352,.29864,2.43789,.50517],
  [3.41099,82.473,.22255,2.91084,.59734], [2.29976,96.852,.16876,2.30487,.47079],
  [3.20328,69.408,.15915,2.38462,.44052], [2.60071,89.547,.16467,2.43000,.48645],
];
const heel = [
  [2.57524,91.587,.22286,2.43692,.49867], [2.17327,95.857,.20019,2.15481,.43249],
  [2.81669,81.019,.21548,2.37419,.45685], [2.42258,86.953,.20333,2.17937,.42145],
  [3.40684,82.619,.22562,2.90866,.60153], [2.28561,96.973,.17058,2.30577,.46538],
  [3.19236,69.744,.15943,2.38191,.44487], [2.62495,88.568,.16747,2.43336,.48495],
  [3.40037,82.185,.30774,2.90358,.58595], [2.29399,97.483,.25060,2.29889,.45818],
  [3.22132,72.442,.25870,2.39834,.44552], [2.62587,91.654,.29035,2.44622,.49363],
];

export function inputs(trick,stance,surface,hand,boned) {
  if (!trick) return null;
  const row=4*surface+stance;
  const fit=surface && hand<0 ? row+4 : row;
  const end=stance%2 ? 1 : -1;
  if (trick===1 && boned) {
    const [guide,mm,side,rear,rearSide,frontSide,rearMM]=bone[hand<0 && !surface ? 12+stance : fit];
    return {snapForce:loads[1][row][0],guide,edge:mm/1000,side:hand*side,sweep:0,forward:.65,
      delay:[170,195,180,200,150,170,180,180][row],rear,front:1.45,
      rearSide:hand*rearSide,frontSide:hand*frontSide,rearZ:hand*rearMM/1000,frontZ:0};
  }
  if (trick===2 || trick===3) {
    const sign=trick===2 ? -1 : 1;
    const [guide,mm,side,rear,front]=(sign<0 ? toe : heel)[fit];
    return {snapForce:end>0 ? 535 : 620,guide,edge:sign*mm/1000,side:sign*hand*side,sweep:0,forward:.48,
      delay:[275,312,285,310,230,292,285,275][row],rear,front,
      rearSide:0,frontSide:0,rearZ:-sign*hand*.092,frontZ:-sign*hand*.092};
  }
  const [snapForce,guide,mm,side,sweep]=loads[trick][row];
  return {snapForce,guide,edge:mm/1000,side:side*hand*end,sweep,forward:0};
}
