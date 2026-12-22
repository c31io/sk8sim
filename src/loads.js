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
  [2.83336,-5.1843,.35164,3.97928,-.18580,-.81436,7.01442],
  [2.40856,-7.3188,.40730,3.60417,-.07263,-.81596,6.77366],
  [2.97567,-4.9025,.33528,3.78642,-.15915,-.72862,6.56681],
  [2.60225,-2.8212,.15777,3.47814,-.19950,-.52817,5.84574],
  [3.20933,-10.776,.70294,4.47243,-.17485,-1.06300,7.78520],
  [2.77257,-9.4304,.50251,3.94038,-.02901,-1.00368,7.41909],
  [3.27249,-3.5099,.46462,3.84236,-.08934,-.87662,6.73246],
  [2.98350,-3.7099,.38738,3.68717,-.11762,-.72200,6.06821],
  [3.18063,-.28394,.06812,4.38475,-.40698,-.65725,6.60356],
  [3.16410,-3.1553,.05130,4.32462,-.40939,-.55724,6.37594],
  [3.24635,-3.1759,.06356,3.88997,-.33398,-.54559,6.56466],
  [2.97660,-5.9708,.38134,3.68622,-.10581,-.73715,6.48705],
  [2.83366,-4.4854,.30743,3.97803,-.22151,-.76497,6.93798],
  [2.40203,-3.5108,.19790,3.59581,-.23283,-.60355,6.49284],
  [2.99256,-5.1433,.37255,3.76378,-.12741,-.75783,6.56971],
  [2.59880,-5.1377,.32425,3.47918,-.12535,-.64454,6.12274],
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
    return {snapForce:[765,650,760,650,790,650,790,630][row],guide,edge:mm/1000,side:hand*side,sweep:0,forward:.65,
      delay:fit===9 ? 140 : [170,195,180,200,150,170,180,180][row],rear,front:1.45,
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
