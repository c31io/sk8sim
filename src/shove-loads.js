// Open-loop pushes fitted for a level catch. Peak snap (N), travel,
// guide down, forward/down ratio, guide offset (mm), guide side, scoop,
// rear down, catch down, catch pressure offset (mm), then catch X and Z.
// A small residual of the scoop and counterpush carries the deck
// sideways; the guide checks lateral speed as it arrests yaw. Impulses
// are in N·s. Smooth ground, regular FS then BS; within each group:
// normal, switch, fakie and nollie.
const pushes=[
  [1595,0.47112593,1.66540375,0.59852555,42.45357776,-0.42405103,0.28189642,0.91062687,4.02107159,-21.01249219,0.06621081,0.15426847],
  [1310,0.25699151,1.42781154,0.72583316,43.21744165,-0.40563712,0.27547655,1.19530171,4.10405631,-20.19809916,-0.09952952,0.1545922],
  [1480,3.36396654,2.28984832,0.32306931,37.59763857,-0.42743677,0.35754485,1.10435178,3.91292037,-23.03614365,0.04630569,0.15012413],
  [1260,3.12061515,2.57698957,0.17883424,-29.19260421,0.28888137,-0.48822992,1.36648967,4.13037139,23.31075853,-0.02282649,0.11432823],
  [1595,0.43162139,1.64819201,0.63074022,-41.81994291,0.41674055,-0.28281519,0.92988321,4.01691294,21.02328337,0.06567567,-0.15361704],
  [1310,0.24260157,1.42212622,0.7402326,-43.37157149,0.41223587,-0.2708172,1.2021364,4.10408298,20.20384692,-0.09766361,-0.15676377],
  [1480,3.43428004,2.26033692,0.35972753,-37.59255177,0.43370242,-0.3482813,1.13824902,3.90475684,23.12379016,0.04921383,-0.15237711],
  [1260,3.18635613,2.55341403,0.20756148,29.00345216,-0.28516407,0.48499956,1.39559281,4.12341969,-23.36946351,-0.02326178,-0.11530894],
];

export function shoveInputs(trick,mode,hand) {
  // Swapping stance and spin direction together leaves the world-space
  // pushes unchanged. Only the guide offset is specified in shoe axes.
  const reverse=(trick===4)!==(hand>0);
  const row=(reverse ? 4 : 0)+mode;
  const [snapForce,travel,guide,forward,mm,side,scoop,rear,front,catchMM,catchX,catchZ]=pushes[row];
  return {snapForce,travel,guide,forward,edge:hand*mm/1000,side,scoop,rear,front,pressure:catchMM/1000,catchX,catchZ};
}
