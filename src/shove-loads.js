// Open-loop pushes fitted for an apex catch. Peak snap (N), travel,
// guide down, forward/down ratio, guide offset (mm), guide side, scoop,
// rear down, guide catch down and catch pressure offset (mm). Impulses
// are in N·s. Smooth ground, regular FS then BS; within each group:
// normal, switch, fakie and nollie.
const pushes=[
  [1595,0.59928048,1.664437,0.53742489,28.82864,-0.73650362,0.75010917,0.95004665,7.7701494,-15.28422],
  [1310,0.5942604,1.50893956,0.4546418,26.67968,-0.66497033,0.66306979,1.11673239,6.88746386,-11.5966],
  [1480,2.89892534,2.37805713,0.10879602,28.64048,-0.68216197,0.75795728,0.9650326,6.85943458,-14.93752],
  [1260,2.68105644,2.61379866,0.005,-23.62515,0.66690118,-0.72700867,1.20343351,6.79490989,14.04871],
  [1595,0.5797862,1.65610401,0.55450147,-28.27078,0.73326562,-0.75845158,0.95970189,7.81927192,15.34663],
  [1310,0.59423066,1.50870996,0.45468016,-26.69949,0.66761711,-0.66202171,1.11734926,6.88335805,11.55319],
  [1480,2.87706891,2.40053836,0.09574097,-29.7344,0.69882261,-0.75775792,0.96493387,6.8835509,15.67747],
  [1260,2.68133281,2.61494385,0.005,23.9751,-0.66747509,0.72750487,1.20265761,6.79927315,-14.3749],
];

export function shoveInputs(trick,mode,hand) {
  // Swapping stance and spin direction together leaves the world-space
  // pushes unchanged. Only the guide offset is specified in shoe axes.
  const reverse=(trick===4)!==(hand>0);
  const row=(reverse ? 4 : 0)+mode;
  const [snapForce,travel,guide,forward,mm,side,scoop,rear,front,catchMM]=pushes[row];
  return {snapForce,travel,guide,forward,edge:hand*mm/1000,side,scoop,rear,front,pressure:catchMM/1000};
}
