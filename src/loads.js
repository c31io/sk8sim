// Drive is the whole-run energy search result (N), not a target impulse.
// seedDrive just initializes the airborne fit; keep it independent of
// drive edits. Transfer and burst are virtual efforts, shear is a ratio.
// Brake and sustain are inhibition onsets (ms from transfer), not toe-off.
// Airborne loads initialize shooting in N·s, offsets in m.
const shove={split:.33,pocket:.338174946520,slide:.062631149187};
const reference=[
  {drive:763,crest:860,split:.5,share:.52012563388,brake:10,shear:.06666666666666667},
  {drive:742,seedDrive:754.361502,crest:1093.874411,split:.361332,share:.748545,brake:3.479131,
    burst:1072.05287,sustain:31.475111,shear:-.03389113793103448},
  { // Kickflip
    drive:725,seedDrive:731.24088,crest:1040.950029,split:.367516,share:.678264,brake:3.527011,
    burst:1112.978651,sustain:30.080079,shear:-.039098724137931036,
    guide:3.040725728188,forward:.752948196561,edge:-.05336687422679,side:-.035849477648,
    rear:1.7665508544,front:1.2046322371,rearSide:.4949128277,frontSide:-.418854375,rearZ:.070,frontZ:.070
  },
  { // Heelflip
    drive:722,seedDrive:723.56205,crest:1004.58586,split:.367519,share:.66696,brake:4.342544,balance:.007504,
    burst:1148.703075,sustain:28.729911,shear:-.10522844827586207,
    guide:1.8061814,forward:2.2057877,edge:.0540863,side:.4688192,rear:1.959714410737884,front:.818154270727672,
    rearSide:-.287136187239486,frontSide:.236303027511201,rearZ:-.085,frontZ:-.085
  },
  // Mirrored scoops are not mirrored catches with velocity-dependent grip.
  { ...shove, drive:667,seedDrive:668.510561,crest:1023.798791,share:.688568,brake:1.013633,
    burst:1073.602834,sustain:31.341449,shear:-.20210717241379308,
    guide:1.239419463934222,forward:6.454634797008946,edge:.022777758000502,
    side:-2.422859294999642,rear:3.770409095951230,push:-.586714530555640,
    scoop:2.796321216054956,scoopZ:-.026971025006948,front:3.608906758068291,
    back:4.013901596655951,frontX:.773156994736089,frontZ:2.639450777710300,
    frontPressure:.016593984144063,backPressure:-.017378703638472 },
  { ...shove, drive:665,seedDrive:668.591069,crest:1024.674575,share:.68867,brake:.962273,
    burst:1071.86304,sustain:31.335432,shear:-.20221610344827587,
    guide:1.242378256100795,forward:6.439262729136941,edge:-.022800207435126,
    side:2.421470032093606,rear:3.773555556671393,push:-.564178263540116,
    scoop:-2.781661976572611,scoopZ:.026898974629898,front:3.622071298145328,
    back:3.980205506504418,frontX:.738731979414206,frontZ:-2.633694073725418,
    frontPressure:-.021414303498913,backPressure:.021881874584439 }
];

export function inputs(trick) {
  return reference[trick];
}
