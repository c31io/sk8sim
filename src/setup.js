import { channels } from './actuation.js';
import { inputs } from './loads.js';
import { leadingEdge } from './sole.js';
import { driveRange } from './takeoff.js';
import { stockStiffness } from './trucks.js';

const $=selector=>document.querySelector(selector);
export const legs=['Left','Right'], motorJoints=['hip','knee','ankle'];
export const limits={kneeTorque:'Knee torque',ankleTorque:'Ankle torque',kneeSpeed:'Knee speed',ankleSpeed:'Ankle speed'};

// Setup describes intent. An unreached phase stays editable; its inspection
// time, if any, comes from the displayed attempt, never the draft.
const rollIn={id:'roll-in',name:'Roll-in',time:()=>0,
  cue:'Set the balls of the feet from deck center. Across moves toward the toes (+) or heels (−).'};
const jump={id:'launch',name:'Jump',time:m=>m.driveTime,
  cue:'Push with both feet and lift clear. The board keeps rolling under the jump.'};
const popScale=['Pop scale','popScale'], guideScale=['Guide scale','guideScale',150];
const pop={id:'launch',name:'Pop',time:m=>m.snap+m.overlap,scales:[popScale],
  cue:'Drive up with both legs, then unload the front foot and snap the tail down.'};
const scoop=side=>({id:'launch',name:'Scoop',time:m=>guideTime(m)??pop.time(m),
  scales:[popScale,['Shove scale','spinScale'],guideScale],
  cue:`Push down first, then sweep the tail ${side} with a bent knee. The front foot counters the sweep during the same stroke.`});
function guideTime(m) {
  const stroke=m.pulses.find(p=>p.strike && p.foot===m.lead);
  if (m.strike>=0 && stroke) return stroke.peak ?? Math.round(m.strike+stroke.start+stroke.width/2);
}
const slide={id:'guide',name:'Sliding',time:guideTime,scales:[guideScale],
  cue:'Slide the outside edge of the front shoe up the kick, then extend the leg to send the board forward.'};
const flick=edge=>({id:'guide',name:'Flicking',time:guideTime,scales:[guideScale,['Flick scale','spinScale']],
  cue:`Flick forward and down off the outer ${edge}. Guide scale changes resistance; Flick scale changes the sideways stroke.`});
const catching=(cue,scale='Catch scale')=>({id:'catching',name:'Catching',time:m=>m.catchTime,
  scales:[[scale,'catchScale']],cue});
const pull=catching('Draw the board back with the outside edge of the rear shoe. This return stroke keeps the board with the rider rather than stopping a spin.','Return scale');
const flipCatch=catching('Meet the rising rail with one shoe to brake the roll. Bring the other shoe onto the grip as the board levels.');
const shoveCatch=catching('Meet the turning deck flat with the front foot near the apex. Let the rear shoe stop the remaining turn.');
const landing=(cue,reversed=false)=>({id:'landing',name:'Landing',time:m=>m.landing ? m.land : null,cue,reversed});
const plant=landing('Set the intended stance. The dots show where the feet actually plant as the board comes back under the skater.');
const grip=landing('Hold the catch through touchdown. Edit a position or angle to override just that part of the fitted stance.');
const turnedGrip=landing('The half-turn puts the front foot toward the tail. Edit a position or angle to override just that part of the fitted stance.',true);
const rollAway={id:'roll-away',name:'Roll-away',time:m=>m.landing?.rolling<m.finish ? m.landing.rolling : null,
  cue:'After compression, push through both feet and ease off into a soft-knee stance. A faster rise takes a stronger push.'};

export const setupPhases=[
  [jump,plant],
  [pop,slide,pull,plant],
  [pop,flick('toe'),flipCatch,grip],
  [pop,flick('heel'),flipCatch,grip],
  [scoop('toe-side'),shoveCatch,turnedGrip],
  [scoop('heel-side'),shoveCatch,turnedGrip],
].map(strokes=>[rollIn,...strokes,rollAway]);

export function setupControls(settings,trick,goofy,edited) {
  const phases=setupPhases[trick];
  function slider(group,name,object,key,unit,scale,min,max,step=1,solved) {
    const label=document.createElement('label');
    label.className='setting';
    const value=object[key]??solved?.[key];
    label.innerHTML=`<span>${name}</span><input type="range" aria-label="${name}" min="${min}" max="${max}" step="${step}"><output></output>`;
    const input=label.querySelector('input'), output=label.querySelector('output');
    $(group).append(label);
    // An automatic landing coordinate doesn't exist until the first fit.
    if (value==null) {
      input.disabled=true;
      input.setAttribute('aria-valuetext','Auto');
      output.value='Auto';
      return input;
    }
    input.value=value*scale;
    function show() {
      output.value=`${input.value}${unit}`;
      input.style.setProperty('--progress',`${(input.value-min)*100/(max-min)}%`);
    }
    input.oninput=()=>{
      const value=Number(input.value)/scale;
      if (key==='shoe' && trick!==0) {
        // Preserve the leading edge, including any manual setup offset.
        for (const foot of settings.feet) if (!foot.pop) {
          const x=Math.abs(foot.x)+(settings.shoe-value)*leadingEdge(foot.angle);
          foot.x=Math.sign(foot.x)*Math.min(.22,Math.max(.05,x));
        }
      }
      object[key]=value;
      show();
      edited(group);
    };
    show();
    return input;
  }
  function positions(landing,run) {
    const group=landing ? '#landing-positions' : '#takeoff-positions';
    $(group).replaceChildren();
    const contacts=landing ? settings.landing : settings.feet;
    const end=landing && phases.find(p=>p.id==='landing').reversed ? -1 : 1;
    for (const [i,foot] of contacts.entries()) {
      const side=goofy ? 1-i : i, name=legs[side];
      const sign=Math.sign(landing ? run?.landing?.feet[side].x ?? end*settings.feet[i].x : foot.x);
      const acrossLimit=landing ? 55 : foot.pop ? 60 : 85;
      // Missing landing components are solver variables, not overrides.
      const solved=landing ? run?.settings.landing[i] : foot;
      slider(group,`${name} · ${sign>0?'nose':'tail'}`,foot,'x',' mm',landing?1000:sign*1000,
        landing?110:foot.pop?220:50,landing?240:foot.pop?(sign>0?380:355):220,landing || foot.pop ? 5 : 1,solved);
      slider(group,`${name} · across`,foot,'z',' mm',landing?1000:settings.hand*1000,-acrossLimit,acrossLimit,5,solved);
      slider(group,`${name} · angle`,foot,'angle','°',1,-20,65,1,solved);
    }
  }
  for (const group of document.querySelectorAll('#setup .sliders')) group.replaceChildren();
  const size=slider('#shoe','Shoe length',settings,'shoe',' cm',100,22,33,.5);
  size.onchange=()=>positions(false);
  positions(false);
  slider('#approach','Approach lean',settings,'carve',' mm',1000,-30,30);
  slider('#wind','Tailwind',settings,'wind',' m/s',1,-15,15,.5);
  slider('#wind','Crosswind',settings,'crosswind',' m/s',1,-15,15,.5);
  $('#air').checked=settings.air;
  $('#wind').hidden=!settings.air;
  $('#activation').checked=settings.conditions.activation;
  slider('#drive','Drive effort',settings,'drive',' N',1,driveRange.min,driveRange.max);
  slider('#drive','Front drive share',settings,'share','%',100,10,90,.1,inputs(trick));
  slider('#drive','Along-track push',settings,'travelScale','%',100,0,140);
  for (const {id,scales} of phases) if (scales) {
    for (const [name,key,max=140] of scales) slider(`#${id}-scales`,name,settings,key,'%',100,0,max);
  }
  for (const [side,name] of legs.entries()) {
    const gains=settings.motors[goofy ? 1-side : side];
    for (const key of motorJoints) slider('#motor-inputs',`${name} · ${key}`,gains,key,'%',100,0,100);
  }
  for (const key of channels) {
    const speed=key.endsWith('Speed');
    slider('#capacity-controls',limits[key],settings,key,speed?' rad/s':' N·m',1,
      speed?2:50,speed?50:600,speed?1:10);
  }
  const stiffness=slider('#bushings','Bushing stiffness',settings,'stiffness',' N·m/rad',1,5,400,5);
  $('#stock').onclick=()=>{stiffness.value=stockStiffness;stiffness.oninput();};
  slider('#recovery','Rise time',settings,'rise',' ms',1,600,1200,25);
  return run=>positions(true,run);
}
