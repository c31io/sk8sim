import '@fontsource-variable/inter';
import './style.css';
import { createIcons, UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ArrowDownToLine, ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box } from 'lucide';
import { loadModel, preset, tricks, stances, modes } from './model.js';
import { leadingEdge } from './sole.js';
import { createView } from './view.js';
import { momentumPlots } from './rider.js';
import { channels } from './actuation.js';
import { proofLoad, stockStiffness, steering } from './trucks.js';

const $ = selector => document.querySelector(selector);
const icons = {UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ArrowDownToLine, ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box};
const colors = ['#6b4af3','#e76823','#242637'];
const descriptions = ['Jump clear while the board keeps rolling', 'Pop and level the board in the air',
  'Toe flick forward and down · heel-side roll', 'Heel flick forward and down · toe-side roll',
  'Rear foot heel-side · 180° frontside', 'Rear foot toe-side · 180° backside'];

function pictogram(i) {
  const deck = '<path d="M3 18q3 3 7 3h21q4 0 7-3"/><circle cx="11" cy="25" r="1.6"/><circle cx="30" cy="25" r="1.6"/>';
  const up = '<path d="M20 15V3m-5 5 5-5 5 5"/>';
  const roll = '<path d="M14 16C11 3 27-1 27 14c0 6-2 11-8 11m5-4-5 4 5 3"/>';
  const yaw = '<path d="M8 12C0 3 38 1 36 11c-.5 3-6 5-12 5m4-4-4 4 5 3"/>';
  const body = [up+deck, '<g transform="rotate(-23 20 18)">'+deck+'</g><path d="M8 14V4m-4 4 4-4 4 4"/>',
    '<g transform="rotate(-14 20 18) translate(0 -3)">'+deck+'</g>'+roll,
    '<g transform="rotate(14 20 18) translate(0 -3)">'+deck+'</g>'+roll, deck+yaw, deck+yaw][i];
  return `<svg class="pic" viewBox="0 0 41 32" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><g ${i===3 || i===5 ? 'transform="translate(41) scale(-1 1)"' : ''}>${body}</g></svg>`;
}

function buttonGroup(selector, labels, onClick, prefix = () => '') {
  const group = $(selector);
  group.innerHTML = labels.map((label,i) => `<button>${prefix(i)}${label}</button>`).join('');
  const items = Array.from(group.children);
  items.forEach((button,i) => { button.onclick = () => onClick(i); });
  return value => items.forEach((button,i) => button.setAttribute('aria-pressed', i === value));
}

function buttons(selector, labels, onClick, prefix) {
  const select = buttonGroup(selector, labels, i => { select(i); onClick(i); }, prefix);
  return select;
}

function showPeaks(model,landed) {
  const {feet:contacts}=landed ? model.landing : model;
  const {hand}=landed ? model.landing : model.settings;
  $('#load-label').textContent = landed ? 'Landing positions · peak impact load' : `Takeoff peaks · ${Math.round(model.drivePeak)} N shared drive`;
  $('#estimates').innerHTML = contacts.map((foot,i) => {
      const offset = foot.z === 0 ? 'centered' : `${Math.round(Math.abs(foot.z)*1000)} mm ${foot.z*hand < 0 ? 'heel' : 'toe'} side`;
      return `<div class="estimate" style="--color:${colors[i]}"><div class="foot-label"><b>${i?'R':'L'}</b>${i?'Right':'Left'} foot</div>
        <strong>${Math.round(foot.peak)} <span>N</span></strong>
        <span>${Math.round(Math.abs(foot.x)*1000)/10} cm toward ${foot.x>0?'nose':'tail'} · ${offset}</span><span>at ${foot.time} ms</span></div>`;
    }).join('');
}

const names={kneeTorque:'Knee torque',ankleTorque:'Ankle torque',kneeSpeed:'Knee speed',ankleSpeed:'Ankle speed'};
function reason({side,key,demand,limit,time}) {
  const unit=key.endsWith('Speed') ? 'rad/s' : 'N·m';
  return `${side} ${names[key].toLowerCase()} · ${demand.toFixed(1)} > ${limit} ${unit} at ${time} ms`;
}

// A stopped run shares its requested plan's history. Do not include
// rejected samples or a landing the rider never reached.
function anklePeaks(model,skip) {
  const rows=$('#ankle-peaks tbody'), sample={};
  rows.replaceChildren();
  function phase(name,start,end) {
    const force={value:-1}, torque={value:-1};
    for (let t=start;t<=end;t++) for (let i=0;i<2;i++) {
      model.joints.read(t,i,sample);
      if (sample.ankleForce>force.value) {
        force.value=sample.ankleForce; force.time=t; force.side=i;
      }
      if (sample.ankleTorque>torque.value) {
        torque.value=sample.ankleTorque; torque.time=t; torque.side=i;
      }
    }
    const row=rows.insertRow();
    row.innerHTML=`<th scope="row">${name}</th>`;
    for (const peak of [force,torque]) {
      const button=document.createElement('button');
      button.innerHTML=`${peak.side?'R':'L'} ${peak.value.toFixed(peak===force ? 0 : 1)}<span>${peak.time} ms</span>`;
      button.onclick=()=>skip(peak.time);
      row.insertCell().append(button);
    }
  }
  phase('Takeoff & air',0,model.land);
  if (model.finish>model.land) phase('Landing',model.land+1,model.finish);
}

function drawForces(model) {
  $('#handoff').hidden=!model.end;
  if (model.end) $('#handoff').textContent=`${model.overlap} ms transfer`;
  const labels=['Left','Right','Total'];
  $('#curve-key').innerHTML=labels.map((label,i)=>`<span style="color:${colors[i]}">${label}</span>`).join('');
  // Preserve every change in either shoe's load. A run of identical
  // samples needs just its endpoints, including at the end of roll-away.
  const values=new Float64Array((model.finish+1)*3);
  const sample={};
  let peak=0, count=0, flat=false;
  for (let t=0;t<=model.finish;t++) {
    model.at(t,sample);
    const a=sample.left, b=sample.right;
    const same=count>0 && a===values[count-2] && b===values[count-1];
    if (flat && same) count-=3;
    values[count++]=t;
    values[count++]=a;
    values[count++]=b;
    flat=same;
    peak=Math.max(peak,a+b);
  }

  // Budget plot width in equivalent milliseconds. Keep the transfer,
  // pop and airborne pushes at full scale, without retiming playback.
  const compressed=[];
  let span=Math.max(1,model.finish);
  function compress(start,end,width) {
    const saved=end-start-width;
    if (saved<=0) return;
    compressed.push({start,end,saved});
    span-=saved;
  }
  compress(0,Math.min(model.snap,model.finish),48);
  for (let i=3;i<count;i+=3) {
    const start=Math.max(model.snap,values[i-3]), end=Math.min(model.land,values[i]);
    if (end-start>40) compress(start,end,18);
  }
  if (model.landing) {
    compress(model.land,model.landing.rolling,34);
    compress(model.landing.rolling,model.finish,16);
  }
  function x(t) {
    let visual=t;
    for (const {start,end,saved} of compressed) {
      if (t<=start) break;
      visual-=saved*Math.min(1,(t-start)/(end-start));
    }
    return 37+285*visual/span;
  }
  const limit=Math.ceil(peak/200)*200;
  const y = n => 111 - n*100/limit;
  let svg = model.end && model.finish>model.snap ? `<rect x="${x(model.snap)}" y="6" width="${x(Math.min(model.finish,model.snap+model.overlap))-x(model.snap)}" height="105" fill="#e7e1ff"/>` : '';
  for (const {start,end} of compressed) {
    svg+=`<rect x="${x(start)}" y="6" width="${x(end)-x(start)}" height="105" fill="#eef1f6"/>`;
  }
  const bands=svg;
  const label=(t,name)=>`<text x="${x(t)}" y="0" text-anchor="middle">${name}</text>`;
  svg+=label(Math.min(model.snap,model.finish)/2,'Jump');
  if (model.end && model.finish>=model.snap+model.overlap) svg+=label(model.snap+model.overlap,'Pop');
  if (model.landing) {
    svg+=label((model.land+model.landing.rolling)/2,'Landing');
    svg+=`<path d="M${x(model.land)} 5V111" stroke="#858ba2" stroke-dasharray="2 3"/>`;
  }
  const flick=model.pulses.at(-1);
  let annotation='';
  if ((model.trick===2 || model.trick===3) && model.strike>=0 && model.strike+flick.width/2<=model.finish && flick.force[1]<0) {
    const t=model.strike+flick.width/2, load=-flick.force[1];
    svg+=label(t,'Flick');
    const at=x(t);
    annotation=`<text x="${at}" y="${y(load)-24}" text-anchor="middle" stroke="white" stroke-width="3" paint-order="stroke">
      ${Math.round(load)} N<tspan x="${at}" dy="14">${Math.round(t)} ms</tspan></text>`;
  }
  for (let i = 0; i <= 2; i++) {
    const n = limit*i/2;
    svg += `<path d="M37 ${y(n)}H322" stroke="#e2e4ee" stroke-dasharray="${i?'3 3':'none'}"/><text x="29" y="${y(n)+4}" text-anchor="end">${n}</text>`;
  }
  const tick=t=>`<text x="${x(t)}" y="130" text-anchor="middle">${t}</text>`;
  let ticks=tick(0);
  let lastTick=x(0);
  const lastEvent=model.landing ? model.land : model.finish;
  for (let t=model.snap;t<lastEvent;t+=10) {
    const at=x(t);
    if (at-lastTick<28 || x(lastEvent)-at<31 || compressed.some(q=>t>q.start && t<q.end)) continue;
    ticks+=tick(t);
    lastTick=at;
  }
  if (model.landing && x(model.finish)-x(model.land)>=31) ticks+=tick(model.land);
  ticks+=tick(model.finish);
  svg+=ticks;
  const paths=['','',''];
  for (let j=0;j<count;j+=3) {
    const px=x(values[j]).toFixed(2), a=values[j+1], b=values[j+2];
    for (let i=0;i<3;i++) paths[i]+=`${j?'L':'M'}${px} ${y(i===0?a:i===1?b:a+b).toFixed(2)}`;
  }
  paths.forEach((path,i)=>{
    svg+=`<path d="${path}" fill="none" stroke="${colors[i]}" stroke-width="${i===2?1.7:2.2}" stroke-linejoin="round" stroke-dasharray="${i===1?'5 3':'none'}"/>`;
  });
  for (const contacts of model.landing ? [model.feet,model.landing.feet] : [model.feet]) {
    contacts.forEach(({time,peak},i)=>{
      svg+=`<circle cx="${x(time)}" cy="${y(peak)}" r="3.2" fill="${colors[i]}" stroke="white" stroke-width="1.2"/>`;
    });
  }
  $('#chart').innerHTML = `<svg role="img" aria-label="Foot forces in newtons over elapsed milliseconds" viewBox="0 -13 340 149">${svg}<path id="cursor" d="M0 5V111" stroke="#55546a" stroke-dasharray="3 2"/>${annotation}</svg>`;
  const cursor = $('#cursor');
  return {x,bands,ticks,seek:t=>cursor.setAttribute('transform',`translate(${x(t)},0)`)};
}

function gapText(meters) {
  if (meters>0 && meters<.000005) return '<0.01 mm';
  return `${(meters*1000).toFixed(2)} mm`;
}

function truckReadout(m,seek) {
  const {bite,time,clearance}=m.trucks;
  const minimum=m.landing ? 'Min landing gap' : 'Min run gap';
  const gap=gapText(clearance);
  $('#clearance span').textContent=minimum;
  $('#clearance b').textContent=`${gap} · ${time} ms`;
  $('#clearance').onclick=()=>seek(time);
  const warning=$('#bite');
  warning.hidden=bite===null;
  warning.textContent=bite===null ? '' : `Wheel bite · ${bite} ms`;
  warning.onclick=()=>seek(bite);
  const result=$('#bushing-result');
  result.classList.toggle('warning',bite!==null);
  result.textContent=bite!==null ? warning.textContent : `${minimum}: ${gap}`;

  const travel=$('#side-travel'), current=$('#wheel-gap');
  const angle=r=>`${(Math.round(r*1800/Math.PI)/10).toFixed(1)}°`;
  function truck(name,end) {
    const lean=$(`#${name}-lean`), steer=$(`#${name}-steer`), load=$(`#${name}-load`);
    return (r,n)=>{
      lean.textContent=angle(r);
      steer.textContent=angle(steering*r*end);
      load.textContent=`${Math.round(n)} N`;
    };
  }
  const nose=truck('nose',1), tail=truck('tail',-1);
  return f=>{
    nose(f.noseLean,f.noseLoad);
    tail(f.tailLean,f.tailLoad);
    current.textContent=gapText(f.clearance);
    const mm=Math.round(f.z*m.settings.hand*1000);
    travel.textContent=mm ? `${Math.abs(mm)} mm ${mm<0?'heel':'toe'} side` : '0 mm';
  };
}

function breakdown(m, seek) {
  const trucks=truckReadout(m,seek);
  const {bite}=m.trucks;
  function relativeOffset(f) {
    const mm=Math.round((f.z-f.riderZ)*m.settings.hand*1000);
    return mm ? `${Math.abs(mm)} mm ${mm<0?'heel':'toe'} side of COM` : 'Centered under COM';
  }
  const pop = m.feet.find(f=>f.pop);
  const guide = m.feet[m.lead];
  const phases = [[0,'Jump',`${m.lead ? 'Right' : 'Left'} foot peaks at ${guide.time} ms. ${Math.round(m.drivePeak)} N combined at ${m.driveTime} ms.`,m.driveTime]];
  if (pop) {
    phases.push([m.snap,'Transfer',`${guide.side} foot unloads as the ${pop.side} foot snaps. ${m.overlap} ms of overlap.`,m.snap+m.overlap/2]);
    phases.push([m.snap+m.overlap,'Pop',`${pop.side} foot · ${Math.round(m.at(m.snap+m.overlap)[pop.side])} N on the ${m.end>0?'nose':'tail'}.`]);
    if (m.strike >= 0) {
      const pulse = m.pulses.find(p=>p.strike && !m.feet[p.foot].pop);
      if (m.trick>=4) {
        const f=m.at(m.strike+pulse.width/2);
        const push=foot=>{
          const force=f[`${foot.side}ForceZ`]*m.settings.hand;
          return `${foot.side} ${Math.round(Math.abs(force))} N ${force>0?'toe':'heel'} side`;
        };
        phases.push([Math.round(m.strike),'Shove',`As the wood rebounds: ${push(pop)}, ${push(guide)}.`,Math.round(m.strike+pulse.width/2)]);
        if (m.level!==null && (m.catchTime===null || m.level<m.catchTime)) {
          const turn=Math.round(Math.abs(m.at(m.level).yaw)*180/Math.PI);
          phases.push([m.level,'Level',`Deck passes through level at ${turn}° of turn. ${pop.side} foot finishes the scoop and clears the rail.`]);
        }
      } else {
        const lateral = pulse.force[2]*m.settings.hand;
        const impulse = (-pulse.force[1]*pulse.width/(500*Math.PI)).toFixed(2);
        const action=m.trick===2 ? 'outside edge to toe' : m.trick===3 ? 'outside edge to heel' : 'outside edge';
        const forward=pulse.force[0] ? `${Math.round(Math.abs(pulse.force[0]))} N peak forward, ` : '';
        phases.push([Math.round(m.strike),'Strike',`${guide.side} ${action} · ${forward}${impulse} N·s down${Math.abs(lateral)>1?`, ${Math.round(Math.abs(lateral))} N peak ${lateral>0?'toe':'heel'} side`:''}.`,Math.round(m.strike+pulse.width/2)]);
      }
      if (m.catchTime!==null) {
        const t=Math.round(m.catchTime);
        if (m.trick===1) {
          const [rear]=m.returns;
          const peak=t+rear.width/2;
          let bone=t;
          if (m.level!==null && m.level<t) {
            phases.push([m.level,'Level',`${guide.side} foot slides up the kick. The deck passes through level.`]);
            // The kick tips the nose down before rear pressure begins.
            // Leave Level as soon as the displayed pitch is no longer 0°.
            bone=m.level+1;
            while (bone<t && m.at(bone).pitch*m.end<Math.PI/360) bone++;
          }
          phases.push([bone,'Bone',`${guide.side} leg extends along the kick, sole on the grip. ${relativeOffset(m.at(peak))}.`,peak]);
          if (peak+1<m.land) phases.push([peak+1,'Back drag',`${pop.side} foot pulls back on its outside edge. ${guide.side} foot checks the rotation as the board comes under the skater.`,Math.min(t+rear.width*.75,m.land)]);
        } else if (m.trick>=4) {
          const x=m.returns[0].point[0];
          const rear=m.returns[1]?.grip;
          const follow=rear ? ` ${pop.side} foot joins ${rear.plant-t} ms later to check the turn.` : ` ${pop.side} foot misses the rail.`;
          const inspect=t+Math.floor(rear ? (rear.plant-t)/2 : m.returns[0].width/2);
          phases.push([t,'Catch',`Front (${guide.side}) foot catches ${Math.round(Math.abs(x)*1000)} mm toward the ${x>0?'nose':'tail'}.${follow}`,inspect]);
        } else {
          const follow=m.returns[1];
          const detail=follow ? `${guide.side} foot follows ${follow.grip.plant-t} ms later.` : `${guide.side} foot misses the rail.`;
          const inspect=follow ? Math.floor((t+follow.grip.plant)/2) : t+m.returns[0].width/2;
          phases.push([t,'Catch',`Back (${pop.side}) foot brakes the roll. ${detail}`,inspect]);
        }
      }
    } else phases.push([m.snap+m.popWidth,'Release','No wood strike. No guide impulse applied.']);
  } else {
    phases.push([m.release, 'Lift off', 'Release both feet together. The wheels stay on the ground.']);
    phases.push([Math.round((m.release+m.land)/2), 'Clear', 'The unloaded deck keeps rolling under the jump.']);
  }
  const label = m.requested ? 'Joint limit' : bite!==null && bite<=m.land ? 'Wheel bite' : !pop ? 'Rolling' : !m.airborne ? 'No launch' : m.inFlight ? 'Still airborne' : m.wheels ? 'Wheel contact' : 'Deck contact';
  if (m.requested) {
    while (phases.length && phases.at(-1)[0]>=m.finish) phases.pop();
    phases.push([m.finish,label,reason(m.joints.first)]);
  } else if (m.landing) {
    const {feet,rolling,distance,speed}=m.landing;
    const location = f => `${Math.round(Math.abs(f.x)*1000)} mm toward ${f.x>0?'nose':'tail'}`;
    const {noseTouch,tailTouch}=m.landing;
    const trucks=m.trick===1 && noseTouch!==null && tailTouch!==null ?
      `Nose ${noseTouch} ms · Tail ${tailTouch} ms. ` : '';
    const offset=m.trick===1 || m.trick>=4 ? ` ${relativeOffset(m.at(m.land))}.` : '';
    phases.push([m.land,'Landing',`${trucks}L: ${location(feet[0])}. R: ${location(feet[1])}.${offset}`]);
    if (bite===null && (m.balanceLost===undefined || m.balanceLost>rolling)) {
      phases.push([rolling,'Roll away',`${distance.toFixed(2)} m from landing · exit speed ${speed.toFixed(2)} m/s.`]);
    }
  } else if (bite===null && m.balanceLost===undefined) {
    phases.push([m.land,label,m.airborne ? 'No stable two-foot landing.' : 'The deck did not clear the ground.']);
  }
  if (bite!==null) {
    while (phases.length && phases.at(-1)[0]>bite) phases.pop();
    phases.push([bite,'Wheel bite','A wheel touches the underside of the deck.']);
  } else if (m.balanceLost!==undefined) {
    phases.push([m.balanceLost,'Balance lost','The skater’s COM projects outside the wheels. No further shoe loads.']);
  }
  const angle = r => `${Math.round(r*180/Math.PI)}°`;
  const metrics = [['First contact',label],['Roll',angle(m.roll)],['Pitch',angle(m.pitch)],['Yaw',angle(m.yaw)],['Peak deck center',`${Math.round(m.height*100)} cm`],['Peak air force',`${m.airPeak.toFixed(2)} N`]];
  $('#response').innerHTML = metrics.map(([name,value])=>`<div>${name}<strong>${value}</strong></div>`).join('');
  $('#sequence').innerHTML = phases.map(([t,label,detail]) => `<button><span>${label}</span><time>${t} ms</time><p>${detail}</p></button>`).join('');
  Array.from($('#sequence').children).forEach((b,i) => {
    const [start,,,peak] = phases[i];
    if (peak !== undefined) b.title = `Inspect forces at ${peak} ms`;
    b.onclick = () => seek(peak ?? start);
  });
  $('#marks').innerHTML = phases.filter(([t])=>t>0 && t<m.finish).map(([t]) => `<b style="left:${100*t/m.finish}%"></b>`).join('');
  const last = m.at(m.land);
  $('#run-info').textContent = `${tricks[m.trick]} · ${stances[m.stance]} · ${modes[m.mode]} · Smooth. ${m.direction === 1 ? 'Nose' : 'Tail'} first, ${Math.abs(last.x).toFixed(2)} m along track, ${Math.hypot(last.vx,last.vz).toFixed(2)} m/s horizontal speed at ${m.land} ms. Net takeoff impulse including pop: ${m.jumpImpulse.toFixed(1)} N·s.`;
  let previous=-1;
  const sample={};
  return ms => {
    const f=m.at(ms,sample);
    trucks(f);
    const active = phases.findLastIndex(([t]) => ms >= t);
    const showOffset=(m.trick>=4 || m.trick===1) && ms>=m.snap && ms<m.land && ms<m.finish && (bite===null || ms<bite);
    if (showOffset) {
      const distance=relativeOffset(f);
      $('#description').textContent=m.trick===1 ? `${phases[active][1]} · ${distance} · ${angle(-m.end*f.pitch)} ${m.end<0?'nose':'tail'}` :
        `${angle(f.yaw)} yaw · ${angle(-m.end*f.pitch)} pitch · ${distance}`;
    }
    if (active===previous) return;
    previous=active;
    if (!showOffset) {
      const [,name,detail]=phases[active];
      $('#description').textContent = name==='Balance lost' || name==='Wheel bite' ? name :
        ms>=m.land || name==='Catch' ? `${name} · ${detail}` : descriptions[m.trick];
    }
    Array.from($('#sequence').children).forEach((b,i) => b.classList.toggle('active', i===active));
  };
}

async function init() {
  const views = ['3D','Side','Top'];
  const selectCamera = buttons('#camera', views, i => view.setView(views[i]), i => i ? '' : '<i data-lucide="box"></i>');
  const displays = ['Skater','Legs','Feet'];
  const selectDisplay = buttonGroup('#display', displays, i => setDisplay(displays[i]));
  const skater = $('#display button'), displayStatus = $('#display-status');
  let displayRequest = 0;
  selectDisplay(displays.indexOf('Feet'));
  let trick = 2, stance = 0, mode = 0;
  let settings = preset(trick,mode,stance);
  buttons('#tricks',tricks,i => { trick = i; changePreset(); },pictogram)(trick);
  buttons('#stance',stances,i => { stance = i; changePreset(); })(stance);
  buttons('#mode',modes,i => { mode = i; changePreset(); })(mode);
  const selectPose = buttons('#poses',['Takeoff','Landing'],i=>skip(i ? model.land : 0));
  buttons('#panes',['Forces','Foot setup','Inputs & air'],i=>{
    ['#loads','#placement','#drives'].forEach((id,j)=>$(id).hidden=i!==j);
    $('#revert').hidden=i===0;
    if(i===1) {
      setDisplay('Feet');
      skip(landed ? model.land : 0);
      if($('#feet').getAttribute('aria-pressed')==='false') $('#feet').click();
      view.setView('Top');
    }
  })(0);
  createIcons({icons});
  $('#notes').onclick = () => $('dialog').showModal();
  $('#proof').textContent=`The default (${stockStiffness} N·m/rad) is the softest 5 N·m/rad step leaving at least 1 mm in an estimated single-wheel load test. It puts one truck’s entire share of a 160 ms landing on one wheel (about ${Math.round(proofLoad)} N), assuming equal load between trucks and descent at takeoff speed.`;
  $('#stock').textContent=`Default: ${stockStiffness} N·m/rad`;
  const physics=fetch('/physics.wasm').then(res=>res.arrayBuffer());
  const [simulate, view] = await Promise.all([
    physics.then(loadModel),
    createView($('canvas'), name => selectCamera(views.indexOf(name))),
  ]);
  const panel=$('#rider-panel');
  let model, curve, phase, momenta, frame = 0, ms = 0, previous, landed=false, canEditLanding=false;
  const slider = $('#time');
  function seek(value,refresh=false) {
    ms = Math.min(value, model.finish);
    const onDeck = canEditLanding && ms>=model.land;
    if (refresh || landed!==onDeck) {
      const switched=landed!==onDeck;
      landed=onDeck;
      showPeaks(model,landed && model.landing);
      selectPose(landed ? 1 : 0);
      $('#placement p').textContent=landed ?
        'Set the intended stance. The dots show where the feet actually plant as the board comes back under the skater.' :
        'Dots mark the balls of the feet. Measure from deck center, then toward toes (+) or heels (−).';
      if (switched) controls(true);
    }
    slider.value = Math.round(ms);
    slider.style.setProperty('--progress', `${100*ms/Math.max(1,model.finish)}%`);
    $('#elapsed').textContent = (ms/1000).toFixed(2);
    curve.seek(ms);
    if (!panel.hidden) momenta(ms);
    phase(ms); view.seek(ms);
  }
  function tick(now) {
    seek(ms + Math.max(0,now-previous)*Number($('#speed').value));
    previous = now;
    if (ms >= model.finish) playing(false);
    else frame = requestAnimationFrame(tick);
  }
  function playing(value) {
    cancelAnimationFrame(frame);
    previous = performance.now();
    frame = value ? requestAnimationFrame(tick) : 0;
    $('#play').setAttribute('aria-label', value ? 'Pause' : 'Play');
    $('#play').innerHTML = `<i data-lucide="${value?'pause':'play'}"></i>`;
    createIcons({icons:{Play,Pause},root:$('#play')});
  }
  function skip(t,refresh=false) { playing(false); seek(t,refresh); }
  function changePreset(reset=false) {
    const defaults = preset(trick,mode,stance,reset ? undefined : settings.shoe);
    if (!reset) for (const key of channels) defaults[key]=settings[key];
    settings = reset ? defaults : {...defaults,stiffness:settings.stiffness,carve:settings.carve,
      air:settings.air,wind:settings.wind,crosswind:settings.crosswind};
    controls();
    setup();
  }
  function controls(positionsOnly=false) {
    $('#positions').replaceChildren();
    function slider(group,name,object,key,unit,scale,min,max,step=1) {
      const label = document.createElement('label');
      label.className='setting';
      label.innerHTML=`<span>${name}</span><input type="range" aria-label="${name}" min="${min}" max="${max}" step="${step}" value="${object[key]*scale}"><output></output>`;
      const input = label.querySelector('input');
      const show = () => {
        label.querySelector('output').value=`${input.value}${unit}`;
        input.style.setProperty('--progress',`${(input.value-min)*100/(max-min)}%`);
      };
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
        setup(group);
      };
      show();
      $(group).append(label);
      return input;
    }
    const size=slider('#positions','Shoe length',settings,'shoe',' cm',100,22,33,.5);
    size.onchange=()=>controls(true);
    const contacts = landed ? settings.landing : settings.feet;
    for (const [i,foot] of contacts.entries()) {
      const name = foot.side==='left' ? 'Left' : 'Right';
      const sign = Math.sign(landed ? model.landing?.feet[i].x ?? -settings.feet[i].x : foot.x);
      const lengthScale = landed ? 1000 : sign*1000;
      const acrossScale = landed ? 1000 : settings.hand*1000;
      const acrossLimit = landed ? 55 : foot.pop ? 60 : 85;
      slider('#positions',`${name} · ${sign>0?'nose':'tail'}`,foot,'x',' mm',lengthScale,landed?110:foot.pop?220:50,landed?240:foot.pop?(sign>0?380:355):220,landed || foot.pop ? 5 : 1);
      slider('#positions',`${name} · across`,foot,'z',' mm',acrossScale,-acrossLimit,acrossLimit,5);
      slider('#positions',`${name} · angle`,foot,'angle','°',1,-20,65);
    }
    // Scrubbing across touchdown must not replace a slider being dragged.
    if (positionsOnly) return;
    $('#air').checked=settings.air;
    for (const id of ['#bushings','#forces','#wind','#capacity-controls']) $(id).replaceChildren();
    for (const key of channels) {
      const speed=key.endsWith('Speed');
      slider('#capacity-controls',names[key],settings,key,speed?' rad/s':' N·m',1,
        speed?2:50,speed?50:600,speed?1:10);
    }
    const stiffness=slider('#bushings','Bushing stiffness',settings,'stiffness',' N·m/rad',1,5,400,5);
    $('#stock').onclick=()=>{stiffness.value=stockStiffness;stiffness.oninput();};
    slider('#forces','Left drive share',settings,'share','%',100,30,70);
    slider('#forces','Along-track push',settings,'travelScale','%',100,0,140);
    if (trick) {
      slider('#forces','Pop force',settings,'popScale','%',100,0,140);
      slider('#forces','Guide force',settings,'guideScale','%',100,0,150);
      if(trick>1) slider('#forces',trick<4?'Flick reach':'Shove force',settings,'spinScale','%',100,0,140);
      slider('#forces',trick===1?'Return push':'Catch force',settings,'catchScale','%',100,0,140);
    }
    slider('#forces','Approach lean',settings,'carve',' mm',1000,-30,30,1);
    slider('#wind','Tailwind',settings,'wind',' m/s',1,-15,15,.5);
    slider('#wind','Crosswind',settings,'crosswind',' m/s',1,-15,15,.5);
    $('#wind').hidden=!settings.air;
  }
  $('#air').onchange=e=>{ settings.air=e.target.checked; $('#wind').hidden=!settings.air; setup(); };
  $('#revert').onclick=()=>changePreset(true);
  // Test the same inputs, in ascending order: changing the stiffness can
  // change the pop and catch, so successful landings are not monotonic.
  const fit=$('#fit'), fitStatus=$('#fit-status');
  let fitting;
  fit.onclick=async()=>{
    const original=model;
    fit.disabled=true;
    fitStatus.textContent='Testing landings…';
    // A second WASM instance keeps the playback samples intact during fitting.
    fitting ??= physics.then(loadModel);
    const test=await fitting;
    const candidate={...settings};
    for (let k=5;k<=400;k+=5) {
      if (model!==original) return;
      candidate.stiffness=k;
      const run=test(trick,mode,candidate);
      const roll=trick===2 ? -2 : trick===3 ? 2 : 0;
      const yaw=trick<4 ? 0 : (trick===4 ? 1 : -1)*(mode===1 ? -1 : 1);
      if (run.landing && run.balanceLost===undefined && run.trucks.bite===null && run.trucks.clearance>=.001 &&
          Math.abs(run.roll-roll*settings.hand*Math.PI)<Math.PI/6 && Math.abs(run.yaw-yaw*settings.hand*Math.PI)<Math.PI/6) {
        const slider=$('#bushings input');
        slider.value=k;
        slider.oninput();
        fitStatus.textContent=`Softest tested for this run: ${k} N·m/rad.`;
        return;
      }
      await new Promise(requestAnimationFrame);
    }
    if (model===original) {
      fit.disabled=false;
      fitStatus.textContent='No supported landing with 1 mm clearance in this range.';
    }
  };
  const preview=$('#preview'), capacity=$('#capacity');
  preview.onchange=()=>setup();
  capacity.onclick=()=>{
    const t=model.joints.first.time;
    if (!preview.checked) {
      preview.checked=true;
      setup();
    }
    setDisplay('Legs');
    skip(t);
  };
  function setup(group) {
    fit.disabled=false;
    fitStatus.textContent='';
    const bounded=simulate(trick,mode,settings);
    model=preview.checked && bounded.requested ? bounded.requested : bounded;
    const limit=model.joints.first;
    $('#joint-status').classList.toggle('exceeded',!!limit);
    capacity.disabled=!limit;
    capacity.textContent=limit ? `${preview.checked?'Requested only':'Stopped'} · ${reason(limit)}` : 'Within joint limits';
    $('h1').textContent = tricks[trick];
    const passage=$('#passage');
    const {count,rod,height,clearance,time}=model.obstacle;
    const mm=Math.round(Math.abs(clearance)*1000);
    const status=clearance===null ? 'Incomplete' : clearance>0 ? `${mm} mm clear` : `${mm} mm clipped`;
    passage.textContent=`${rod?'Rod':`${count} decks`} · ${(height*100).toFixed(1)} cm · ${status}`;
    passage.classList.toggle('miss',!(clearance>0) || !!limit);
    passage.title=`Inspect crossing at ${time} ms`;
    passage.onclick=()=>skip(time);
    // A misplaced grip can prevent touchdown. Keep its sliders usable.
    canEditLanding=Boolean(model.landing) || model.catchTime!==null;
    $('#poses').hidden=!canEditLanding;
    $('#duration').textContent = (model.finish/1000).toFixed(2);
    slider.max = model.finish;
    view.setup(model);
    curve = drawForces(model);
    momenta=null;
    if (!panel.hidden) prepareRider();
    phase = breakdown(model,skip);
    const previewLanding=group==='#positions' && landed && canEditLanding;
    skip(group==='#bushings' ? model.trucks.time : previewLanding ? model.land : 0,true);
  }
  $('#play').onclick = () => {
    if (ms === model.finish) seek(0);
    playing(!frame);
  };
  $('#reset').onclick = () => skip(0);
  slider.oninput = () => skip(Number(slider.value));
  function prepareRider() {
    anklePeaks(model,skip);
    momenta=momentumPlots(model,curve);
  }
  async function setDisplay(name) {
    const request=++displayRequest;
    let message='';
    if (name==='Skater') {
      skater.setAttribute('aria-busy','true');
      displayStatus.textContent='Loading skater…';
      try {
        await view.loadSkater();
      } catch (error) {
        message=error.code==='MODEL_MISSING' ? 'Skater model missing. Run npm run skater -- <zip> locally.' :
          `Could not load the skater: ${error.message}`;
      }
      if (request!==displayRequest) return;
    }
    skater.removeAttribute('aria-busy');
    displayStatus.textContent=message;
    if (message) return;
    view.setDisplay(name);
    selectDisplay(displays.indexOf(name));
    $('#feet').hidden=name==='Skater';
    panel.hidden=name==='Feet';
    if (!panel.hidden) {
      if (!momenta) prepareRider();
      momenta(ms);
    }
  }
  for (const [id,show] of [['#feet',view.showFeet],['#vectors',view.showPushes]]) {
    $(id).onclick = e => {
      const value = e.currentTarget.getAttribute('aria-pressed') !== 'true';
      e.currentTarget.setAttribute('aria-pressed',value);
      show(value);
    };
  }
  $('#expand').onclick = () => document.fullscreenElement ? document.exitFullscreen() : $('.player').requestFullscreen();
  controls();
  setup();
  $('#engine').textContent = 'WebGPU · WebAssembly';
  $('#loading').hidden = true;
  $('main').inert = false;
}
$('main').inert = true;
init().catch(error => {
  $('#loading').textContent = error.message;
  $('#engine').textContent = 'Unavailable';
  console.error(error);
});
