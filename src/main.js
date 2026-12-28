import '@fontsource-variable/inter';
import './style.css';
import { createIcons, UserRound, Github, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw, VolumeX, Volume2,
  ArrowUpFromLine, Crosshair, ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box } from 'lucide';
import { preset, tricks } from './model.js';
import { simulations } from './simulations.js';
import { setupPhases, setupControls, legs, motorJoints, limits } from './setup.js';
import { conditionEditor } from './conditions.js';
import { momentumPlots } from './rider.js';
import { effortProfile } from './effort.js';
import { boardTrack } from './impacts.js';
import { channels } from './actuation.js';
import { stockStiffness, steering } from './trucks.js';

const $ = selector => document.querySelector(selector);
const icons = {UserRound, Github, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw, VolumeX, Volume2,
  ArrowUpFromLine, Crosshair, ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box};
const colors = ['var(--left)','var(--right)','var(--ink)'];
const descriptions = ['Jump clear while the board keeps rolling', 'Pop and level the board in the air',
  'Toe flick forward and down · heel-side roll', 'Heel flick forward and down · toe-side roll',
  'Rear foot heel-side · 180° frontside', 'Rear foot toe-side · 180° backside'];

function boardSounds(button) {
  let context,enabled=false,wheels;
  const buffers={}, active=new Set();
  function rolling(level) {
    if (level===(wheels?.level ?? 0)) return;
    const now=context.currentTime;
    if (!wheels) {
      const source=context.createBufferSource(), volume=context.createGain();
      source.buffer=buffers.roll;
      source.loop=true;
      volume.gain.value=0;
      source.connect(volume).connect(context.destination);
      source.start();
      wheels={source,volume,level:0};
    }
    const {source,volume}=wheels;
    const fade=level && wheels.level ? .04 : .012;
    const current=volume.gain.value;
    volume.gain.cancelScheduledValues(now);
    volume.gain.setValueAtTime(current,now);
    volume.gain.linearRampToValueAtTime(level,now+fade);
    wheels.level=level;
    if (!level) {
      source.stop(now+fade);
      wheels=null;
    }
  }
  function stop() {
    rolling(0);
    for (const source of active) source.stop();
    active.clear();
  }
  button.onclick=async ()=>{
    if (!enabled) {
      button.disabled=true;
      try {
        context??=new AudioContext();
        await context.resume();
        await Promise.all(['pop','land','roll'].map(async sound=>{
          if (buffers[sound]) return;
          const response=await fetch(`${import.meta.env.BASE_URL}${sound}.wav`);
          if (!response.ok) throw new Error(`Could not load ${sound}.wav`);
          buffers[sound]=await context.decodeAudioData(await response.arrayBuffer());
        }));
      } catch (error) {
        button.title=`Board sounds unavailable: ${error.message}`;
        return;
      } finally {
        button.disabled=false;
      }
    } else stop();
    enabled=!enabled;
    button.setAttribute('aria-pressed',String(enabled));
    button.title=enabled ? 'Mute board sounds' : 'Unmute board sounds';
    button.innerHTML=`<i data-lucide="${enabled?'volume-2':'volume-x'}"></i>`;
    createIcons({icons:{VolumeX,Volume2},root:button});
  };
  return {
    stop,
    get enabled() { return enabled; },
    advance({hits,rolls,unloaded},from,to) {
      const level=unloaded && to>=unloaded.start && to<unloaded.end ? unloaded.gain : 1;
      rolling(rolls.some(span=>span.start<=to && to<span.end) ? level : 0);
      for (const {time,sound} of hits) {
        if (from>=time || time>to) continue;
        const source=context.createBufferSource();
        source.buffer=buffers[sound];
        source.connect(context.destination);
        source.onended=()=>active.delete(source);
        active.add(source);
        source.start();
      }
    }
  };
}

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

function showPositions(contacts,hand,landed) {
  $('#position-label').textContent = landed ? 'Landing positions' : 'Takeoff positions';
  $('#estimates').innerHTML = contacts.map((foot,i) => {
    const offset = foot.z === 0 ? 'centered' : `${Math.round(Math.abs(foot.z)*1000)} mm ${foot.z*hand < 0 ? 'heel' : 'toe'} side`;
    return `<div class="estimate foot-label"><b>${i?'R':'L'}</b>
      ${Math.round(Math.abs(foot.x)*1000)/10} cm toward ${foot.x>0?'nose':'tail'} · ${offset}</div>`;
  }).join('');
}

function launchPeaks(model) {
  const released=!model.driveLost && model.motors.every(m=>m.off!==null && m.off<=model.finish);
  $('#launch-impulse').textContent=released ? `Net launch impulse: ${model.jumpImpulse.toFixed(1)} N·s` : 'Launch incomplete';
  $('#motor-peaks tbody').innerHTML=model.motors.map((motor,side)=>{
    const {off}=motor;
    // A limit stop can truncate the run before the motor peaks are known.
    const complete=off!==null && off<=model.finish;
    const peaks=motorJoints.map(key=>`<td>${complete ? motor[key].toFixed(1) : '—'}</td>`).join('');
    const release=off===null ? 'Loaded' : complete ? `${off} ms` : '—';
    return `<tr><th scope="row">${legs[side]} · ${side===model.lead?'front':'rear'}</th>${peaks}<td>${release}</td></tr>`;
  }).join('');
}

function reason({side,key,demand,limit,time,target,actual}) {
  if (target!==undefined) {
    const name=key==='depth' ? 'toe depth' : 'knee lead';
    return `Fixed ${name} missed · ${(1000*actual).toFixed(1)} vs ${Math.round(1000*target)} mm at ${time} ms`;
  }
  const unit=key.endsWith('Speed') ? 'rad/s' : 'N·m';
  return `${side} ${limits[key].toLowerCase()} · ${demand.toFixed(1)} > ${limit} ${unit} at ${time} ms`;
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

const joules=n=>`${n.toFixed(1)} J`;
const newtons=n=>`${Math.round(n)} N`;

function drawEffort(model) {
  const {snap,land,finish}=model, {energy}=model.joints;
  const {phases,transfer,takeoff,strike,stroke,caught,recovery,rolling,values,compressed,progress,min,max,step}=effortProfile(model);
  function cells(a,b) {
    return `<td>${joules(a)}</td><td>${joules(b)}</td><td>${joules(a+b)}</td>`;
  }
  $('#work-table tbody').innerHTML=phases.map(({name,start,end,part,left,right})=>
    `<tr title="${start}–${end} ms"${part?' class="part"':''}><th scope="row">${name}</th>${cells(left,right)}</tr>`).join('');
  $('#work-table tfoot').innerHTML=`<tr><th scope="row">Run total</th>${cells(energy(finish,0)-energy(0,0),energy(finish,1)-energy(0,1))}</tr>`;
  const spent=$('#spent');
  $('#handoff').hidden=!transfer;
  if (transfer) $('#handoff').textContent=`${transfer} ms transfer`;
  const [left,right,total]=$('#curve-key').querySelectorAll('b');
  $('#compressed').hidden=!compressed.length;
  const x=t=>37+285*progress(t);
  const y = n => 111 - (n-min)*100/(max-min);
  let svg = transfer ? `<rect x="${x(snap)}" y="6" width="${x(snap+transfer)-x(snap)}" height="105" fill="var(--transfer)"/>` : '';
  for (const {start,end} of compressed) {
    svg+=`<rect x="${x(start)}" y="6" width="${x(end)-x(start)}" height="105" fill="var(--wash)"/>`;
  }
  const bands=svg;
  let labelEdge=0;
  function label(t,name) {
    const halfWidth=name.length*3.5, at=Math.min(338-halfWidth,x(t));
    if (at-halfWidth<labelEdge) return;
    svg+=`<text x="${at}" y="0" text-anchor="middle">${name}</text>`;
    labelEdge=at+halfWidth+4;
  }
  if (takeoff) label(Math.min(snap,takeoff)/2,'Jump');
  if (transfer && takeoff>snap+transfer) label(snap+transfer,'Pop');
  if (strike>=0 && strike<caught) {
    const pulse=model.pulses.find(p=>p.strike && p.foot===model.lead);
    if (pulse) label(Math.min(caught,pulse.peak??(strike+pulse.start+pulse.width/2)),stroke);
  }
  if (caught<land) label(caught,recovery);
  if (rolling>land) {
    label((land+rolling)/2,'Landing');
    svg+=`<path d="M${x(land)} 5V111" stroke="#858585" stroke-dasharray="2 3"/>`;
  }
  for (let n=min;n<=max;n+=step) {
    svg += `<path d="M37 ${y(n)}H322" stroke="${n?'var(--line)':'#aaa'}" stroke-dasharray="${n?'3 3':'none'}"/><text x="29" y="${y(n)+4}" text-anchor="end">${n}</text>`;
  }
  const tick=t=>`<text x="${x(t)}" y="130" text-anchor="middle">${t}</text>`;
  let ticks=tick(0);
  let lastTick=x(0);
  for (let t=snap;t<land;t+=10) {
    const at=x(t);
    if (at-lastTick<28 || x(land)-at<31 || compressed.some(q=>t>q.start && t<q.end)) continue;
    ticks+=tick(t);
    lastTick=at;
  }
  if (x(finish)-x(land)>=31 && x(land)-lastTick>=28) ticks+=tick(land);
  if (finish) ticks+=tick(finish);
  svg+=ticks;
  const paths=['','',''];
  for (let j=0;j<values.length;j+=3) {
    const px=x(values[j]).toFixed(2), a=values[j+1], b=values[j+2];
    for (let i=0;i<3;i++) paths[i]+=`${j?'L':'M'}${px} ${y(i===0?a:i===1?b:a+b).toFixed(2)}`;
  }
  paths.forEach((path,i)=>{
    svg+=`<path d="${path}" fill="none" stroke="${colors[i]}" stroke-width="${i===2?1.7:2.2}" stroke-linejoin="round" stroke-dasharray="${i===1?'5 3':'none'}"/>`;
  });
  if (!finish) svg+=`<circle cx="${x(0)}" cy="${y(values[1]+values[2])}" r="3" fill="${colors[2]}"/>`;
  $('#chart').innerHTML = `<svg role="img" aria-label="Downward foot force in newtons over elapsed milliseconds" viewBox="0 -13 340 149">${svg}<path id="cursor" d="M0 5V111" stroke="var(--ink)" stroke-dasharray="3 2"/></svg>`;
  const cursor = $('#cursor');
  return {x,bands,ticks,seek(t,f) {
    cursor.setAttribute('transform',`translate(${x(t)},0)`);
    left.textContent=newtons(f.left);
    right.textContent=newtons(f.right);
    total.textContent=newtons(f.left+f.right);
    spent.textContent=`${joules(energy(t,0)+energy(t,1))} so far`;
  }};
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
  const phases = [[0,'Jump',`${m.lead ? 'Right' : 'Left'} foot leads the shared push. Both feet drive the skater upward.`,m.driveTime]];
  if (pop) {
    phases.push([m.snap,'Transfer',`${guide.side} foot unloads as the ${pop.side} foot snaps. ${m.overlap} ms of overlap.`,m.snap+m.overlap/2]);
    const popAction=m.trick>=4 ? `Keep the ${pop.side} knee bent. Push the tail down before sweeping it sideways.` :
      `The ${pop.side} foot snaps the ${m.end>0?'nose':'tail'} down as the ${guide.side} foot lifts.`;
    phases.push([m.snap+m.overlap,'Pop',popAction]);
    if (m.strike >= 0) {
      const pulse = m.pulses.find(p=>p.strike && !m.feet[p.foot].pop);
      if (m.trick>=4) {
        const f=m.at(m.strike+pulse.width/2);
        const push=foot=>{
          const force=f[`${foot.side}ForceZ`]*m.settings.hand;
          return force ? `${foot.side} toward the ${force>0?'toe':'heel'} side` : `no sideways ${foot.side} push`;
        };
        phases.push([Math.round(m.strike),'Shove',`As the wood rebounds: ${push(pop)}, ${push(guide)}.`,Math.round(m.strike+pulse.width/2)]);
        if (m.level!==null && (m.catchTime===null || m.level<m.catchTime)) {
          const turn=Math.round(Math.abs(m.at(m.level).yaw)*180/Math.PI);
          phases.push([m.level,'Level',`Deck passes through level at ${turn}° of turn. ${pop.side} foot finishes the scoop and clears the rail.`]);
        }
      } else if (pulse?.onset!==undefined) {
        const {peak,onset,width}=pulse;
        const contact=pulse.motor ? `${m.tail.loaded} ms loaded` : `${width.toFixed(1)} ms drive`;
        const detail=peak===undefined ? 'No guide pressure.' :
          `${guide.side} toe · ${contact} · ${newtons(m.at(peak)[guide.side])} down at peak (${peak} ms).`;
        phases.push([Math.round(onset),'Flick',detail,peak]);
        phases.push([Math.round(m.strike),'Strike',`The tail hits the ground at ${m.strike} ms.`]);
      } else if (pulse) {
        const action=m.trick===3 ? 'flicks off the heel' : 'slides up the kick on its outside edge';
        const peak=Math.round(m.strike+pulse.start+pulse.width/2);
        phases.push([Math.round(m.strike),'Strike',`The ${guide.side} foot ${action} · ${newtons(m.at(peak)[guide.side])} down at mid-stroke.`,peak]);
      }
      if (m.trick===1) {
        for (const p of [...m.pulses,...(m.catchTime===null ? [] : m.returns)]) {
          if (!p.strike || p===pulse || p===m.returns[0] || !p.force[1]) continue;
          const start=Math.round(m.strike+p.start), stop=Math.round(m.strike+p.start+p.width);
          const peak=Math.round(m.strike+p.start+p.width/2);
          if (peak>=m.land) continue;
          const side=m.feet[p.foot].side;
          phases.push([start,`${p.foot ? 'Right' : 'Left'} pressure`,
            `${start}–${stop} ms · ${newtons(m.at(peak)[side])} down at peak.`,peak]);
        }
      }
      if (m.catchTime!==null) {
        const t=Math.round(m.catchTime);
        if (m.trick===1) {
          const [rear]=m.returns;
          const peak=Math.round(m.catchTime+rear.width/2);
          let bone=t;
          if (m.level!==null && m.level<t) {
            phases.push([m.level,'Level',`${guide.side} foot slides up the kick. The deck passes through level.`]);
            // The kick tips the nose down before rear pressure begins.
            // Leave Level as soon as the displayed pitch is no longer 0°.
            bone=m.level+1;
            while (bone<t && m.at(bone).pitch*m.end<Math.PI/360) bone++;
          }
          phases.push([bone,'Bone',`${guide.side} leg extends along the kick, sole on the grip. ${relativeOffset(m.at(peak))}.`,peak]);
          if (peak+1<m.land) phases.push([peak+1,'Back drag',`${pop.side} foot pulls back on its outside edge. ${newtons(m.at(peak)[pop.side])} down at peak.`,Math.min(Math.round(m.catchTime+rear.width*.75),m.land)]);
        } else {
          const [first,second]=m.returns, foot=m.feet[first.foot], other=m.feet[1-first.foot];
          const lag=second?.grip ? second.grip.plant-t : null;
          const detail=lag===null ? `${other.side} foot misses the rail.` :
            `${other.side} foot follows ${lag} ms later for ${second.width.toFixed(1)} ms.`;
          const inspect=t+Math.floor(Math.min(lag??first.width,first.width)/2);
          phases.push([t,'Catch',`${foot.pop?'Back':'Front'} (${foot.side}) foot brakes for ${first.width.toFixed(1)} ms. ${detail}`,inspect]);
        }
      }
    } else phases.push([m.snap+m.popWidth,'Release','No wood strike. No guide stroke.']);
  } else {
    phases.push([m.release, 'Lift off', 'Both feet leave the board. The wheels stay on the ground.']);
    phases.push([Math.round((m.release+m.land)/2), 'Clear', 'The unloaded deck keeps rolling under the jump.']);
  }
  if (m.trick===1 || m.trick===2) phases.sort((a,b)=>a[0]-b[0]);
  const label = m.requested ? (m.conditionMiss ? 'Condition missed' : 'Joint limit') :
    bite!==null && bite<=m.land ? 'Wheel bite' : !pop ? 'Rolling' : !m.airborne ? 'No launch' : m.inFlight ? 'Still airborne' : m.wheels ? 'Wheel contact' : 'Deck contact';
  if (m.requested) {
    while (phases.length && phases.at(-1)[0]>=m.finish) phases.pop();
    phases.push([m.finish,label,reason(m.conditionMiss ?? m.joints.first)]);
  } else if (m.driveLost!=null && m.driveLost<=m.finish) {
    while (phases.length && phases.at(-1)[0]>m.finish) phases.pop();
    phases.push([m.finish,'No launch','A shoe lost support before the push was complete.']);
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
  const metrics=[label,angle(m.roll),angle(m.pitch),angle(m.yaw),`${Math.round(m.height*100)} cm`,`${m.airPeak.toFixed(2)} N`];
  $('#response').querySelectorAll('strong').forEach((cell,i)=>cell.textContent=metrics[i]);
  $('#sequence').innerHTML = phases.map(([t,label,detail]) => `<button><span>${label}</span><time>${t} ms</time><p>${detail}</p></button>`).join('');
  Array.from($('#sequence').children).forEach((b,i) => {
    const [start,,,peak] = phases[i];
    if (peak !== undefined) b.title = `Inspect motion at ${Math.min(peak,m.finish)} ms`;
    b.onclick = () => seek(peak ?? start);
  });
  $('#marks').innerHTML = phases.filter(([t])=>t>0 && t<m.finish).map(([t]) => `<b style="left:${100*t/m.finish}%"></b>`).join('');
  const last = m.at(m.land);
  $('#run-info').textContent = `${tricks[m.trick]}. Nose first, ${Math.abs(last.x).toFixed(2)} m along track, ${Math.hypot(last.vx,last.vz).toFixed(2)} m/s horizontal speed at ${m.land} ms. Estimated skater effort through ${m.land} ms: ${joules(m.joints.energy(m.land,0)+m.joints.energy(m.land,1))}.`;
  let previous=-1;
  return (ms,f) => {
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
  selectCamera(0);
  const displays = ['Skater','Legs','Feet'];
  const selectDisplay = buttonGroup('#display', displays, i => setDisplay(displays[i]));
  const skater = $('#display button'), displayStatus = $('#display-status');
  let displayRequest = 0;
  selectDisplay(displays.indexOf('Feet'));
  let trick = 2;
  let settings = preset(trick);
  let view, recording, goofy=false;
  buttons('#stance',['Regular','Goofy'],i=>{
    if (goofy===Boolean(i)) return;
    goofy=Boolean(i);
    if (recording) present(recording,'#stance');
    else {
      controls();
      showTakeoff();
    }
  })(0);
  const times=new Float64Array(tricks.length), setups=[], drafts=[];
  const nav=$('#tricks'), loading=$('#loading');
  const selectTrick=buttonGroup('#tricks',tricks,changeTrick,pictogram);
  selectTrick(trick);
  $('h1').textContent=tricks[trick];
  $('#description').textContent=descriptions[trick];
  $('#curve-key').innerHTML=['Left','Right','Total'].map((label,i)=>`<span style="color:${colors[i]}">${label}<b></b></span>`).join('');
  const cameraControls=document.querySelectorAll('#camera button, #obstacle-opacity');
  const playbackControls=document.querySelectorAll('#display button, #feet, #vectors, #play, #reset, #time, #preview, #passage, #clearance');
  for (const control of cameraControls) control.disabled=true;
  for (const control of playbackControls) control.disabled=true;
  createIcons({icons});
  $('#notes').onclick = () => $('dialog').showModal();
  $('#proof').textContent=`The default (${stockStiffness} N·m/rad) is the softest 5 N·m/rad step that avoids bite when both feet brake a hippie jump straight down on the same rail, one over each truck. Both rails are tested without pressure shifts or sideways shoe forces. The board can still tip: the rail is outside the wheels.`;
  $('#stock').textContent=`Default: ${stockStiffness} N·m/rad`;
  const simulate=simulations();
  function showSolve(target) {
    loading.textContent=`Solving ${tricks[target]}…`;
    loading.hidden=false;
  }
  const panel=$('#rider-panel'), editor=$('#setup');
  function inspect(flick,time) {
    // On narrow screens the rider readouts expand above the editor.
    // Keep the selected control under the pointer when changing views.
    const top=panel.hidden===flick ? editor.getBoundingClientRect().top : null;
    setDisplay(flick ? 'Legs' : 'Feet');
    if (time!=null) skip(time);
    if (!flick && $('#feet').getAttribute('aria-pressed')==='false') $('#feet').click();
    view.setView(flick ? 'Side' : 'Top');
    if (top!==null) window.scrollBy(0,editor.getBoundingClientRect().top-top);
  }
  const conditions=conditionEditor(()=>edited('#conditions'),inspect);
  const renderer=import('./view.js').then(async ({createView})=>{
    view=await createView($('canvas'), name=>selectCamera(views.indexOf(name)));
    view.setConditions(conditions.draw);
    for (const [id,show] of [['#feet',view.showFeet],['#vectors',view.showPushes],['#com',view.showCOM]]) {
      const button=$(id);
      button.onclick=()=>{
        const value=button.getAttribute('aria-pressed')!=='true';
        button.setAttribute('aria-pressed',value);
        show(value);
      };
    }
    for (const control of cameraControls) control.disabled=false;
  });
  let model, curve, phase, momenta, frame = 0, ms = 0, previous, landed=false;
  const slider = $('#time');
  const sounds=boardSounds($('#sound'));
  let track;
  const sample={};
  function seek(value,refresh=false) {
    ms = Math.min(value, model.finish);
    times[model.trick]=ms;
    const onDeck=!!model.landing && ms>=model.land;
    if (refresh || landed!==onDeck) {
      landed=onDeck;
      if (landed) showPositions(model.landing.feet,model.landing.hand,true);
      else showPositions(model.feet,model.settings.hand,false);
    }
    slider.value = Math.round(ms);
    slider.style.setProperty('--progress', `${100*ms/Math.max(1,model.finish)}%`);
    $('#elapsed').textContent = (ms/1000).toFixed(2);
    model.at(ms,sample);
    curve.seek(ms,sample);
    if (!panel.hidden) momenta(ms);
    phase(ms,sample); view.seek(ms);
  }
  function tick(now) {
    const from=ms;
    seek(ms + Math.max(0,now-previous)*Number($('#speed').value));
    if (sounds.enabled) sounds.advance(track??=boardTrack(model),from,ms);
    previous = now;
    if (ms >= model.finish) playing(false);
    else frame = requestAnimationFrame(tick);
  }
  function playing(value) {
    cancelAnimationFrame(frame);
    if (!value) sounds.stop();
    previous = performance.now();
    frame = value ? requestAnimationFrame(tick) : 0;
    $('#play').setAttribute('aria-label', value ? 'Pause' : 'Play');
    $('#play').innerHTML = `<i data-lucide="${value?'pause':'play'}"></i>`;
    createIcons({icons:{Play,Pause},root:$('#play')});
  }
  function skip(t,refresh=false) { playing(false); seek(t,refresh); }
  function showTakeoff() {
    // Preset offsets are toe-relative in both stances. Only the left/right
    // order changes; pending edits aren't part of the submitted takeoff.
    const {feet,hand}=setups[trick];
    showPositions(goofy ? feet.toReversed() : feet,hand,false);
  }
  function changeTrick(target) {
    // Preserve local foot and impulse edits. A size change needs a new
    // stance; the shared rider and environment inputs always travel along.
    if (target===trick) {
      if (!recording) setup(trick,setups[trick]);
      return;
    }
    const saved=setups[target], applied=setups[trick];
    const next=saved?.shoe===applied.shoe ? {...saved} : preset(target,applied.shoe);
    for (const key of [...channels,'stiffness','carve','air','wind','crosswind']) next[key]=applied[key];
    setup(target,next);
  }
  // Playback can cross a phase boundary while a slider is being dragged.
  // Only explicit setup navigation changes which inputs are on screen.
  let step, renderLanding, boundSettings, boundGoofy;
  function showPhase(next,focus=false) {
    if (step) $(`#${step.id}`).hidden=true;
    step=next;
    $(`#${step.id}`).hidden=false;
    $('#phase-cue').textContent=step.cue;
    conditions.show(step.id);
    if (step.id==='landing') renderLanding(model);
    if (!focus || !model) return;
    const time=step.time(model);
    if (step.id==='roll-in' || step.id==='landing') inspect(false,time);
    else if (step.id==='guide' && conditions.time!=null) inspect(true,conditions.time);
    else if (time!=null && time<=model.finish) skip(time);
  }
  function controls(switching=false) {
    if (boundSettings!==settings || boundGoofy!==goofy) {
      renderLanding=setupControls(settings,trick,goofy,edited);
      boundSettings=settings;
      boundGoofy=goofy;
    }
    conditions.setup(settings,model);
    if (!step || switching) {
      const phases=setupPhases[trick];
      const select=buttons('#phases',phases.map(p=>p.name),i=>showPhase(phases[i],true));
      const index=Math.max(0,phases.findIndex(p=>p.id===step?.id));
      select(index);
      showPhase(phases[index]);
    } else {
      conditions.show(step.id);
      if (step.id==='landing') renderLanding(model);
    }
  }
  const solve=$('#solve'), solveStatus=$('#solve-status');
  const stance=$('#optimize-stance'), stanceStatus=$('#stance-status');
  const launch=$('#optimize-launch'), launchStatus=$('#launch-status');
  function updateActions() {
    const busy=nav.hasAttribute('aria-busy');
    fit.disabled=stance.disabled=launch.disabled=busy || !recording;
    solve.disabled=busy || !recording || !drafts[trick];
    solveStatus.textContent=busy ? 'Solving…' : drafts[trick] ? 'Pending edits' : '';
  }
  function edited(group) {
    drafts[trick]={settings,group};
    fitStatus.textContent=stanceStatus.textContent=launchStatus.textContent='';
    updateActions();
  }
  solve.onclick=()=>setup(trick,structuredClone(settings),drafts[trick]);
  stance.onclick=()=>setup(trick,structuredClone(settings),drafts[trick],'stance');
  launch.onclick=()=>setup(trick,structuredClone(settings),drafts[trick],'launch');
  $('#air').onchange=e=>{ settings.air=e.target.checked; $('#wind').hidden=!settings.air; edited(); };
  $('#activation').onchange=e=>{ settings.conditions.activation=e.target.checked; edited(); };
  $('#revert').onclick=()=>{
    settings=preset(trick);
    controls();
    if (model) view.seek(ms);
    edited();
  };
  // Test the same inputs, in ascending order: changing the stiffness can
  // change the pop and catch, so successful landings are not monotonic.
  const fit=$('#fit'), fitStatus=$('#fit-status');
  let request=0;
  fit.onclick=async()=>{
    const original=++request, draft=drafts[trick];
    fit.disabled=true;
    fitStatus.textContent='Testing landings…';
    const candidate={...settings};
    for (let k=5;k<=400;k+=5) {
      candidate.stiffness=k;
      const supported=await simulate(trick,candidate,'spring');
      if (request!==original || draft!==drafts[trick]) return;
      if (supported) {
        const slider=$('#bushings input');
        slider.value=k;
        slider.oninput();
        solve.click();
        fitStatus.textContent=`Softest tested for this run: ${k} N·m/rad.`;
        return;
      }
    }
    if (original===request) {
      fit.disabled=false;
      fitStatus.textContent='No supported landing with 1 mm clearance in this range.';
    }
  };
  const preview=$('#preview'), capacity=$('#capacity');
  preview.onchange=()=>present(recording);
  capacity.onclick=()=>{
    const t=(model.conditionMiss ?? model.joints.first).time;
    if (!preview.checked) {
      preview.checked=true;
      present(recording);
    }
    setDisplay('Legs');
    skip(t);
  };
  async function setup(target,inputs,draft,action='solve') {
    const id=++request, search=action!=='solve';
    const status=action==='stance' ? stanceStatus : launchStatus;
    fitStatus.textContent=stanceStatus.textContent=launchStatus.textContent='';
    if (search) status.textContent=action==='stance' ? 'Comparing takeoff stances…' : 'Comparing launch efforts…';
    nav.setAttribute('aria-busy','true');
    updateActions();
    showSolve(target);
    try {
      const [result]=await Promise.all([simulate(target,inputs,action),renderer]);
      if (id!==request || (search && draft!==drafts[target])) return;
      if (search) {
        if (!result) {
          status.textContent=`No tested ${action} cleared and rolled away within grip and joint limits.`;
          return;
        }
        const {initialEnergy,energy}=result;
        inputs=result.settings;
        settings=structuredClone(inputs);
        status.textContent=initialEnergy===null ? `Supported roll-away · ${joules(energy)}` :
          initialEnergy===energy ? `Current ${action} was best · ${joules(energy)}` :
          `Estimated effort: ${joules(initialEnergy)} → ${joules(energy)}`;
      }
      const switching=target!==trick;
      setups[target]=inputs;
      // Edits made while the worker was running belong to the next solve.
      if (draft===drafts[target]) drafts[target]=undefined;
      if (switching) {
        trick=target;
        settings=drafts[trick]?.settings ?? structuredClone(inputs);
      }
      const first=!recording;
      present(search ? result.model : result,search ? undefined : draft?.group,switching);
      if (first) {
        for (const control of playbackControls) control.disabled=false;
        $('#engine').textContent='WebGPU · WebAssembly';
        $('.player').removeAttribute('data-initializing');
        $('#solution').removeAttribute('aria-busy');
      }
    } catch (error) {
      if (id===request) {
        if (!recording) return unavailable(error);
        if (search) status.textContent='';
        displayStatus.textContent=`Could not simulate ${tricks[target]}: ${error.message}`;
      }
    } finally {
      if (id===request) {
        loading.hidden=!!recording;
        nav.removeAttribute('aria-busy');
        updateActions();
      }
    }
  }
  function present(result,group,switching=false) {
    recording=result;
    const bounded=goofy ? result.goofy : result;
    model=preview.checked && bounded.requested ? bounded.requested : bounded;
    track=null;
    controls(switching);
    launchPeaks(model);
    const activity=$('#drive-activity');
    activity.hidden=!model.driveRecruitment?.every(a=>a && a.time<=model.finish);
    if (!activity.hidden) {
      const sides=model.driveRecruitment.map(a=>`${Math.round(100*a.extension)}% / ${Math.round(100*a.flexion)}%`);
      activity.textContent=`Knee extension / flexion at transfer · left ${sides[0]} · right ${sides[1]}`;
    }
    const limit=model.conditionMiss ?? model.joints.first;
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
    $('#duration').textContent = (model.finish/1000).toFixed(2);
    slider.max = model.finish;
    view.setup(model,selectTrick);
    curve = drawEffort(model);
    momenta=null;
    if (!panel.hidden) prepareRider();
    phase = breakdown(model,skip);
    if (group==='#stance') return seek(ms,true);
    if (switching) return skip(times[trick],true);
    if (group==='#bushings') return skip(model.trucks.time,true);
    if (group==='#landing-positions') return skip(model.landing ? model.land : model.finish,true);
    if (group==='#conditions' && conditions.time!=null) return skip(conditions.time,true);
    skip(step.time(model)??0,true);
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
    if (name==='Skater' && !view.hasSkater) {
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
    $('#com').hidden=panel.hidden;
    if (!panel.hidden) {
      if (!momenta) prepareRider();
      momenta(ms);
    }
  }
  $('#expand').onclick = () => document.fullscreenElement ? document.exitFullscreen() : $('.player').requestFullscreen();
  // Keep the initial submission separate from edits made while it runs.
  setups[trick]=structuredClone(settings);
  showTakeoff();
  controls();
  await setup(trick,setups[trick]);
}
function unavailable(error) {
  $('#solution').removeAttribute('aria-busy');
  $('#loading').textContent = error.message;
  $('#engine').textContent = 'Unavailable';
  $('#sequence').textContent='No recording available.';
  console.error(error);
}
init().catch(unavailable);
