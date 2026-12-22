import '@fontsource-variable/inter';
import './style.css';
import { createIcons, UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box } from 'lucide';
import { loadModel, tricks, stances, surfaces } from './model.js';
import { createView } from './view.js';

const $ = selector => document.querySelector(selector);
const icons = {UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box};
const colors = ['#6b4af3','#f57632'];
const descriptions = ['Jump clear while the board keeps rolling', 'Pop and level the board in the air',
  '360° flip toward the heel side', '360° flip toward the toe side',
  '180° frontside rotation', '180° backside rotation'];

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

function buttons(selector, labels, onClick, prefix = () => '') {
  const group = $(selector);
  group.innerHTML = labels.map((label,i) => `<button>${prefix(i)}${label}</button>`).join('');
  const select = value => Array.from(group.children).forEach((button,i) => button.setAttribute('aria-pressed', i === value));
  Array.from(group.children).forEach((button,i) => {
    button.onclick = () => { select(i); onClick(i); };
  });
  return select;
}

function drawForces(model) {
  $('#estimates').innerHTML = model.feet.map((foot,i) => {
    const offset = foot.z === 0 ? 'centered' : `${Math.round(Math.abs(foot.z)*100)} cm ${foot.z < 0 ? 'heel' : 'toe'} side`;
    return `<div class="estimate" style="--color:${colors[i]}"><div class="foot-label"><b>${i?'R':'L'}</b>${i?'Right':'Left'} foot</div>
      <strong>${Math.round(foot.peak)} <span>N</span></strong>
      <span>${Math.round(Math.abs(foot.x)*100)} cm toward ${foot.x>0?'nose':'tail'} · ${offset}</span><span>at ${foot.time} ms</span></div>`;
  }).join('');
  const limit = Math.ceil(Math.max(...model.feet.flatMap(f => [f.peak,f.snap]))/200)*200;
  const maxTime = Math.ceil(model.release/50)*50;
  const x = t => 37 + 285*t/maxTime;
  const y = n => 111 - n*100/limit;
  const sample = {};
  let svg = '';
  for (let i = 0; i <= 2; i++) {
    const n = limit*i/2;
    svg += `<path d="M37 ${y(n)}H322" stroke="#e2e4ee" stroke-dasharray="${i?'3 3':'none'}"/><text x="29" y="${y(n)+4}" text-anchor="end">${n}</text>`;
  }
  for (let t = 0; t <= maxTime; t += 100) svg += `<text x="${x(t)}" y="130" text-anchor="middle">${t}</text>`;
  model.feet.forEach((foot,i) => {
    let path = '';
    for (let t = 0; t <= model.release; t += 2) path += `${t?'L':'M'}${x(t).toFixed(1)} ${y(model.at(t,sample)[foot.side]).toFixed(1)}`;
    path += `L${x(model.release)} 111H322`;
    svg += `<defs><linearGradient id="fill${i}" x2="0" y2="1"><stop stop-color="${colors[i]}" stop-opacity=".19"/><stop offset="1" stop-color="${colors[i]}" stop-opacity=".01"/></linearGradient></defs>
      <path d="${path}H37Z" fill="url(#fill${i})"/><path d="${path}" fill="none" stroke="${colors[i]}" stroke-width="2.3" stroke-linejoin="round"/>
      <circle cx="${x(foot.time)}" cy="${y(foot.peak)}" r="3.7" fill="${colors[i]}" stroke="white" stroke-width="1.5"/>`;
  });
  $('#chart').innerHTML = `<svg role="img" aria-label="Modeled downward force through takeoff" viewBox="0 0 337 136">${svg}<path id="cursor" d="M0 5V111" stroke="#55546a" stroke-dasharray="3 2"/></svg>`;
  const cursor = $('#cursor');
  return t => {
    cursor.style.display = t > maxTime ? 'none' : '';
    cursor.setAttribute('transform', `translate(${x(t)},0)`);
  };
}

function breakdown(m, seek) {
  const side = m.end > 0 ? 'left' : 'right';
  const end = m.end > 0 ? 'nose' : 'tail';
  const guide = m.end > 0 ? 'right' : 'left';
  const pop = m.feet[m.end > 0 ? 0 : 1];
  const spin = Math.abs(m.spinImpulse).toFixed(1);
  const phases = [[0, 'Load', `Build pressure under both feet. Peak load at ${m.feet[0].time} ms.`]];
  if (m.end) {
    phases.push([m.snap, 'Pop', `Snap the ${end} with the ${side} foot. ${Math.round(pop.snap)} N peak over ${m.release-m.snap} ms.`]);
    const action = m.trick === 1 ? ['Level', `Guide the raised end with the ${guide} foot (${m.guideImpulse.toFixed(1)} N·s).`]
      : m.trick < 4 ? ['Flick', `Flick the ${guide} foot off the ${m.trick === 2 ? 'heel' : 'toe'} edge (${spin} N·s equivalent).`]
      : ['Scoop', `Sweep the ${end} ${m.feet[m.end > 0 ? 0 : 1].z > 0 ? 'toe' : 'heel'} side against the ${guide} foot (${spin} N·s).`];
    phases.push([m.release,...action]);
  } else {
    phases.push([m.release, 'Lift off', 'Release both feet together. The wheels stay on the ground.']);
    phases.push([Math.round((m.release+m.land)/2), 'Clear', 'The unloaded deck keeps rolling under the jump.']);
  }
  phases.push([m.land, 'Land', m.end ? `Wheels touch down after ${m.land-m.release} ms in the air.` : 'Both feet return to the rolling deck.']);
  $('#sequence').innerHTML = phases.map(([t,label,detail]) => `<button><span>${label}</span><time>${t} ms</time><p>${detail}</p></button>`).join('');
  Array.from($('#sequence').children).forEach((b,i) => { b.onclick = () => seek(phases[i][0]); });
  $('#marks').innerHTML = phases.slice(1,-1).map(([t]) => `<b style="left:${100*t/m.land}%"></b>`).join('');
  const last = m.at(m.land);
  $('#run-info').textContent = `${tricks[m.trick]} · ${stances[m.stance]} · ${surfaces[m.surface]}. ${m.direction === 1 ? 'Nose' : 'Tail'} first, ${Math.abs(last.x).toFixed(2)} m traveled, ${last.speed.toFixed(2)} m/s at landing. Final roll ${(last.roll*180/Math.PI).toFixed(1)}°, pitch ${(last.pitch*180/Math.PI).toFixed(1)}°, yaw ${(last.yaw*180/Math.PI).toFixed(1)}°. Preparatory impulse above baseline: ${m.jumpImpulse.toFixed(1)} N·s.`;
  return ms => {
    const active = phases.findLastIndex(([t]) => ms >= t);
    Array.from($('#sequence').children).forEach((b,i) => b.classList.toggle('active', i===active));
  };
}

async function init() {
  const views = ['3D','Side','Top'];
  const selectCamera = buttons('#camera', views, i => view.setView(views[i]), i => i ? '' : '<i data-lucide="box"></i>');
  let trick = 2, stance = 0, surface = 0;
  buttons('#tricks',tricks,i => { trick = i; setup(); },pictogram)(trick);
  buttons('#stance',stances,i => { stance = i; setup(); })(stance);
  buttons('#surface',surfaces,i => { surface = i; setup(); },() => '<span></span>')(surface);
  createIcons({icons});
  $('#notes').onclick = () => $('dialog').showModal();
  const [simulate, view] = await Promise.all([
    fetch('/physics.wasm').then(res => res.arrayBuffer()).then(loadModel),
    createView($('canvas'), name => selectCamera(views.indexOf(name))),
  ]);
  let model, curve, phase, frame = 0, ms = 0, previous;
  const slider = $('#time');
  function seek(value) {
    ms = Math.min(value, model.land);
    slider.value = Math.round(ms);
    slider.style.setProperty('--progress', `${100*ms/model.land}%`);
    $('#elapsed').textContent = (ms/1000).toFixed(2);
    curve(ms); phase(ms); view.seek(ms);
  }
  function tick(now) {
    seek(ms + Math.max(0,now-previous)*Number($('#speed').value));
    previous = now;
    if (ms >= model.land) playing(false);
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
  function skip(t) { playing(false); seek(t); }
  function setup() {
    model = simulate(trick, stance, surface);
    $('h1').textContent = tricks[trick];
    $('#description').textContent = descriptions[trick];
    $('#duration').textContent = (model.land/1000).toFixed(2);
    slider.max = model.land;
    view.setup(model);
    curve = drawForces(model);
    phase = breakdown(model,skip);
    skip(0);
  }
  $('#play').onclick = () => {
    if (ms === model.land) seek(0);
    playing(!frame);
  };
  $('#reset').onclick = () => skip(0);
  slider.oninput = () => skip(Number(slider.value));
  $('#feet').onclick = e => {
    const value = e.currentTarget.getAttribute('aria-pressed') !== 'true';
    e.currentTarget.setAttribute('aria-pressed',value);
    view.showFeet(value);
  };
  $('#expand').onclick = () => document.fullscreenElement ? document.exitFullscreen() : $('.player').requestFullscreen();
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
