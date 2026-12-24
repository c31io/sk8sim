import '@fontsource-variable/inter';
import { Quaternion, Vector3 } from 'three/webgpu';
import { createStage } from '../src/view.js';
import { loadModel, tricks } from '../src/model.js';

// Cards and action share a single solved take. Card portraits are still
// poses with an independent camera move, never extra playback of a trick.
const edit=[
  {trick:0,seconds:3.3,chapter:'01   /   BODY SIMULATION',title:['Balance in','motion.'],
    lines:['The solver checks joint angles, speed','and torque every millisecond.']},
  {trick:0,speed:1},
  {trick:1,seconds:3.3,chapter:'02   /   SKATEBOARD SIMULATION',title:['From pop','to impact.'],
    lines:['Shoe pressure, wheel contact and air','resistance shape the board’s path.']},
  {trick:1,speed:.25},
  {trick:2,seconds:3.3,chapter:'03   /   CO-OPTIMIZATION',title:['Two bodies.','One solve.'],
    lines:['The solver fits the skater’s motion and','foot pressure together to clear the decks.']},
  {trick:2,speed:.5},
  {trick:4,seconds:3,chapter:'04   /   GRAPHICS',title:['Light and','fabric.'],
    lines:['WebGPU renders the moving rig. Hair','and cloth react to motion and airflow.']},
  {trick:4,speed:.5},
  {trick:5,seconds:2,chapter:'05   /   NEXT UP',title:['More tricks','to come.']},
  {trick:5,speed:1},
  {trick:3,speed:1,ride:true},
  {seconds:4}
];
const clamp=x=>Math.max(0,Math.min(1,x));
const ease=x=>clamp(x)**2*(3-2*clamp(x));
const rad=Math.PI/180;
const ink='#17182c', violet='#6244ed', lilac='#b9acff', paper='#f4f4ff';

// All distances are metres in the deck-tracking frame. Azimuth 0 is a
// toe-side broadside. Positive azimuth looks back from ahead of the nose.
function follow(model,t,f,crown) {
  const {trick,land,strike,catchTime,landing,finish}=model;
  const p=ease(t/landing.rolling), mid=(crown+f.y)/2;
  const air=(start,peak,out,end)=>ease((t-start)/(peak-start))*ease((end-t)/(end-out));
  switch (trick) {
    case 0: { // Track the gate broadside; keep the rolling board in frame.
      const clear=air(90,model.obstacle.time,model.obstacle.time,land+60);
      return [34-27*p,11-7*clear,1.87+.51*clear,mid+.045,.26-.49*p];
    }
    case 1: { // Low tail dolly, rising with the bone and pulling out to land.
      const pop=air(0,strike,strike+25,model.catchTime+40);
      const tuck=air(strike,model.catchTime,model.obstacle.time,land);
      return [-37+55*p,12-9*pop+4*tuck,1.83-.69*pop-.14*tuck,mid*(1-pop)+(f.y+.25)*pop,.14-.29*p];
    }
    case 2: { // Dive below the flick to show grip, underside, then rear catch.
      const flip=air(40,strike+30,catchTime-40,land+50);
      return [33-57*p,22-29*flip,1.8-.87*flip,mid*(1-flip)+(f.y+.12)*flip,.08-.17*p];
    }
    case 4: { // Crane upward across the frontside turn, against its yaw.
      const turn=air(110,strike+120,catchTime-65,land+110);
      const crane=air(50,strike+80,strike+110,catchTime+30);
      return [44-78*p,11+24*crane,1.86-.64*turn,mid-.27*turn,.10-.20*p];
    }
    case 5: { // High trailing angle descends toward the incoming truck.
      const catchIn=air(strike-80,catchTime,catchTime,land+100);
      return [-45+56*p,40-34*p,1.94-.56*catchIn,mid-.29*catchIn,.18-.29*p];
    }
    case 3: { // Lead the heel from the nose, then let the rider pass the lens.
      const heel=air(55,strike+55,catchTime-25,land+60);
      const ride=ease((t-landing.rolling)/(finish-landing.rolling));
      return [48-35*p-39*ride,10+12*heel-4*ride,1.85-.64*heel+.31*ride,mid-.36*heel,.18-.13*p-.92*ride];
    }
  }
}

export async function studio(width) {
  const height=width*9/16;
  const source=document.createElement('canvas');
  const [stage,simulate]=await Promise.all([
    createStage(source),
    fetch('/physics.wasm').then(r=>r.arrayBuffer()).then(loadModel)
  ]);
  const actor=await stage.loadSkater();
  stage.setSize(width,height);
  stage.centerline.visible=false;
  const {camera,board,soles}=stage;
  const canvas=document.createElement('canvas');
  canvas.width=width; canvas.height=height;
  const ctx=canvas.getContext('2d',{alpha:false});
  ctx.scale(width/1920,width/1920);
  const mark=new Image();
  mark.src='/mark.svg';
  await Promise.all([mark.decode(),document.fonts.load('800 110px "Inter Variable"')]);
  const wash=ctx.createRadialGradient(930,455,60,960,540,1180);
  wash.addColorStop(0,'#fcfcff'); wash.addColorStop(1,'#dcdff8');
  const night=ctx.createLinearGradient(0,0,1920,1000);
  night.addColorStop(0,'#12132a'); night.addColorStop(.52,'#201d40'); night.addColorStop(1,'#342771');
  const sample={},screenUp=new Vector3(),inverse=new Quaternion();
  const legend=ctx.createRadialGradient(200,86,100,200,86,425);
  legend.addColorStop(0,'#f5f6ffff'); legend.addColorStop(1,'#f5f6ff00');
  let shot,model,frames,step;
  function prepare(index,fps) {
    shot=edit[index];
    const {trick,speed,seconds,ride}=shot;
    if (trick!==undefined && model?.trick!==trick) {
      model=simulate(trick);
      if (!model.landing || model.joints.first || model.trucks.bite!==null || model.balanceLost!==undefined)
        throw new Error(`Cannot film an incomplete ${tricks[trick]}`);
      actor.setup(model,0);
      for (const sole of soles) sole.scale.setScalar(model.settings.shoe);
    }
    if (seconds) frames=Math.round(seconds*fps);
    else {
      step=1000*speed/fps;
      // Include compression, cut before the first roll-away sample.
      const last=ride ? model.finish : model.landing.rolling-1;
      frames=1+Math.floor(last/step);
    }
    const name=seconds ? shot.chapter ?? 'SK8SIM credits' : `${tricks[trick]} · ${speed}×`;
    return {name,frames};
  }
  function render(t,u,portrait) {
    const f=model.at(t,sample);
    const full=!portrait || shot.trick===0 || shot.trick===4;
    board.visible=!portrait || !full;
    actor.mesh.visible=full;
    for (const sole of soles) sole.visible=portrait && shot.trick===2;
    stage.drawObstacle(portrait ? {} : model,f);
    board.position.y=f.y;
    board.quaternion.set(f.qx,f.qy,f.qz,f.qw);
    if (full) actor.prepare(t);
    const body=model.poseAt(soles,f,t);
    const crown=full ? actor.pose(body,soles,t) : 0;
    let view;
    if (!portrait) view=follow(model,t,f,crown);
    else switch (shot.trick) {
      case 0: view=[-18+36*u,9,1.43,(crown+soles[0].position.y)/2,0]; break;
      case 1: view=[-40+28*u,-32-9*u,1.04,f.y,0]; break;
      case 2: view=[27-37*u,53,.98,f.y+.11,0]; break;
      case 4: view=[75-24*u,6,.84-.1*u,crown-.30,.12];
        break;
      case 5: view=[-20+44*u,72,1.02,f.y,0]; break;
    }
    let [angle,tilt,span,y,x]=view;
    const yaw=angle*rad, elevation=tilt*rad, radius=3*Math.cos(elevation);
    let z=(f.riderZ-f.z)*(full ? .5 : 0);
    if (portrait && shot.trick===4) {
      // Keep the face centered as the camera passes the leading shoulder.
      const head=actor.mesh.skeleton.getBoneByName('頭').getWorldPosition(screenUp);
      x=head.x; z=head.z;
    }
    let shift=0;
    if (!portrait) {
      // Frame the whole moving deck, even on a steep pop or a close-up
      // looking down a truck. Project its support box onto camera up.
      const s=Math.sin(elevation);
      screenUp.set(-s*Math.sin(yaw),Math.cos(elevation),-s*Math.cos(yaw));
      const center=screenUp.y*(f.y-y)-screenUp.x*x-screenUp.z*z;
      screenUp.applyQuaternion(inverse.copy(board.quaternion).invert());
      const below=.41*Math.abs(screenUp.x)+.085*Math.abs(screenUp.y)+.105*Math.abs(screenUp.z);
      shift=Math.min(0,center-below+span*.44);
    }
    camera.top=span/2+shift; camera.right=span*8/9;
    camera.left=-camera.right; camera.bottom=-span/2+shift;
    camera.updateProjectionMatrix();
    camera.position.set(x+radius*Math.sin(yaw),y+3*Math.sin(elevation),z+radius*Math.cos(yaw));
    camera.lookAt(x,y,z);
    stage.render(f,Math.PI+yaw,full);
  }
  function text(label,x,y,size,weight,color,spacing=0) {
    ctx.fillStyle=color;
    ctx.font=`${weight} ${size}px "Inter Variable", "Microsoft YaHei", sans-serif`;
    ctx.letterSpacing=`${spacing}px`;
    ctx.fillText(label,x,y);
  }
  function card(u) {
    const enter=ease(u*6), exit=ease((1-u)*8);
    ctx.fillStyle=night;
    ctx.fillRect(0,0,1920,1080);
    ctx.globalAlpha=.15+.85*enter*exit;
    if (!shot.chapter) {
      ctx.textAlign='center';
      ctx.drawImage(mark,886,143,148,148);
      text('SK8SIM',960,493,184,890,paper,-9);
      text('Skateboard physics lab',960,580,54,540,lilac,-1.5);
      text('WebAssembly   /   Three.js   /   WebGPU',960,691,31,510,paper);
      text('Arknights: Endfield    ·    祀 by 茶叶味香皂    ·    Aplaybox 53A0yW33VBny',960,896,28,520,paper);
      text('Personal, noncommercial display',960,948,25,480,lilac);
      return;
    }
    const {trick,chapter,title,lines}=shot;
    const t=trick===0 ? model.obstacle.time : trick===2 ? Math.round(model.strike) : 0;
    render(t,u,true);
    const cx=1420+48*(1-enter),cy=540,r=385;
    ctx.save();
    ctx.translate(cx,cy);
    ctx.strokeStyle='#b9acff80'; ctx.lineWidth=2;
    for (let i=0;i<72;i++) {
      ctx.rotate(Math.PI/36);
      ctx.beginPath(); ctx.moveTo(r+21,0); ctx.lineTo(r+(i%6 ? 29 : 45),0); ctx.stroke();
    }
    ctx.beginPath(); ctx.arc(0,0,r+21,-Math.PI/2,2*Math.PI*u-Math.PI/2); ctx.strokeStyle=lilac; ctx.lineWidth=5; ctx.stroke();
    ctx.beginPath(); ctx.arc(0,0,r,0,2*Math.PI); ctx.clip();
    ctx.fillStyle='#e8e6ff'; ctx.fillRect(-r,-r,2*r,2*r);
    ctx.drawImage(source,(width-height)/2,0,height,height,-r,-r,2*r,2*r);
    ctx.restore();
    ctx.drawImage(mark,112,90,58,58);
    text('SK8SIM',186,135,44,840,paper,-1.5);
    ctx.translate(0,32*(1-enter));
    text(chapter,118,338,28,680,lilac,3);
    text(title[0],108,498,137,820,paper,-7);
    text(title[1],108,641,137,820,lilac,-7);
    if (lines) for (let i=0;i<lines.length;i++) text(lines[i],118,780+i*56,40,480,paper,-.8);
  }
  function frame(index) {
    const u=index/(frames-1);
    ctx.save();
    if (shot.seconds) card(u);
    else {
      render(Math.round(index*step),u,false);
      ctx.fillStyle=wash; ctx.fillRect(0,0,1920,1080);
      ctx.drawImage(source,0,0,1920,1080);
      ctx.fillStyle=legend; ctx.fillRect(0,0,640,540);
      text(tricks[shot.trick],84,120,61,820,ink,-2.8);
      text(`${shot.speed}×`,87,181,37,680,violet,-1);
      ctx.drawImage(mark,1778,72,62,62);
      ctx.fillStyle=violet; ctx.fillRect(0,1072,1920*u,8);
    }
    ctx.restore();
    return canvas.toDataURL('image/jpeg',.97).split(',')[1];
  }
  return {count:edit.length,prepare,frame};
}
