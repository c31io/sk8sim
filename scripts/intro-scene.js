import '@fontsource-variable/inter';
import { PerspectiveCamera, Quaternion, RenderPipeline, Vector3 } from 'three/webgpu';
import { pass, screenUV, uniform, vec2 } from 'three/tsl';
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
const ink='#191919', signal='#fffa00', paper='#f7f7f6', muted='#525454', line='#c5c7c6';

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
      // Start behind broadside so the tail doesn't silhouette as a
      // raised lead arm. Sweep past the hand as the knee opens.
      return [-21+49*flip-20*p,22-29*flip,1.8-.87*flip,mid*(1-flip)+(f.y+.12)*flip,.08-.17*p];
    }
    case 4: { // Crane upward across the frontside turn, against its yaw.
      const turn=air(110,strike+120,catchTime-65,land+110);
      const crane=air(50,strike+80,strike+110,catchTime+30);
      return [44-78*p,11+24*crane,1.86-.64*turn,mid-.27*turn,.10-.20*p];
    }
    case 5: { // Chase the turning tail. Follow part of the actual half-turn
      // so the deck still rotates in frame. Yaw wraps at the catch.
      const turn=-Math.acos(Math.cos(f.yaw))/rad;
      const scoop=air(80,strike+110,catchTime-40,land+110);
      return [54+.55*turn-23*p,16+18*scoop-10*p,1.94-.60*scoop,mid-.31*scoop,.10-.19*p,48+8*scoop];
    }
    case 3: { // Ride past the obstacle against travel, then pan back.
      const heel=air(50,strike+50,catchTime-15,land+55);
      const ride=ease((t-landing.rolling)/(finish-landing.rolling));
      return [0,0,1.94-.65*heel+.50*ride,mid-.38*heel,.10-.24*p-.32*ride];
    }
  }
}

// Camera dolly in world metres. The derivative of tanh is positive:
// roll against travel throughout, accelerating into a low pass and
// coasting away. Only the aim and framing track the skater.
function oncoming(eye,model,t,f) {
  const {obstacle,direction}=model;
  const seconds=(t-obstacle.time)/1000;
  const through=Math.tanh(seconds/.32);
  const run=.85*seconds+.53*through;
  eye.set(obstacle.x-direction*run-f.x,.52+.40*through**2,
    obstacle.z-f.z+1.13+.54*through**2);
}

// Equidistant lens: distance from the optical axis is proportional to
// ray angle. Inverse-map to a perspective pass, matching the corners so
// there are no black borders. Titles are composited after the lens.
function fisheye(aspect) {
  const eye=new PerspectiveCamera(90,aspect,.025,12);
  const diagonal=Math.hypot(aspect,1), angle=uniform(1);
  let pipeline;
  function draw(renderer,scene) {
    if (!pipeline) {
      const color=pass(scene,eye,{stencilBuffer:true}).getTextureNode();
      const delta=screenUV.sub(.5);
      const r=delta.mul(vec2(aspect,1)).length().mul(2/diagonal).max(.00001);
      const scale=r.mul(angle).tan().div(r.mul(angle.tan()));
      pipeline=new RenderPipeline(renderer,color.sample(delta.mul(scale).add(.5)));
    }
    pipeline.render();
  }
  return (position,span,x,y,z)=>{
    eye.position.copy(position);
    eye.lookAt(x,y,z);
    // Match framing at the subject's distance. Widen near the board
    // and pull focus back to the rider on the far side of the pass.
    const distance=Math.hypot(position.x-x,position.y-y,position.z-z);
    angle.value=Math.min(65*rad,span*diagonal/(2*distance));
    eye.fov=2*Math.atan(Math.tan(angle.value)/diagonal)/rad;
    eye.updateProjectionMatrix();
    return draw;
  };
}

export async function studio(width,height) {
  const mobile=height>width, aspect=width/height;
  const W=mobile ? 1080 : 1920, H=mobile ? 1920 : 1080;
  const square=Math.min(width,height);
  const lens=fisheye(aspect), eye=new Vector3();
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
  ctx.scale(width/W,width/W);
  const mark=new Image();
  mark.src='/mark.svg';
  await Promise.all([mark.decode(),document.fonts.load('800 110px "Inter Variable"')]);
  const wash=ctx.createRadialGradient(W*.48,H*.42,60,W/2,H/2,1180);
  wash.addColorStop(0,'white'); wash.addColorStop(1,'#e8eae9');
  const sample={},screenUp=new Vector3(),inverse=new Quaternion();
  const tile=document.createElement('canvas');
  tile.width=tile.height=12;
  const stripe=tile.getContext('2d');
  stripe.strokeStyle='#858585';
  stripe.lineWidth=2;
  stripe.moveTo(-1,13); stripe.lineTo(13,-1); stripe.stroke();
  const hatch=ctx.createPattern(tile,'repeat');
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
    let [angle,tilt,span,y,x,wide]=view;
    const yaw=angle*rad, elevation=tilt*rad, radius=3*Math.cos(elevation);
    if (mobile) {
      // Compose for the short axis instead of cropping the wide master.
      // Keep a deck and both shoes across the close-ups. Pull back for
      // outstretched arms and shorten the final pass across the lens.
      if (!portrait) {
        const detail=ease((1.8-span)/.8);
        x*=.35;
        y+=.09+.21*detail;
        span=Math.max(1.13,.79*span);
      }
      span/=aspect;
    }
    let z=(f.riderZ-f.z)*(full ? .5 : 0);
    if (portrait && shot.trick===4) {
      // Keep the face centered as the camera passes the leading shoulder.
      const head=actor.mesh.skeleton.getBoneByName('頭').getWorldPosition(screenUp);
      x=head.x; z=head.z;
    }
    if (!portrait && shot.trick===3) {
      oncoming(eye,model,t,f);
      const pan=Math.atan2(eye.x-x,eye.z-z);
      stage.render(f,Math.PI+pan,full,lens(eye,span,x,y,z));
      return;
    }
    if (wide) {
      const distance=span*Math.hypot(aspect,1)/(2*wide*rad);
      eye.set(x+distance*Math.cos(elevation)*Math.sin(yaw),y+distance*Math.sin(elevation),
        z+distance*Math.cos(elevation)*Math.cos(yaw));
      stage.render(f,Math.PI+yaw,full,lens(eye,span,x,y,z));
      return;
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
    camera.top=span/2+shift; camera.right=span*aspect/2;
    camera.left=-camera.right; camera.bottom=-span/2+shift;
    camera.updateProjectionMatrix();
    camera.position.set(x+radius*Math.sin(yaw),y+3*Math.sin(elevation),z+radius*Math.cos(yaw));
    camera.lookAt(x,y,z);
    stage.render(f,Math.PI+yaw,full);
  }
  function rect(x,y,w,h,color) {
    ctx.fillStyle=color;
    ctx.fillRect(x,y,w,h);
  }
  function type(size,weight,spacing=0) {
    ctx.font=`${weight} ${size}px "Inter Variable", "Microsoft YaHei", sans-serif`;
    ctx.letterSpacing=`${spacing}px`;
  }
  function text(label,x,y,size,weight,color,spacing=0) {
    type(size,weight,spacing);
    ctx.fillStyle=color;
    ctx.fillText(label,x,y);
  }
  function headline(label,x,y,size,progress,brackets=false) {
    type(size,800,-.048*size);
    const length=ctx.measureText(label).width;
    if (brackets) rect(x-.46*size,y-.85*size,length+.92*size,1.1*size,'#f7f7f6eb');
    rect(x-3,y-.145*size,(length+6)*progress,size*.19,signal);
    ctx.fillStyle=ink;
    ctx.fillText(label,x,y);
    if (!brackets) return;
    for (const sign of [-1,1]) {
      const side=x+(sign>0 ? length : 0)+sign*size*.34;
      rect(side,y-.72*size,4,.76*size,muted);
      rect(side,y-.72*size,-sign*.13*size,4,muted);
      rect(side,y+.04*size,-sign*.13*size,4,muted);
    }
  }
  function credits(u) {
    const enter=ease(u*5);
    rect(0,0,W,H,ink);
    rect(0,0,18,H,signal);
    ctx.save();
    ctx.globalAlpha=.28;
    ctx.transform(1,0,-.34,1,W*.9,0);
    rect(0,0,120,H,hatch);
    rect(162,0,120,H,hatch);
    ctx.restore();
    ctx.textAlign='center';
    ctx.translate(W/2,mobile ? 300 : 0);
    ctx.drawImage(mark,-74,143,148,148);
    text('SK8SIM',0,493,184,920,paper,-9);
    const rule=340*enter;
    rect(-rule,527,2*rule,8,signal);
    text('SKATEBOARD PHYSICS LAB',0,603,35,650,paper,5);
    text('WebAssembly   /   Three.js   /   WebGPU',0,705,mobile ? 38 : 31,510,'#cdcecd');
    if (mobile) {
      text('Arknights: Endfield   ·   祀 by 茶叶味香皂',0,1010,38,520,paper);
      text('Aplaybox 53A0yW33VBny',0,1072,34,520,paper);
    } else {
      text('Arknights: Endfield    ·    祀 by 茶叶味香皂    ·    Aplaybox 53A0yW33VBny',0,896,28,520,paper);
    }
    text('Personal, noncommercial display',0,mobile ? 1160 : 948,mobile ? 32 : 25,480,'#cdcecd');
  }
  function card(u) {
    if (!shot.chapter) return credits(u);
    const {trick,chapter,title,lines}=shot;
    const t=trick===0 ? model.obstacle.time : trick===2 ? Math.round(model.strike) : 0;
    render(t,u,true);
    const enter=ease(u*6), margin=mobile ? 76 : 112;
    rect(0,0,W,H,paper);
    ctx.drawImage(mark,margin,94,60,60);
    text('SK8SIM',margin+76,140,46,900,ink,-2);
    ctx.save();
    ctx.textAlign='right';
    text(chapter,W-margin,136,28,670,ink,2);
    ctx.restore();
    rect(margin,189,W-2*margin,2,line);
    rect(margin,186,124,8,ink);

    // Keep the studio take transparent over the chapter artwork. The
    // sliding yellow field and index sit behind, never over, the subject.
    const size=mobile ? 898 : 790;
    const x=mobile ? (W-size)/2 : W-margin-size, y=mobile ? 222 : 212;
    ctx.save();
    ctx.translate(x,y);
    rect(size*(.67-.24*enter),0,size*.39,size,signal);
    ctx.globalAlpha=.6;
    text(chapter.slice(0,2),-20,size*.47,size*.49,920,hatch,-.037*size);
    ctx.globalAlpha=1;
    for (let j=0;j<=40;j++) {
      const tick=j%5 ? 10 : 24;
      rect(size-tick,j*size/40,tick,2,muted);
    }
    ctx.drawImage(source,(width-square)/2,(height-square)/2,square,square,0,0,size,size);
    rect(0,size,size,2,line);
    rect(0,size-3,size*u,7,ink);
    ctx.restore();

    ctx.translate(margin,(mobile ? 1304 : 474)+28*(1-enter));
    text(title[0],-5,0,137,800,ink,-6.5);
    headline(title[1],-5,143,137,enter);
    if (lines) for (let i=0;i<lines.length;i++)
      text(lines[i],0,264+i*58,mobile ? 44 : 40,480,ink,-.8);
    rect(0,lines ? 394 : 247,128,16,hatch);
  }
  function action(index,u) {
    render(Math.round(index*step),u,false);
    rect(0,0,W,H,wash);
    ctx.save();
    ctx.globalAlpha=.14;
    ctx.transform(1,0,-.34,1,W*.94,0);
    rect(0,0,68,H,hatch);
    rect(108,0,68,H,hatch);
    ctx.restore();
    ctx.drawImage(source,0,0,W,H);
    const top=mobile ? 180 : 120;
    headline(tricks[shot.trick],102,top,mobile ? 72 : 61,1,true);
    const size=mobile ? 42 : 35;
    type(size,720,-1);
    const speed=`${shot.speed}×`;
    rect(78,top+32,ctx.measureText(speed).width+42,size+24,ink);
    text(speed,99,top+42+size*.87,size,720,signal,-1);
    ctx.drawImage(mark,W-142,top-52,62,62);
    rect(0,H-12,W,12,ink);
    rect(0,H-12,W*u,12,signal);
  }
  function frame(index) {
    const u=index/(frames-1);
    ctx.save();
    if (shot.seconds) card(u);
    else action(index,u);
    ctx.restore();
    return canvas.toDataURL('image/jpeg',.97).split(',')[1];
  }
  return {count:edit.length,prepare,frame};
}
