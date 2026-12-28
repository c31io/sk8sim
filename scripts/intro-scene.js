import '@fontsource-variable/inter';
import { PerspectiveCamera, Quaternion, RenderPipeline, Vector3 } from 'three/webgpu';
import { pass, screenUV, uniform, vec2 } from 'three/tsl';
import { createStage } from '../src/view.js';
import { loadModel, preset, tricks } from '../src/model.js';
import solutions from 'virtual:solutions';
import { boardTrack } from '../src/impacts.js';
import { effortProfile } from '../src/effort.js';

// Cards and action share a single solved take. Card portraits are still
// poses with an independent camera move, never extra playback of a trick.
const edit=[
  {trick:0,seconds:3.3,chapter:'01   /   BODY SIMULATION',title:['Balance in','motion.'],
    lines:['The solver checks joint angles, speed','and torque every millisecond.']},
  {trick:0,speed:.5,detail:'Legs'},
  {trick:1,seconds:3.3,chapter:'02   /   SKATEBOARD SIMULATION',title:['From pop','to impact.'],
    lines:['Shoe pressure, wheel contact and air','resistance shape the board’s path.']},
  {trick:1,speed:.25,detail:'Feet'},
  {trick:2,seconds:3.3,chapter:'03   /   CO-OPTIMIZATION',title:['Two bodies.','One solve.'],
    lines:['The solver fits the skater’s motion and','foot pressure together to clear the decks.']},
  {trick:2,speed:.5,flickSpeed:.25},
  {trick:4,seconds:3,chapter:'04   /   GRAPHICS',title:['Light and','fabric.'],
    lines:['WebGPU renders the moving rig. Hair','and cloth react to motion and airflow.']},
  {trick:4,speed:.5},
  {trick:5,seconds:2,chapter:'05   /   NEXT UP',title:['More tricks','to come.']},
  {trick:5,speed:1},
  {trick:3,speed:1,flickSpeed:.5,ride:true},
  {seconds:6}
];
const clamp=x=>Math.max(0,Math.min(1,x));
const ease=x=>clamp(x)**2*(3-2*clamp(x));
const rad=Math.PI/180;
const ink='#191919', signal='#fffa00', paper='#f7f7f6', muted='#525454', line='#c5c7c6';

// All distances are metres in the deck-tracking frame. Azimuth 0 is a
// toe-side broadside. Positive azimuth looks back from ahead of the nose.
function follow(model,t,f,crown) {
  const {trick,land,strike,catchTime,landing}=model;
  const p=ease(t/landing.rolling), mid=(crown+f.y)/2;
  const air=(start,peak,out,end)=>ease((t-start)/(peak-start))*ease((end-t)/(end-out));
  switch (trick) {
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
  }
}

// Slow the full flip from tail strike to first catch, not just the
// guide's pressure pulse. Keep film time continuous across both cuts.
function flickClock({strike,catchTime},speed,slow) {
  const enter=strike/speed, leave=enter+(catchTime-strike)/slow;
  return {
    extra:leave-catchTime/speed,
    film(t) {
      if (t<strike) return t/speed;
      if (t<catchTime) return enter+(t-strike)/slow;
      return leave+(t-catchTime)/speed;
    },
    time(ms) {
      if (ms<enter) return ms*speed;
      if (ms<leave) return strike+(ms-enter)*slow;
      return catchTime+(ms-leave)*speed;
    },
    rate:ms=>ms>=enter && ms<leave ? slow : speed
  };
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
    createStage(source,{toeSide:true}),
    fetch('/physics.wasm').then(r=>r.arrayBuffer()).then(bytes=>loadModel(bytes,{solutions}))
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
  const outgoing=[];
  let shot,model,frames,frameMs,hud,clock,passage,transition,cut;
  async function prepare(index,fps) {
    const wipeFrames=Math.round(.65*fps);
    transition=edit[index].seconds && index ? wipeFrames : 0;
    // The next solve reuses the WASM frames and the rig. Film the moving
    // overlap first, saving only the strip still visible above the wipe.
    for (let j=0;j<transition-1;j++) {
      const {p,edge}=wipe(j);
      ctx.save();
      action(frames+j,1);
      ctx.restore();
      outgoing[j]=await createImageBitmap(canvas,0,Math.round(.08*height*p),width,Math.ceil(edge*height/H));
    }
    shot=edit[index];
    const {trick,speed,flickSpeed,seconds,ride}=shot;
    const extraRide=ride ? Math.ceil(wipeFrames*1000*speed/fps) : 0;
    if (trick!==undefined && model?.trick!==trick) {
      model=simulate(trick,extraRide ? {...preset(trick),extraRide} : undefined);
      if (!model.landing || model.joints.first || model.trucks.bite!==null || model.balanceLost!==undefined)
        throw new Error(`Cannot film an incomplete ${tricks[trick]}`);
      actor.setup(model,0);
      for (const sole of soles) sole.scale.setScalar(model.settings.shoe);
    }
    const cues=[];
    if (seconds) frames=Math.round(seconds*fps)+transition;
    else {
      frameMs=1000/fps;
      clock=flickSpeed ? flickClock(model,speed,flickSpeed) : null;
      // Include compression, cut before the first roll-away sample.
      cut=ride ? model.finish-extraRide : model.landing.rolling;
      frames=1+Math.floor(((cut-(ride ? 0 : 1))/speed+(clock?.extra ?? 0))/frameMs);
      const overlap=edit[index+1]?.seconds ? wipeFrames : 0;
      hud=prepareHUD(Math.min(model.finish,cut+Math.ceil(overlap*frameMs*speed)));
      const {hits,rolls,unloaded}=boardTrack(model);
      const film=t=>clock ? clock.film(t) : t/speed;
      for (const {sound,time} of hits) cues.push({sound,ms:film(time)});
      // Hold the rolling level through the wipe. Only the short
      // de-click fade extends into the stationary card.
      const fade=12;
      const end=(frames+overlap)*frameMs+(overlap ? fade : 0);
      for (const span of rolls) {
        const ms=film(span.start);
        const stop=span.end>model.finish ? end : Math.min(end,film(span.end));
        if (stop<=ms) continue;
        const dip=unloaded && {
          start:film(unloaded.start)-ms,end:film(unloaded.end)-ms,gain:unloaded.gain
        };
        cues.push({sound:'roll',ms,duration:stop-ms,fade:Math.min(fade,(stop-ms)/2),dip});
      }
      if (trick===3) {
        const push=model.pulses.find(p=>p.strike && p.foot===model.lead);
        const time=model.strike+push.start+push.width/2;
        const hit=model.at(Math.round(time));
        passage={time,x:hit.x+hit.leftPointX,z:hit.z+hit.leftPointZ};
      }
    }
    const name=seconds ? shot.chapter ?? 'SK8SIM credits' : `${tricks[trick]} · ${speed}×`;
    return {name,frames,cues};
  }
  function tracking(t,f,crown) {
    const bodyX=f.riderX-f.x, bodyZ=f.riderZ-f.z;
    const mid=(crown+f.y)/2;
    let x,y,z,span;
    if (model.trick===3) {
      // Both terms increase in world space: the dolly always travels
      // against the skater. Dip below the heel and look up at the pocket.
      const dt=(t-passage.time)/1000, through=Math.tanh(dt/.31);
      const close=Math.exp(-((dt/.17)**2));
      const run=.72*dt+.27*through;
      eye.set(passage.x-model.direction*run-f.x,.35+.45*through**2,
        passage.z+.81+.56*through**2-f.z);
      x=bodyX*(1-close)+.10*close;
      y=mid+(f.y+.19-mid)*close;
      z=bodyZ*(1-close)+.10*close;
      // Keep a little of the pull-away instead of zooming to cancel it.
      span=2.78-1.04*close+.85*ease((t-model.land)/(cut-model.land));
    } else {
      // Ride behind the hips, not the tail: the board reverses ends.
      // Stay low on the heel side to see the board under the coat.
      // Rise and peel out past the stack as the wheels come down.
      const chase=ease(t/model.landing.rolling);
      const turn=ease((t-model.snap+110)/300)*(1-ease((t-model.catchTime)/240));
      const cross=ease(t/model.obstacle.time);
      eye.set(bodyX-model.direction*(1.49-.29*turn+.12*chase),.52+.21*turn+.66*chase,
        bodyZ-1.04+.38*cross-.74*chase);
      x=bodyX+.04;
      y=mid+(f.y+.17-mid)*turn;
      z=bodyZ*.5;
      span=2.68-.67*turn;
    }
    const pan=Math.atan2(eye.x-x,eye.z-z);
    stage.render(f,Math.PI+pan,true,lens(eye,mobile ? span : span*.72,x,y,z));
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
    if (shot.detail) {
      paired(t,u,f,body,crown);
      return;
    }
    if (!portrait && (shot.trick===3 || shot.trick===5)) return tracking(t,f,crown);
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
    if (mobile) {
      // Compose for the short axis instead of cropping the wide master.
      // Keep a deck and both shoes across the close-ups.
      if (!portrait) {
        const detail=ease((1.8-span)/.8);
        x*=.35;
        y+=.03+.17*detail;
        span=Math.max(1.20,.89*span);
      }
      span/=aspect;
    } else if (!portrait) span*=H/actionHeight;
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
    ctx.translate(W/2,mobile ? 124 : -60);
    ctx.drawImage(mark,-74,143,148,148);
    text('SK8SIM',0,493,184,920,paper,-9);
    const rule=340*enter;
    rect(-rule,527,2*rule,8,signal);
    text('SKATEBOARD PHYSICS LAB',0,603,35,650,paper,5);
    text('WebAssembly   /   Three.js   /   WebGPU',0,705,mobile ? 38 : 31,510,'#cdcecd');
    text('Created by c31io',0,mobile ? 832 : 789,mobile ? 57 : 43,720,signal,-1);
    function reference(label,source,x,y) {
      text(label,x,y,mobile ? 28 : 22,620,'#cdcecd',2);
      text(source,x,y+(mobile ? 63 : 50),mobile ? 48 : 36,730,paper,-1);
    }
    reference('FORCE REFERENCE','The Daily Push',mobile ? -243 : -705,mobile ? 988 : 907);
    reference('FLICK REFERENCE','WhyTheTrick',mobile ? 243 : -265,mobile ? 988 : 907);
    reference('SHADING REFERENCE','Warfarin Studio',mobile ? 0 : 165,mobile ? 1160 : 907);
    reference('CHARACTER & UI DESIGN REFERENCE','Arknights: Endfield',mobile ? 0 : 645,mobile ? 1332 : 907);
    text('3D model: 祀 by 茶叶味香皂',0,mobile ? 1494 : 1026,mobile ? 40 : 28,560,paper);
    text('Aplaybox 53A0yW33VBny   /   Personal, noncommercial display',0,mobile ? 1556 : 1075,mobile ? 29 : 23,480,'#cdcecd');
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
  const actionHeight=mobile ? 1540 : 840;
  const leftColor='#896700', rightColor='#385d66';
  function prepareHUD(finish) {
    const {phases,values,compressed,progress,min,max,transfer}=effortProfile(model,finish);
    // The short transfer and pop are already included in Takeoff. Keep the
    // phase totals visible even when a 1× shot crosses a phase in one frame.
    const totals=phases.filter(p=>!p.part);
    const chartRight=mobile ? W-48 : 970, top=mobile ? 86 : 78, bottom=mobile ? 222 : 200;
    const x=t=>108+(chartRight-108)*progress(t);
    const y=n=>bottom-(bottom-top)*(n-min)/(max-min);
    const traces=[new Path2D(),new Path2D(),new Path2D()];
    for (let i=0;i<values.length;i+=3) {
      const at=x(values[i]), a=values[i+1], b=values[i+2];
      traces[0].lineTo(at,y(a));
      traces[1].lineTo(at,y(b));
      traces[2].lineTo(at,y(a+b));
    }
    const colors=[leftColor,rightColor,ink];
    const energyX=mobile ? 192 : 1030, energyY=mobile ? 248 : 79;
    const cell=(W-energyX-32)/totals.length;
    return t=>{
      ctx.translate(0,actionHeight);
      rect(0,0,W,H-actionHeight,paper);
      rect(0,0,W,4,ink);
      for (const band of compressed) rect(x(band.start),top,x(band.end)-x(band.start),bottom-top,'#e5e7e6');
      if (transfer) rect(x(model.snap),top,x(model.snap+transfer)-x(model.snap),bottom-top,'#fff99c');
      for (let row=0;row<=2;row++) rect(108,top+row*(bottom-top)/2,chartRight-108,2,line);
      ctx.textAlign='right';
      text(max,92,top+10,26,580,muted);
      text(min,92,bottom+6,26,580,muted);
      ctx.lineJoin='round';
      for (let i=0;i<3;i++) {
        ctx.strokeStyle=colors[i];
        ctx.lineWidth=i===2 ? 4 : 6;
        ctx.setLineDash(i===1 ? [15,8] : []);
        ctx.stroke(traces[i]);
      }
      const cursor=x(t);
      rect(cursor-2,top-6,4,bottom-top+12,ink);
      ctx.beginPath();
      ctx.arc(cursor,y(sample.left+sample.right),10,0,Math.PI*2);
      ctx.fillStyle=signal;
      ctx.fill();
      ctx.strokeStyle=ink;
      ctx.stroke();
      ctx.textAlign='left';
      text('FOOT FORCE',40,53,30,800,ink,1);
      text(`L ${Math.round(sample.left)} N`,277,53,32,750,leftColor);
      text(`R ${Math.round(sample.right)} N`,469,53,32,750,rightColor);
      text(`Σ ${Math.round(sample.left+sample.right)} N`,670,53,32,750,ink);
      ctx.textAlign='right';
      text(`${t} ms`,chartRight,53,28,600,muted);
      ctx.textAlign='left';
      if (mobile) {
        text('SKATER',40,291,26,700,muted,1);
        text('ENERGY · J',40,331,26,800,ink);
      } else {
        rect(1000,26,2,174,line);
        text('SKATER ENERGY · J',energyX,53,30,800,ink,1);
      }
      ctx.textAlign='center';
      for (let i=0;i<totals.length;i++) {
        const p=totals[i], active=t>=p.start && (t<p.end || t===finish && i===totals.length-1);
        const center=energyX+(i+.5)*cell;
        rect(energyX+i*cell,energyY,cell-4,104,active ? signal : '#e5e7e6');
        text(p.name,center,energyY+37,mobile ? 28 : 24,650,active ? ink : muted);
        text((p.left+p.right).toFixed(1),center,energyY+84,mobile ? 39 : 34,790,ink,-1);
      }
    };
  }
  // Both cameras use the same board transform, sole contacts and articulated
  // pose. Crop the existing render target; never resize or re-pose midway.
  const split=mobile ? 910 : W/2;
  const hero=mobile ? [0,150,W,split-150] : [0,144,split,actionHeight-144];
  const detail=mobile ? [0,split,W,actionHeight-split] : [split,144,W-split,actionHeight-144];
  const joint=new Vector3();
  function links(body,cx,cy) {
    function point(p) {
      joint.copy(p).project(camera);
      joint.x=cx+joint.x*W/2;
      joint.y=cy-joint.y*H/2;
    }
    function chain(color,...points) {
      ctx.beginPath();
      for (const p of points) {
        point(p);
        ctx.lineTo(joint.x,joint.y);
      }
      ctx.strokeStyle=paper;
      ctx.lineWidth=12;
      ctx.stroke();
      ctx.strokeStyle=color;
      ctx.lineWidth=8;
      ctx.stroke();
    }
    function pin(p,color) {
      point(p);
      ctx.beginPath();
      ctx.arc(joint.x,joint.y,9,0,2*Math.PI);
      ctx.fillStyle=paper;
      ctx.fill();
      ctx.lineWidth=5;
      ctx.strokeStyle=color;
      ctx.stroke();
    }
    ctx.lineJoin=ctx.lineCap='round';
    chain(ink,body.pelvis,body.upper);
    pin(body.upper,ink);
    for (const [i,leg] of body.legs.entries()) {
      const color=i ? rightColor : leftColor;
      chain(color,body.pelvis,leg.hip,leg.knee,leg.ankle);
      chain(color,leg.heel,leg.ankle,leg.toe);
      pin(leg.hip,color);
      pin(leg.knee,color);
      pin(leg.ankle,color);
    }
  }
  function pane(bounds,f,body,angle,tilt,span,x,y,z) {
    const [left,top,w,h]=bounds;
    const cx=left+w/2, cy=top+h/2;
    const yaw=angle*rad, pitch=tilt*rad, radius=3*Math.cos(pitch);
    camera.top=span*H/(2*h); camera.right=camera.top*aspect;
    camera.left=-camera.right; camera.bottom=-camera.top;
    camera.updateProjectionMatrix();
    camera.position.set(x+radius*Math.sin(yaw),y+3*Math.sin(pitch),z+radius*Math.cos(yaw));
    camera.lookAt(x,y,z);
    stage.render(f,Math.PI+yaw,!body);
    ctx.save();
    ctx.beginPath();
    ctx.rect(left,top,w,h);
    ctx.clip();
    ctx.drawImage(source,cx-W/2,cy-H/2,W,H);
    if (body && shot.detail==='Legs') links(body,cx,cy);
    ctx.restore();
    const label=body ? shot.detail : 'Skater';
    rect(left+54,top+27,156,48,ink);
    rect(left+54,top+27,7,48,signal);
    text(label.toUpperCase(),left+76,top+61,27,700,paper,1);
  }
  function paired(t,u,f,body,crown) {
    const z=(f.riderZ-f.z)/2;
    const gate=shot.detail==='Legs', p=ease(u);
    // Keep the ground in the wide shot: during pop the tail is still on it
    // even though the board center has already risen.
    const span=Math.max(crown+.25,1.80*hero[3]/hero[2]);
    const lift=gate ? ease(t/model.obstacle.time)*(1-ease((t-model.obstacle.time)/(model.land-model.obstacle.time))) :
      ease((t-model.snap+90)/280)*(1-ease((t-model.catchTime)/320));
    // Track the gate broadside, or dolly around the tail to follow the bone.
    pane(hero,f,null,gate ? 34-27*p : -37+55*p,gate ? 11-7*lift : 7+9*lift,span,
      gate ? .13-.245*p : .07-.145*p,(crown-.07)/2,z);
    actor.mesh.visible=false;
    for (const sole of soles) sole.visible=true;
    if (gate) {
      // Keep the grounded deck in the shot throughout the leg tuck.
      const top=body.upper.y+.19;
      pane(detail,f,body,-28+19*p,19,top+.19,.11-.21*p,(top-.19)/2,z);
    } else {
      // Rise above the grip for the slide, then lower to show the rear drag.
      pane(detail,f,body,23-43*p,34+30*lift,Math.max(.82,1.06*detail[3]/detail[2])+.05*lift,
        0,f.y+.045,0);
    }
    if (mobile) rect(0,split-2,W,4,ink);
    else rect(split-2,144,4,actionHeight-144,ink);
  }
  function action(index,u) {
    rect(0,0,W,H,wash);
    const ms=index*frameMs;
    const t=Math.round(clock ? clock.time(ms) : ms*shot.speed);
    render(t,u,false);
    if (!shot.detail) ctx.drawImage(source,0,(actionHeight-H)/2,W,H);
    const top=mobile ? 108 : 112;
    headline(tricks[shot.trick],102,top,mobile ? 72 : 61,1,true);
    const size=mobile ? 42 : 35;
    const speedX=165+ctx.measureText(tricks[shot.trick]).width;
    const speedY=top-size-14;
    type(size,720,-1);
    const speed=`${clock ? clock.rate(ms) : shot.speed}×`;
    rect(speedX,speedY,ctx.measureText(speed).width+42,size+24,ink);
    text(speed,speedX+21,speedY+10+size*.87,size,720,signal,-1);
    ctx.drawImage(mark,W-142,top-52,62,62);
    rect(0,H-12,W,12,ink);
    rect(0,H-12,W*u,12,signal);
    hud(t);
  }
  function wipe(index) {
    const p=ease((index+1)/transition);
    return {p,edge:(H-12)*(1-p)};
  }
  function reveal(index,u) {
    const {p,edge}=wipe(index);
    ctx.save();
    ctx.translate(0,.10*edge);
    card(u);
    ctx.restore();
    if (!edge) return;
    ctx.drawImage(outgoing[index],0,0,W,edge);
    outgoing[index].close();
    rect(0,edge-1,W,12*(1-p)+2,signal);
  }
  function frame(index) {
    const u=index/(frames-1);
    ctx.save();
    if (index<transition) reveal(index,u);
    else if (shot.seconds) card(u);
    else action(index,u);
    ctx.restore();
    return canvas.toDataURL('image/jpeg',.97).split(',')[1];
  }
  return {count:edit.length,prepare,frame};
}
