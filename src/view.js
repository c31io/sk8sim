import * as T from 'three/webgpu';
import { uniform } from 'three/tsl';
import { makeBoard, texture } from './board.js';
import { steering } from './trucks.js';
import { pushOverlay } from './pushes.js';
import { makeObstacle } from './obstacle.js';
import { riderOverlay } from './rider.js';

// The rendered frame tracks the deck plane, not the lower rigid-body COM.
const rollingHeight=.055+.027; // axle drop + wheel radius

function grid(ctx, w) {
  ctx.strokeStyle = '#8085834f';
  ctx.lineWidth = 1.25;
  for (let i = 0; i <= w; i += w/24) {
    ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(w,i); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,w); ctx.stroke();
  }
  const fade = ctx.createRadialGradient(w/2,w/2,w*.055,w/2,w/2,w*.38);
  fade.addColorStop(0,'white'); fade.addColorStop(1,'transparent');
  ctx.globalCompositeOperation = 'destination-in';
  ctx.fillStyle = fade; ctx.fillRect(0,0,w,w);
}

function shadow(ctx, w) {
  const gradient = ctx.createRadialGradient(w/2,w/2,0,w/2,w/2,w/2);
  gradient.addColorStop(0,'#191919'); gradient.addColorStop(.55,'#25272796');
  gradient.addColorStop(1,'#25272700');
  ctx.fillStyle = gradient; ctx.fillRect(0,0,w,w);
}

// Shared WebGPU scene for the interactive player and offline camera shots.
export async function createStage(canvas,{pixelRatio=1,toeSide=false}={}) {
  const renderer = new T.WebGPURenderer({ canvas, alpha: true, antialias: true, stencil: true });
  await renderer.init();
  // Seeks and view switches can issue more than one draw in a single
  // animation tick. WebGPU caches the skeleton by renderer frame ID.
  renderer.frameAutoUpdate=false;
  if (!renderer.backend.isWebGPUBackend) throw new Error('Enable WebGPU in a compatible browser to view the simulation.');
  renderer.setPixelRatio(pixelRatio);
  const scene = new T.Scene();
  const camera = new T.OrthographicCamera(-1,1,1,-1,.01,10);
  const { board, soles, tail, nose } = makeBoard(toeSide);
  const drawObstacle=makeObstacle(scene);
  scene.add(...soles);
  const sun = new T.DirectionalLight(0xfff7ed, 2.1);
  sun.position.set(-2,4,3);
  const edge = new T.DirectionalLight(0xeaeaff, 1.5);
  edge.position.set(1,2,-4);
  scene.add(board, new T.HemisphereLight(0xffffff,0xb6bbdd,1.7),sun,edge);
  function plane(w,h,map) {
    const mesh = new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({map, transparent:true,depthWrite:false}));
    mesh.rotation.x = -Math.PI/2;
    scene.add(mesh);
    return mesh;
  }
  const ground = plane(2.88,2.88,texture(2048,2048,grid));
  ground.material.opacity = .68;
  const centerline = plane(2.88,.0025,texture(1024,4,(ctx,w)=>{
    ctx.fillStyle='#60626385';
    for (let i=0;i<w;i+=18) ctx.fillRect(i,0,10,4);
  }));
  const blur = texture(256,256,shadow);
  const shade = plane(.97,.335,blur);
  shade.renderOrder = 1;
  function truckView({ end, hanger, wheels }) {
    const spots = wheels.map(() => {
      const spot = plane(.115,.081,blur);
      spot.renderOrder = 2;
      return spot;
    });
    return lean => {
      hanger.rotation.set(lean,end*steering*lean,0,'YXZ');
      hanger.updateWorldMatrix(true,false);
      // Project the axle's local +Z onto the ground for the contact heading.
      const m = hanger.matrixWorld.elements;
      const heading = Math.atan2(m[8],m[10]);
      for (let i=0;i<wheels.length;i++) {
        const spot = spots[i];
        spot.position.copy(wheels[i].position).applyMatrix4(hanger.matrixWorld);
        const lift = Math.max(0,spot.position.y-.027);
        spot.position.y = .001;
        spot.rotation.set(-Math.PI/2,heading,0,'YXZ');
        spot.material.opacity = .61*Math.max(0,1-lift*28);
      }
    };
  }
  const poseTail = truckView(tail), poseNose = truckView(nose);
  let key,loading;
  const safetyPants=uniform(true);
  async function loadSkater() {
    const {createSkater}=await import('./skater.js');
    // Only the skater samples this light. Leaving it out of the scene
    // keeps the board and obstacle lighting identical in all three views.
    key=new T.DirectionalLight();
    key.castShadow=true;
    key.shadow.mapSize.set(1024,1024);
    Object.assign(key.shadow.camera,{left:-1.4,right:1.4,top:1.4,bottom:-1.4,near:.2,far:6});
    key.shadow.camera.updateProjectionMatrix();
    key.shadow.normalBias=.003;
    key.shadow.bias=-.0003;
    key.shadow.radius=1.5;
    const skater=await createSkater(safetyPants,key);
    renderer.shadowMap.enabled=true;
    renderer.shadowMap.type=T.PCFShadowMap;
    skater.mesh.visible=false;
    scene.add(skater.mesh);
    return skater;
  }
  function render(frame,azimuth,full,lens) {
    const {x,y,z,yaw}=frame;
    if (full) {
      // Orbit with the viewer, but keep the key above the rider even
      // in plan view. The source and its target aren't scene children.
      key.target.position.set(frame.riderX-x,frame.riderY,frame.riderZ-z);
      key.position.set(-2*Math.sin(azimuth+.406),.933,-2*Math.cos(azimuth+.406)).add(key.target.position);
      key.target.updateMatrixWorld();
      key.updateMatrixWorld();
    }
    const airborne=Math.max(0,y-rollingHeight);
    ground.position.x = -x % .12;
    ground.position.z = -z % .12;
    shade.rotation.set(-Math.PI/2,yaw,0,'YXZ');
    shade.scale.set(1,1+airborne*3,1);
    shade.material.opacity = .41/(1+airborne*9);
    poseTail(frame.tailLean);
    poseNose(frame.noseLean);
    renderer.updateFrame();
    if (lens) lens(renderer,scene);
    else renderer.render(scene,camera);
  }
  return {board,soles,camera,centerline,safetyPants,drawObstacle,render,
    setSize:(w,h)=>renderer.setSize(w,h,false),
    loadSkater:()=>loading??=loadSkater().catch(error=>{ loading=null; throw error; })};
}

export async function createView(canvas, selectCamera) {
  const stage=await createStage(canvas,{pixelRatio:Math.min(devicePixelRatio,2)});
  const {board,soles,camera,centerline,safetyPants,drawObstacle}=stage;
  const pushes = document.querySelector('#pushes');
  const drawPushes = pushOverlay(pushes);
  const rider=document.querySelector('#rider-overlay');
  const drawRider=riderOverlay(rider);
  const conditions=document.querySelector('#conditions');
  let drawConditions;
  let azimuth, elevation, width, height, current, time, onPresented;
  let skater,angle,showFeet=true;
  const opacity=document.querySelector('#obstacle-opacity');
  const opacityValue=document.querySelector('output[for="obstacle-opacity"]');
  let obstacleOpacity=opacity.valueAsNumber/100;
  opacity.oninput=()=>{
    obstacleOpacity=opacity.valueAsNumber/100;
    opacityValue.value=opacity.value+'%';
    opacity.style.setProperty('--progress',opacityValue.value);
    draw();
  };
  const pants=document.querySelector('#safety-pants');
  safetyPants.value=pants.checked;
  pants.onchange=()=>{
    safetyPants.value=pants.checked;
    if (skater?.mesh.visible) draw();
  };
  // The bare deck can be inspected while the worker fits the rider.
  // Only the recording can place the shoes or supply reactions.
  for (const sole of soles) sole.visible=false;
  const frame={x:0,y:rollingHeight,z:0,yaw:0,pitch:0,tailLean:0,noseLean:0};
  const from={}, rotation=new T.Quaternion();
  const reducedMotion=matchMedia('(prefers-reduced-motion: reduce)');
  let animation=0, start, blend=1;
  function stopBlend() {
    cancelAnimationFrame(animation);
    animation=0;
    blend=1;
    canvas.removeAttribute('data-transition');
  }
  function advance(now) {
    blend=T.MathUtils.smoothstep(now,start,start+280);
    if (blend<1) animation=requestAnimationFrame(advance);
    else stopBlend();
    draw();
  }
  function draw() {
    if (!width || !height) return;
    if (current) {
      current.at(time,frame);
      board.quaternion.set(frame.qx,frame.qy,frame.qz,frame.qw);
    }
    if (blend<1) {
      // Presentation only. Never interpolate a force, joint measurement
      // or simulation time between two unrelated physical trajectories.
      board.quaternion.slerp(rotation,1-blend);
      for (const k of ['x','y','z','riderX','riderY','riderZ','tailLean','noseLean']) {
        frame[k]=T.MathUtils.lerp(from[k],frame[k],blend);
      }
      const {x,y,z,w}=board.quaternion;
      frame.yaw=Math.atan2(2*(w*y-x*z),1-2*(y*y+z*z));
    }
    const {x,y,z,pitch} = frame;
    board.position.y = y;
    const airborne = Math.max(0,y-rollingHeight);
    if (current) drawObstacle(current,frame,obstacleOpacity);
    const showRider=!rider.hasAttribute('hidden');
    const full=skater?.mesh.visible;
    let lift=0,body;
    if (current && (soles[0].visible || showRider || !conditions.hidden)) {
      // Cloth sampling also poses the rig; do it before obtaining the
      // destination pose from the recording's reusable sample buffers.
      if (full) skater.prepare(time);
      body=current.poseAt(soles,frame,Math.round(time),showRider);
      lift = Math.max(0,soles[0].position.y-y,soles[1].position.y-y);
    }
    const crown=full ? skater.pose(body,soles,time,blend) : 0;
    // Height changes don't change scale in plan view. Keep the bolts a stable
    // distance apart as the feet slide, with room for the board to turn.
    const side = Math.cos(elevation);
    const zoom = 1 + side*(airborne*.69 + Math.abs(pitch)*.26 + lift*.65);
    const verticalSpan = .59 + (1-side)*(current?.trick>=4 ? .46 : .30);
    const dx=showRider ? frame.riderX-x : 0, dz=showRider ? frame.riderZ-z : 0;
    const separation=Math.hypot(dx,dz);
    const top=full ? crown : showRider ? Math.max(body.upper.y,frame.riderY) : y+lift;
    const crossing=current?.obstacle ? 1-T.MathUtils.smoothstep(Math.abs(current.obstacle.x-x),.55,1.4) : 0;
    const framing=full ? Math.max((1.88+separation)/width,(1.87+side*Math.max(0,top-1.5)+separation)/height)
      : showRider ? Math.max((1.48+separation)/width,(1.45+side*Math.max(.75,top-.38)+separation)/height)
      : Math.max(1.005/width,verticalSpan/height)*zoom;
    const scale=(full ? framing : Math.max(framing,crossing*Math.max(1.64/width,(1.28+side*Math.max(.56,top-.14))/height)))/2;
    camera.left = -width*scale; camera.right = -camera.left;
    camera.top = height*scale*(1+2*pan);
    camera.bottom = height*scale*(-1+2*pan);
    camera.updateProjectionMatrix();
    const center=showRider ? top/2 : T.MathUtils.lerp(y-airborne*.19+lift*.38,Math.max(.82,top)/2,crossing*side);
    // Keep the original travel line fixed through the carve and jump.
    // Ease back into board tracking on the roll-away.
    const follow=current && (current.trick===1 || current.settings.carve) ? T.MathUtils.smoothstep(time,current.land,current.land+160) : 1;
    const lineZ=-z;
    centerline.visible=follow<1;
    centerline.position.z=lineZ;
    centerline.material.opacity=1-follow;
    const centerZ=showRider ? dz/2 : lineZ*(1-follow);
    // Present the skater from the toe side instead of looking through the hair.
    const distance=full ? -2 : 2;
    camera.position.set(dx/2+distance*Math.sin(azimuth)*side,center+2*Math.sin(elevation),centerZ+distance*Math.cos(azimuth)*side);
    camera.lookAt(dx/2,center,centerZ);
    stage.render(frame,azimuth,full);
    canvas.dataset.backend = 'webgpu';
    if (!current) return;
    if (showRider) drawRider(camera,width,height,current,frame,time,body);
    drawPushes(camera,width,height,frame,current,time);
    drawConditions?.(camera,width,height,time,body,soles,board);
    // A blended frame still shows the previous pose. Commit the selection
    // on the first complete draw, including a seek that ends the blend.
    if (onPresented && blend===1) {
      onPresented(current.trick);
      onPresented=null;
    }
  }
  let pan=0;
  function setView(name) {
    azimuth = (current?.settings.hand === -1 ? 0 : Math.PI) + (name === '3D' ? .55 : 0);
    angle=name;
    elevation = name === '3D' ? (skater?.mesh.visible ? .28 : .64) : name === 'Side' ? .08 : Math.PI/2-.001;
    camera.zoom=1;
    pan=0;
    selectCamera(name);
    draw();
  }
  // Pan is a fraction of the unzoomed frame height. Keep the point under
  // the wheel or pinch center at the same screen height while zooming.
  function reframe(factor,y,dy) {
    const anchor=.5-(y-canvas.getBoundingClientRect().top)/height;
    const before=camera.zoom;
    camera.zoom=T.MathUtils.clamp(before*factor,.5,12);
    pan=T.MathUtils.clamp(pan+anchor/before-(anchor-dy/height)/camera.zoom,-.5,.5);
    draw();
  }
  canvas.addEventListener('wheel',e=>{
    e.preventDefault();
    const pixels=(e.deltaY || e.deltaX)*(e.deltaMode===1 ? 16 : e.deltaMode===2 ? height : 1);
    if (e.shiftKey) reframe(1,e.clientY,-pixels);
    else reframe(Math.exp(-pixels*(e.ctrlKey ? .01 : .002)),e.clientY,0);
  },{passive:false});
  canvas.oncontextmenu=e=>e.preventDefault();
  const pointers=new Map();
  canvas.onpointerdown=e=>{
    if ((e.button!==0 && e.button!==2) || pointers.size===2) return;
    canvas.setPointerCapture(e.pointerId);
    pointers.set(e.pointerId,{x:e.clientX,y:e.clientY,pan:e.button===2});
  };
  canvas.onpointermove=e=>{
    const p=pointers.get(e.pointerId);
    if (!p) return;
    const dx=e.clientX-p.x,dy=e.clientY-p.y;
    if (pointers.size===2) {
      for (const other of pointers.values()) {
        if (other===p) continue;
        const before=Math.max(1,Math.hypot(p.x-other.x,p.y-other.y));
        const after=Math.max(1,Math.hypot(e.clientX-other.x,e.clientY-other.y));
        reframe(after/before,(p.y+other.y)/2,dy/2);
      }
    } else if (p.pan) reframe(1,p.y,dy);
    else {
      azimuth-=dx*.008;
      elevation=T.MathUtils.clamp(elevation+dy*.008,.025,Math.PI/2-.001);
      angle=null;
      selectCamera(null);
      draw();
    }
    p.x=e.clientX;
    p.y=e.clientY;
  };
  canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=e=>pointers.delete(e.pointerId);
  new ResizeObserver(([entry]) => {
    ({width,height} = entry.contentRect);
    stage.setSize(width,height);
    draw();
  }).observe(canvas);
  setView('3D');
  return {
    setView,
    setConditions(drawOverlay) { drawConditions=drawOverlay; },
    get hasSkater() { return !!skater; },
    setup(result,ready) {
      stopBlend();
      onPresented=ready;
      if ((current?.settings.hand ?? 1) !== result.settings.hand) azimuth += Math.PI;
      if (skater?.mesh.visible) {
        if (current.trick!==result.trick && !reducedMotion.matches) {
          Object.assign(from,frame);
          rotation.copy(board.quaternion);
          skater.capture();
          blend=0;
        }
        skater.setup(result,0);
      }
      current = result;
      for (const sole of soles) {
        sole.visible=showFeet && !skater?.mesh.visible;
        sole.scale.setScalar(current.settings.shoe);
      }
    },
    async loadSkater() {
      skater=await stage.loadSkater();
    },
    setDisplay(name) {
      const full=name==='Skater';
      stopBlend();
      if (full) skater.setup(current,time);
      if (skater) skater.mesh.visible=full;
      rider.toggleAttribute('hidden',name==='Feet');
      rider.querySelector('.skeleton').style.display=full ? 'none' : '';
      for (const sole of soles) sole.visible=!full && showFeet;
      if (angle==='3D') elevation=full ? .28 : .64;
      draw();
    },
    showFeet(value) {
      showFeet=value;
      for (const sole of soles) sole.visible=value && !skater?.mesh.visible;
      draw();
    },
    showCOM(value) { rider.classList.toggle('hide-com',!value); draw(); },
    showPushes(value) { pushes.toggleAttribute('hidden',!value); draw(); },
    seek(ms) {
      if (animation) stopBlend();
      time=ms;
      if (blend===0) canvas.setAttribute('data-transition','');
      draw();
      if (blend===0) {
        start=performance.now();
        animation=requestAnimationFrame(advance);
      }
    },
  };
}
