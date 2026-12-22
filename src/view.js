import * as T from 'three/webgpu';
import { makeBoard, texture } from './board.js';
import { steering } from './trucks.js';
import { pushOverlay } from './pushes.js';
import { footMotion } from './foot-motion.js';
import { riderOverlay } from './rider.js';

function grid(ctx, w) {
  ctx.strokeStyle = '#838da84f';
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
  gradient.addColorStop(0,'#15152a'); gradient.addColorStop(.55,'#20204196');
  gradient.addColorStop(1,'#23203a00');
  ctx.fillStyle = gradient; ctx.fillRect(0,0,w,w);
}

export async function createView(canvas, selectCamera) {
  const renderer = new T.WebGPURenderer({ canvas, alpha: true, antialias: true });
  await renderer.init();
  if (!renderer.backend.isWebGPUBackend) throw new Error('Enable WebGPU in a compatible browser to view the simulation.');
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  const scene = new T.Scene();
  const camera = new T.OrthographicCamera(-1,1,1,-1,.01,10);
  const { board, soles, tail, nose } = makeBoard();
  scene.add(...soles);
  const pushes = document.querySelector('#pushes');
  const drawPushes = pushOverlay(pushes);
  const rider=document.querySelector('#rider-overlay');
  const drawRider=riderOverlay(rider);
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
  const centerline = plane(2.88,.0025,texture(1024,4,(ctx,w)=>{
    ctx.fillStyle='#7467b485';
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
  let azimuth, elevation, width, height, current, time, moveFeet;
  const frame = {};
  function draw() {
    if (!current || !width || !height) return;
    current.at(time,frame);
    const {x,y,z,pitch,yaw,qx,qy,qz,qw} = frame;
    board.position.y = y;
    board.quaternion.set(qx,qy,qz,qw);
    const airborne = Math.max(0,y-.082);
    let lift = 0;
    if (soles[0].visible) {
      moveFeet(soles,frame,Math.round(time));
      lift = Math.max(0,soles[0].position.y-y,soles[1].position.y-y);
    }
    // Height changes don't change scale in plan view. Keep the bolts a stable
    // distance apart as the feet slide, with room for the board to turn.
    const side = Math.cos(elevation);
    const zoom = 1 + side*(airborne*.69 + Math.abs(pitch)*.26 + lift*.65);
    const verticalSpan = .59 + (1-side)*(current.trick>=4 ? .46 : .30);
    const showRider=!rider.hasAttribute('hidden');
    const dx=showRider ? frame.riderX-x : 0, dz=showRider ? frame.riderZ-z : 0;
    const separation=Math.hypot(dx,dz);
    const scale=showRider
      ? Math.max((1.36+separation)/width,(1.35+side*Math.max(.7,frame.riderY-.42)+separation)/height)/2
      : Math.max(1.005/width, verticalSpan/height)*zoom/2;
    camera.left = -width*scale; camera.right = -camera.left;
    camera.top = height*scale; camera.bottom = -camera.top;
    camera.updateProjectionMatrix();
    const center=showRider ? frame.riderY/2 : y-airborne*.19+lift*.38;
    // Keep the original travel line fixed through the carve and jump.
    // Ease back into board tracking on the roll-away.
    const follow=current.settings.boned || current.settings.carve ? T.MathUtils.smoothstep(time,current.land,current.land+160) : 1;
    const lineZ=-z;
    centerline.visible=follow<1;
    centerline.position.z=lineZ;
    centerline.material.opacity=1-follow;
    const centerZ=showRider ? dz/2 : lineZ*(1-follow);
    camera.position.set(dx/2+2*Math.sin(azimuth)*side,center+2*Math.sin(elevation),centerZ+2*Math.cos(azimuth)*side);
    camera.lookAt(dx/2,center,centerZ);
    ground.position.x = -x % .12;
    ground.position.z = -z % .12;
    ground.material.opacity = current.surface ? .99 : .68;
    shade.rotation.set(-Math.PI/2,yaw,0,'YXZ');
    shade.scale.set(1,1+airborne*3,1);
    shade.material.opacity = .41/(1+airborne*9);
    poseTail(frame.tailLean);
    poseNose(frame.noseLean);
    renderer.render(scene,camera);
    if (showRider) drawRider(camera,width,height,current,frame,time);
    drawPushes(camera,width,height,frame,current,time);
    canvas.dataset.backend = 'webgpu';
  }
  function setView(name) {
    azimuth = (current?.settings.hand === -1 ? 0 : Math.PI) + (name === '3D' ? .55 : 0);
    elevation = name === '3D' ? .64 : name === 'Side' ? .08 : Math.PI/2-.001;
    selectCamera(name);
    draw();
  }
  let drag;
  canvas.onpointerdown = e => {
    canvas.setPointerCapture(e.pointerId);
    drag = { x:e.clientX, y:e.clientY, azimuth, elevation };
  };
  canvas.onpointermove = e => {
    if (!drag) return;
    azimuth = drag.azimuth - (e.clientX-drag.x)*.008;
    elevation = T.MathUtils.clamp(drag.elevation + (e.clientY-drag.y)*.008,.025,Math.PI/2-.001);
    selectCamera(null); draw();
  };
  canvas.onlostpointercapture = () => { drag = null; };
  new ResizeObserver(([entry]) => {
    ({width,height} = entry.contentRect);
    renderer.setSize(width,height,false);
    draw();
  }).observe(canvas);
  setView('3D');
  return {
    setView,
    setup(result) {
      if (current && current.settings.hand !== result.settings.hand) azimuth += Math.PI;
      current = result;
      moveFeet = footMotion(current);
      for (const sole of soles) sole.scale.setScalar(current.settings.shoe);
    },
    showFeet(value) {
      for (const sole of soles) sole.visible = value;
      draw();
    },
    showPushes(value) { pushes.toggleAttribute('hidden',!value); draw(); },
    showRider(value) { rider.toggleAttribute('hidden',!value); draw(); },
    seek(ms) { time = ms; draw(); },
  };
}
