import * as T from 'three/webgpu';
import { axleX, boltOffset, halfWidth, innerBolt, mount, outerBolt, profile, railWidth } from './geometry.js';
import { outlinePoints, rim } from './sole.js';

export function texture(width, height, paint) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  paint(canvas.getContext('2d'), width, height);
  const map = new T.CanvasTexture(canvas);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 8;
  return map;
}

function grip(ctx, w, h) {
  let seed = 101;
  const image = ctx.createImageData(w, h);
  for (let i = 0; i < image.data.length; i += 4) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const v = 18 + 60 * (seed / 4294967296) ** 4;
    image.data[i] = v;
    image.data[i + 1] = v + 2;
    image.data[i + 2] = v + 9;
    image.data[i + 3] = 255;
  }
  ctx.putImageData(image, 0, 0);
  // Painted tail stripe and two offset deck marks.
  ctx.fillStyle = '#bda37a';
  ctx.fillRect(365, 0, 7, h);
  ctx.translate((.39 / .805) * w, h / 2);
  ctx.rotate(-.2);
  ctx.fillStyle = '#eeeeff';
  for (const x of [-44, 0]) {
    ctx.beginPath();
    ctx.moveTo(x - 10, 40); ctx.lineTo(x + 18, -40);
    ctx.lineTo(x + 50, -40); ctx.lineTo(x + 22, 40); ctx.fill();
  }
}

function graphic(ctx, w, h) {
  ctx.fillStyle = '#5438d6'; ctx.fillRect(0, 0, w, h);
  ctx.fillStyle = '#8a77ff';
  ctx.transform(1, 0, -.42, 1, 0, 0);
  for (let i = 0; i < w + h; i += 240) ctx.fillRect(i, 0, 130, h);
  ctx.fillStyle = '#ffffff'; ctx.textAlign = 'center';
  ctx.font = '1000 210px Arial'; ctx.fillText('SK8SIM', w*.56, h*.64);
}

function deckSurface(top, bottom = null) {
  const pos = [], uv = [], indices = [];
  const n = 112, m = bottom == null ? 16 : 3;
  for (let i = 0; i <= n; i++) {
    const x = .0125 - .4025*Math.cos(Math.PI*i/n);
    const width = halfWidth(x);
    for (let j = 0; j <= m; j++) {
      const z = width * (bottom == null ? 2*j/m - 1 : j < 2 ? -1 : 1);
      const y = bottom == null || j === 0 || j === 3 ? top : bottom;
      pos.push(x, profile(x,z) + y, z);
      uv.push(i/n, 1-j/m);
      if (i && j && (bottom == null || j !== 2)) {
        const p = i*(m+1)+j;
        indices.push(p-m-2,p-m-1,p, p-m-2,p,p-1);
      }
    }
  }
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(pos, 3));
  geometry.setAttribute('uv', new T.Float32BufferAttribute(uv, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

function sole(ctx, w, h, left) {
  ctx.fillStyle = 'white'; ctx.fillRect(0,0,w,h);
  // Viewed from above, the outline's arch is on the right: a left shoe.
  ctx.save();
  if (!left) { ctx.translate(w,0); ctx.scale(-1,1); }
  ctx.beginPath();
  for (const {x,y} of outlinePoints) ctx.lineTo(x,y);
  ctx.closePath();
  ctx.fillStyle = left ? '#7454fc' : '#ff792e';
  ctx.fill();
  ctx.lineWidth = 7; ctx.strokeStyle = '#ffffff'; ctx.stroke();
  ctx.save(); ctx.clip();
  ctx.lineWidth = 4; ctx.strokeStyle = '#ffffff52';
  for (let y = 28; y < h; y += 26) {
    ctx.beginPath(); ctx.moveTo(10,y); ctx.lineTo(115,y+26); ctx.lineTo(w-10,y); ctx.stroke();
  }
  ctx.restore();
  // Ball pressure center is 28% of the shoe length behind the toe.
  ctx.beginPath(); ctx.arc(w/2,h*.28,24,0,2*Math.PI);
  ctx.fillStyle = '#221f34'; ctx.fill(); ctx.strokeStyle = 'white'; ctx.lineWidth = 9; ctx.stroke();
  ctx.restore();
  ctx.translate(120,326);
  ctx.beginPath(); ctx.arc(0,0,63,0,2*Math.PI);
  ctx.fillStyle = 'white'; ctx.fill();
  ctx.fillStyle = left ? '#5936db' : '#df5612';
  ctx.textAlign = 'center'; ctx.font = 'bold 85px Arial';
  ctx.fillText(left ? 'L' : 'R',0,30);
}

export function makeBoard() {
  const board = new T.Group();
  const metal = new T.MeshStandardMaterial({ color: 0x9da1ab, metalness: .52, roughness: .3 });
  const rubber = new T.MeshStandardMaterial({ color: 0x262333 });
  const urethane = new T.MeshStandardMaterial({ color: 0xfff7df });
  const add = (geometry, material, x = 0, y = 0, z = 0, parent = board) => {
    const mesh = new T.Mesh(geometry,material);
    mesh.position.set(x,y,z); parent.add(mesh); return mesh;
  };
  const laminate = [.006,.004,.0025,.0007,-.001,-.004,-.006];
  [0x211d32,0xe3ad73,0x824022,0xe3ae72,0xd09757,0x5637cb].forEach((color,i) => {
    add(deckSurface(laminate[i], laminate[i+1]), new T.MeshStandardMaterial({ color, side:T.DoubleSide }));
  });
  add(deckSurface(.006), new T.MeshStandardMaterial({ map:texture(2048,512,grip) }));
  add(deckSurface(-.006), new T.MeshStandardMaterial({ map:texture(1536,384,graphic), side:T.BackSide }));
  const bolt = new T.CylinderGeometry(.0044,.0044,.001,12);
  const base = new T.BoxGeometry(.07,.009,.054);
  const socket = new T.CylinderGeometry(.011,.009,.023,16);
  const kingpin = new T.CylinderGeometry(.005,.005,.049,12);
  const barrel = new T.CylinderGeometry(.014,.014,.020,24);
  const cone = new T.CylinderGeometry(.013,.010,.011,24);
  const locknut = new T.CylinderGeometry(.008,.008,.007,6);
  const pivot = new T.CylinderGeometry(.007,.013,.031,16);
  const arm = new T.CylinderGeometry(.011,.013,.027,16);
  const seat = new T.CylinderGeometry(.016,.016,.009,24);
  const axle = new T.CylinderGeometry(.009,.009,.126,20);
  const wheel = new T.LatheGeometry([
    [.008,-.012],[.018,-.015],[.023,-.015],[.026,-.013],[.027,-.009],
    [.027,.009],[.026,.013],[.023,.015],[.018,.015],[.012,.011],[.008,.011],
  ].map(p => new T.Vector2(...p)),48);
  wheel.rotateX(Math.PI/2);
  const bearing = new T.CylinderGeometry(.011,.011,.027,24);
  const nut = new T.CylinderGeometry(.006,.006,.0106,6);
  const wheelRim = new T.TorusGeometry(.021,.00085,6,48);
  function truck(end) {
    const x = end*axleX;
    add(base,metal,end*mount,-.010);
    add(socket,metal,x+end*.023,-.025);
    const pin = new T.Group();
    pin.position.set(x-end*.024,-.042,0);
    pin.rotation.z = -end*.30;
    board.add(pin);
    add(kingpin,metal,0,.004,0,pin);
    add(barrel,rubber,0,.014,0,pin);
    add(cone,rubber,0,-.0095,0,pin);
    add(locknut,metal,0,-.0185,0,pin);

    // The hanger rocks between the fixed pivot cup and the two bushings.
    const hanger = new T.Group();
    hanger.position.set(x,-.055,0);
    board.add(hanger);
    add(pivot,metal,end*.0115,.0105,0,hanger).rotation.z = -end*.83;
    add(arm,metal,-end*.012,.0065,0,hanger).rotation.z = end*1.07;
    add(seat,metal,-end*.024,.013,0,hanger).rotation.z = pin.rotation.z;
    add(axle,metal,0,0,0,hanger).rotation.x = Math.PI/2;
    const wheels = [-1,1].map(sign => {
      for (const row of [innerBolt,outerBolt]) add(bolt,metal,end*row,.0065,sign*boltOffset);
      const z = sign*.076;
      const tire = add(wheel,urethane,0,0,z,hanger);
      tire.rotation.y = sign < 0 ? Math.PI : 0;
      add(wheelRim,rubber,0,0,z+sign*.015,hanger);
      add(bearing,rubber,0,0,z,hanger).rotation.x = Math.PI/2;
      add(nut,metal,0,0,sign*(railWidth-.0053),hanger).rotation.x = Math.PI/2;
      return tire;
    });
    return { end, hanger, wheels };
  }
  const tail = truck(-1), nose = truck(1);
  // Extruded soles stay readable edge-on. Their local origin is the same
  // ball-of-foot point as the pressure marker, at every shoe length.
  const soles = [true,false].map(left => {
    const map = texture(240,576,(ctx,w,h) => sole(ctx,w,h,left));
    const points = rim.map(({x,z})=>new T.Vector2(left ? x : -x,-z));
    const geometry = new T.ExtrudeGeometry(new T.Shape(points),{depth:.048,bevelEnabled:false});
    const {position,uv}=geometry.attributes;
    for (let i=0;i<position.count;i++) uv.setXY(i,.5-position.getX(i)/.39,.72-position.getY(i));
    geometry.rotateX(-Math.PI/2);
    const face = new T.MeshBasicMaterial({map});
    const edge = new T.MeshStandardMaterial({color:left ? 0x927dff : 0xff924d});
    return new T.Mesh(geometry,[face,edge]);
  });
  return { board, soles, tail, nose };
}
