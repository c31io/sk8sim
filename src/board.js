import * as T from 'three/webgpu';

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

// Rounded outline, transverse concave, and distinct nose/tail bends. Shared by
// the ply edges, graphics and contact decals so each follows the deck radius.
function profile(x, z) {
  const nose = x > 0;
  const bend = Math.max(0, (Math.abs(x) - .211) / (nose ? .204 : .179));
  return (nose ? .052 : .039) * bend ** 1.55 + .006 * (z/.103) ** 2 * (1-bend);
}

function deckSurface(top, bottom = null) {
  const pos = [], uv = [], indices = [];
  const n = 112, m = bottom == null ? 16 : 3;
  for (let i = 0; i <= n; i++) {
    const x = .0125 - .4025*Math.cos(Math.PI*i/n);
    const r = Math.max(0, (Math.abs(x-.0125)-.285)/.1175);
    const width = .103 * Math.sqrt(Math.max(0, 1 - r*r));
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
  if (!left) { ctx.translate(w,0); ctx.scale(-1,1); }
  const outline = new Path2D('M 120 9 C 199 4 239 67 233 164 C 229 239 185 285 192 361 C 199 429 219 484 181 533 C 145 578 58 565 34 502 C 14 450 43 347 31 289 C -7 135 3 26 120 9 Z');
  ctx.fillStyle = left ? '#7454fc' : '#ff792e';
  ctx.fill(outline);
  ctx.lineWidth = 7; ctx.strokeStyle = '#ffffff'; ctx.stroke(outline);
  ctx.save(); ctx.clip(outline);
  ctx.lineWidth = 4; ctx.strokeStyle = '#ffffff52';
  for (let y = 28; y < h; y += 26) {
    ctx.beginPath(); ctx.moveTo(10,y); ctx.lineTo(115,y+26); ctx.lineTo(w-10,y); ctx.stroke();
  }
  ctx.restore();
  ctx.translate(120,266);
  if (!left) ctx.scale(-1,1);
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
  const add = (geometry, material, x = 0, y = 0, z = 0) => {
    const mesh = new T.Mesh(geometry,material);
    mesh.position.set(x,y,z); board.add(mesh); return mesh;
  };
  const laminate = [.006,.004,.0025,.0007,-.001,-.004,-.006];
  [0x211d32,0xe3ad73,0x824022,0xe3ae72,0xd09757,0x5637cb].forEach((color,i) => {
    add(deckSurface(laminate[i], laminate[i+1]), new T.MeshStandardMaterial({ color, side:T.DoubleSide }));
  });
  add(deckSurface(.006), new T.MeshStandardMaterial({ map:texture(2048,512,grip) }));
  add(deckSurface(-.006), new T.MeshStandardMaterial({ map:texture(1536,384,graphic), side:T.BackSide }));
  const bolt = new T.CylinderGeometry(.0044,.0044,.001,12);
  const axle = new T.CylinderGeometry(.009,.009,.155,20);
  const wheel = new T.LatheGeometry([
    [.008,-.012],[.018,-.015],[.023,-.015],[.026,-.013],[.027,-.009],
    [.027,.009],[.026,.013],[.023,.015],[.018,.015],[.012,.011],[.008,.011],
  ].map(p => new T.Vector2(...p)),48);
  wheel.rotateX(Math.PI/2);
  const bearing = new T.CylinderGeometry(.011,.011,.027,24);
  const nut = new T.CylinderGeometry(.006,.006,.032,6);
  const rim = new T.TorusGeometry(.021,.00085,6,48);
  for (const side of [-1,1]) {
    const x = side*.18;
    add(new T.BoxGeometry(.07,.009,.054),metal,x,-.011);
    add(new T.CylinderGeometry(.021,.013,.046,16),metal,x,-.032).rotation.z = side*.25;
    add(axle,metal,x,-.055).rotation.x = Math.PI/2;
    add(new T.CylinderGeometry(.013,.013,.011,16),rubber,x-side*.023,-.037);
    for (const sign of [-1,1]) {
      for (const dx of [-.026,.026]) add(bolt,metal,x+dx,.0065,sign*.021);
      const z = sign*.076;
      add(wheel,urethane,x,-.055,z).rotation.y = sign < 0 ? Math.PI : 0;
      add(rim,rubber,x,-.055,z+sign*.015);
      add(bearing,rubber,x,-.055,z).rotation.x = Math.PI/2;
      add(nut,metal,x,-.055,z).rotation.x = Math.PI/2;
    }
  }
  const soles = [true,false].map(left => {
    const map = texture(240,576,(ctx,w,h) => sole(ctx,w,h,left));
    const mesh = add(new T.PlaneGeometry(.107,.253,8,24), new T.MeshBasicMaterial({
      map, transparent:true, opacity:.91, depthWrite:false, side:T.DoubleSide,
    }));
    mesh.renderOrder = 3;
    return mesh;
  });
  function place(feet) {
    soles.forEach(({geometry},i) => {
      const { x, z } = feet[i];
      const { position, uv } = geometry.attributes;
      const a = x > 0 ? .28 : -.15;
      for (let j = 0; j < position.count; j++) {
        const u = (uv.getX(j)-.5)*.107, v = (.5-uv.getY(j))*.253;
        const px = x + u*Math.cos(a) + v*Math.sin(a);
        const pz = z + v*Math.cos(a) - u*Math.sin(a);
        position.setXYZ(j,px,profile(px,pz)+.010,pz);
      }
      position.needsUpdate = true;
      geometry.computeBoundingSphere();
    });
  }
  return { board, soles, place };
}
