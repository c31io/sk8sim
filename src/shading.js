import { NormalRGPacking } from 'three/webgpu';
import { attribute, bitangentView, cameraViewMatrix, lightTargetDirection, materialColor,
  mix, normalMap, normalView, objectWorldMatrix, positionGeometry, positionViewDirection,
  shadow, smoothstep, texture, uv, vec2, vec3, vec4 } from 'three/tsl';

// Visual reference: https://studio.warfarin.wiki/char?id=chr_0036_jsspsi
// D is sRGB. The auxiliary PMX maps are data, including the response
// curves (RD), highlight tables (RS) and packed surface channels (P).
function detail(sample,strength) {
  const normal=normalMap(sample,vec2(strength,-strength));
  normal.unpackNormalMode=NormalRGPacking;
  return normal;
}

function ramp(map,x) {
  return texture(map,vec2(x,.5)).rgb;
}

function shorts(enabled,color,light) {
  // Bind coordinates keep the cuffs fixed across the fitted hip panel
  // and the upper thighs, independent of the current knee flexion.
  const y=positionGeometry.y;
  const covered=enabled.and(attribute('shorts','float').greaterThan(.5))
    .and(y.greaterThanEqual(.69)).and(y.lessThan(.95));
  const trim=smoothstep(.695,.697,y).sub(smoothstep(.703,.705,y));
  const fabric=mix(vec3(.78,.90,.89),vec3(.30,.60,.56),trim);
  return covered.select(fabric.mul(mix(vec3(.52,.58,.71),vec3(1),light)),color);
}

export function studioShading(load,head,safetyPants,key) {
  const actor=id=>load(`other tex/T_actor_jsspsi_${id}.png`);
  const common=id=>load(`other tex/T_actor_common_${id}.png`);
  const light=lightTargetDirection(key);
  const visibility=shadow(key).x;
  const view=positionViewDirection;
  const halfway=light.add(view).normalize();
  const base=materialColor.rgb;
  const facing=normalView.dot(view).abs();
  // Rim light belongs to the lit surface, inside the separate ink hull.
  const rim=smoothstep(.17,.52,facing).oneMinus().mul(smoothstep(-.16,.48,normalView.dot(light)))
    .mul(visibility);

  async function face() {
    const [sdf,rd]=await Promise.all([common('female_face_01_SDF'),common('face_01_RD')]);
    // The distance field gives the terminator for light from -X. Mirror
    // around the nose for +X. Both axes follow the posed head, not the hips.
    const axes=objectWorldMatrix(head);
    const side=light.dot(cameraViewMatrix.transformDirection(axes.element(0).xyz));
    const front=light.dot(cameraViewMatrix.transformDirection(axes.element(2).xyz));
    const u=side.greaterThan(0).select(uv().x.oneMinus(),uv().x);
    const field=texture(sdf,vec2(u,uv().y)).b;
    const angle=front.atan(side.abs().max(.001)).div(Math.PI);
    const lit=smoothstep(.45,.55,field.add(angle)).mul(visibility.mul(.42).add(.58));
    const diffuse=ramp(rd,lit.mul(.36).add(.47));
    return base.mul(vec3(1.73,1.79,1.84)).mul(diffuse.mul(.61).add(.39));
  }

  async function body() {
    const [n,rd]=await Promise.all([actor('body_01_N'),common('body_01_RD')]);
    const incidence=detail(texture(n),.65).dot(light);
    const lit=incidence.mul(.55).add(.48).saturate().mul(visibility);
    const diffuse=ramp(rd,lit.mul(.44).add(.41));
    const skin=base.mul(vec3(1.61,1.63,1.68)).mul(diffuse.mul(.65).add(.35));
    return shorts(safetyPants,skin,lit);
  }

  async function hair() {
    const [n,p,st,rd,rs,line]=await Promise.all([actor('hair_01_HN'),actor('hair_01_P'),
      actor('hair_01_ST'),common('hair_03_RD'),actor('hair_01_RS'),common('hairline_03_M')]);
    // HN stores two tangent-space normals. BA rounds each lock; RG is
    // the finer fibre relief. Don't let the glint flatten the entire cap.
    const hn=texture(n), mask=texture(p);
    const lock=detail(vec4(hn.ba,0,1),.82);
    const fibre=detail(hn,.9);
    const incidence=lock.dot(light).mul(.7).add(fibre.dot(light).mul(.3));
    const lit=incidence.mul(.58).add(.44).saturate().mul(visibility.mul(.76).add(.24));
    const diffuse=ramp(rd,lit.mul(.57).add(.43)).mul(.92).add(.13);
    const tint=mix(vec3(1.32,1.39,1.16),vec3(.49,.81,.83),mask.r);
    const groove=mask.b.mul(mask.b).mul(.68).add(.32);
    const albedo=base.mul(tint).mul(diffuse).mul(groove);
    // The shine mask follows the parting, the buns and each trailing
    // lock. Shift its lobe along the strand rather than across the head.
    const along=bitangentView.dot(halfway).add(mask.a.sub(.5).mul(.24));
    const sheen=texture(rs,vec2(fibre.dot(halfway).saturate(),along.abs().oneMinus())).rgb;
    const strands=texture(line).r;
    const band=mask.g.mul(texture(st).r.mul(.56).add(.44)).mul(lit);
    const glint=sheen.dot(vec3(.12,.13,.035)).mul(band);
    const shine=base.mul(vec3(1,.97,.76)).mul(glint.add(strands.mul(band).mul(.18)));
    const color=albedo.add(shine).add(rim.mul(vec3(.10,.14,.14)).mul(mask.b));
    return vec4(color,1);
  }

  async function cloth(name) {
    const tail=name==='尾鬃', ribbon=name==='Cloth2';
    const id=tail ? 'cloth_04' : ribbon ? 'cloth_02' : 'cloth_01';
    const [n,p,e,rd,rs]=await Promise.all([actor(id+'_N'),actor(id+'_P'),tail ? null : actor(id+'_E'),
      common('cloth_04_RD'),common('cloth_04_RS')]);
    const normal=detail(texture(n),.83), surface=texture(p);
    const metal=surface.r, occlusion=surface.b.mul(.46).add(.54);
    const lit=normal.dot(light).mul(.48).add(.52).saturate().mul(visibility);
    const diffuse=ramp(rd,lit.mul(.76).add(.23));
    const albedo=base.mul(diffuse.mul(.94).add(.46)).mul(occlusion);
    const gloss=normal.dot(halfway).saturate().pow(mix(12,100,surface.a));
    const spec=texture(rs,vec2(gloss,surface.a)).rgb.mul(gloss).mul(lit);
    const reflectance=mix(vec3(.065),base.mul(.78).add(.12),metal);
    let color=albedo.add(spec.mul(reflectance));
    if (e) color=color.add(texture(e).rgb.mul(surface.g).mul(.75));
    return name==='Cloth1' ? shorts(safetyPants,color,lit) : color;
  }

  return async name=>{
    const skin=name==='面' || name==='肌';
    let color;
    if (name==='面') color=await face();
    else if (name==='肌') color=await body();
    else if (name==='发') return hair();
    else if (name.startsWith('Cloth') || name==='尾鬃') color=await cloth(name);
    else return vec4(base.mul(name.startsWith('目') ? 1.75 : 1.15),1);
    const highlight=vec3(.9,.98,1).mul(rim).mul(skin ? .08 : .19);
    return vec4(color.add(highlight),1);
  };
}
