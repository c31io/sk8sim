import { NormalRGPacking, RepeatWrapping } from 'three/webgpu';
import { attribute, bitangentView, cameraViewMatrix, float, lightTargetDirection, luminance, materialColor,
  mix, normalMap, normalView, objectWorldMatrix, positionGeometry, positionViewDirection,
  shadow, smoothstep, sRGBTransferEOTF, sRGBTransferOETF, tangentGeometry, tangentView,
  texture, uv, vec2, vec3, vec4 } from 'three/tsl';

// Si's default lighting in https://studio.warfarin.wiki/char?id=chr_0036_jsspsi.
// TSL works in linear RGB and view space. Color maps are decoded as sRGB;
// packed channels, normal maps and response curves are linear data.
function detail(sample) {
  const normal=normalMap(sample,vec2(1,-1));
  normal.unpackNormalMode=NormalRGPacking;
  return normal;
}

function saturation(rgb,amount) {
  return mix(vec3(luminance(rgb)),rgb,amount).max(0);
}

function highlightChroma(rgb) {
  const bright=luminance(rgb).sub(.5).clamp(0,.5);
  return saturation(rgb,bright.mul(bright).add(1));
}

// The viewer compresses highlights in a wider gamut, then restores the
// brightest channel on emissive details. Apply this once, after all lobes.
function display(rgb) {
  const wide=vec3(rgb.dot(vec3(.613192,.339512,.047366)),rgb.dot(vec3(.070206,.916336,.01345)),
    rgb.dot(vec3(.020619,.109568,.869606))).max(0);
  const weights=vec3(.272229,.674082,.053689);
  const value=wide.dot(weights);
  const x=mix(vec3(value),wide,1.08).max(0).mul(mix(.895,1,smoothstep(0,.3,value)));
  const mapped=x.mul(x.mul(2.785085).add(.107772)).div(x.mul(x.mul(2.936045).add(.887122)).add(.806889));
  const c=mix(vec3(mapped.dot(weights)),mapped,.93);
  const out=vec3(c.dot(vec3(1.705052,-.621791,-.083259)),c.dot(vec3(-.130257,1.140803,-.010548)),
    c.dot(vec3(-.024003,-.128969,1.152972)));
  const peak=out.r.max(out.g).max(out.b).max(.00001);
  return mix(out,out.div(peak).saturate(),x.dot(weights).sub(.5).div(1.5).saturate()).saturate();
}

// The skin LUT is a 32³ cube laid out as 32 adjacent blue slices.
function skinShadow(lut,base) {
  const c=sRGBTransferOETF(base).mul(31);
  const slice=c.b.floor();
  const y=c.g.add(.5).div(32).oneMinus();
  const sample=z=>texture(lut,vec2(z.mul(32).add(c.r).add(.5).div(1024),y)).level(0).rgb;
  return sRGBTransferEOTF(mix(sample(slice),sample(slice.add(1).min(31)),c.b.fract()));
}

function shorts(enabled,color,light) {
  // Match the stockings' blue-grey knit and pale celadon edging. Use bind
  // height so the two materials share the same seam throughout the tuck.
  const y=positionGeometry.y;
  const covered=enabled.and(attribute('shorts','float').greaterThan(.5))
    .and(y.greaterThanEqual(.69)).and(y.lessThan(.95));
  const trim=smoothstep(.695,.697,y).sub(smoothstep(.703,.705,y));
  const fabric=mix(vec3(.235,.355,.425),vec3(.55,.78,.76),trim);
  // Use the smooth skinned normals for the fill under the dress. The
  // fitted panel is too coarse for face normals to look like knitwear.
  const fold=normalView.dot(positionViewDirection).abs();
  const fill=fold.mul(.38).add(.72);
  return covered.select(fabric.mul(fill.add(light.mul(.82))),color);
}

export function studioShading(load,head,safetyPants,key) {
  const actor=(id,color=false)=>load(`other tex/T_actor_jsspsi_${id}.png`,color);
  const common=(id,color=false)=>load(`other tex/T_actor_common_${id}.png`,color);
  const light=lightTargetDirection(key), visibility=shadow(key).x;
  const view=positionViewDirection, base=materialColor.rgb;
  const up=cameraViewMatrix.transformDirection(vec3(0,1,0));
  const axes=objectWorldMatrix(head);
  const headAxis=i=>cameraViewMatrix.transformDirection(axes.element(i).xyz);
  const right=headAxis(0), crown=headAxis(1), forward=headAxis(2);
  const rim=smoothstep(.17,.52,normalView.dot(view).abs()).oneMinus()
    .mul(smoothstep(-.16,.48,normalView.dot(light))).mul(visibility);

  function lighting(n,rd,occlusion,indirect,{
    skin=false,incidence=n.dot(light).sub(.1),cast=visibility,fillShadow=cast,dye=base
  }={}) {
    const ramp=x=>texture(rd,vec2(x.mul(.5).add(.5).clamp(.002,.998),.5));
    const keyRamp=ramp(incidence);
    const lit=keyRamp.a.min(occlusion).min(cast);
    const fill=occlusion.mul(fillShadow).mul(skin ? 1 : ramp(n.dot(view)).a);
    const shade=indirect.mul(.48);
    const ambient=mix(saturation(shade.mul(.65),1.2),shade,fill.add(keyRamp.a).saturate());
    const diffuse=mix(ambient,dye.mul(.96),lit);
    const {r,g,b}=keyRamp;
    const chroma=r.max(g).max(b).sub(r.min(g).min(b));
    const dyed=diffuse.mul(mix(vec3(1),keyRamp.rgb,chroma));
    const albedo=dyed.mul(luminance(diffuse).div(luminance(dyed).max(.001)).min(1.5));
    const sky=skin ? vec3(1.1,.9816,.9776) : vec3(1.1);
    const tint=skin ? vec3(1.2604,.7396,.7396) : vec3(.8491,.8958,1.1509);
    const vertical=skin ? vec3(.725) : n.dot(up).add(.15).saturate().mul(1.5).add(.5);
    const ambientGain=skin ? mix(vec3(luminance(sky)),sky,lit) : sky;
    const gain=sky.mul(mix(tint,vec3(1),lit).mul(vertical).mul(.2877)).add(ambientGain.mul(2));
    return {lit,color:albedo.mul(gain),specular:gain.mul(lit.mul(.5).add(.5).pow(2))};
  }

  // Shared by skin, ornaments and the tail. Integrate the normal variance
  // over a pixel before evaluating the narrow specular distribution.
  function gloss(n,rough) {
    const dx=n.dFdx(), dy=n.dFdy();
    const variance=dx.dot(dx).add(dy.dot(dy)).mul(.3).min(.2);
    const a2=rough.pow(4).max(1/16384).add(variance).min(1);
    const bounce=view.add(up.mul(light.dot(up).sub(view.dot(up)))).normalize();
    const half=light.add(bounce.mul(2)).add(view.mul(3)).normalize();
    const nv=n.dot(view).saturate(), nh=n.dot(half);
    const distribution=a2.div(nh.mul(nh).mul(a2.sub(1)).add(1).pow(2));
    const strength=distribution.mul(.5).div(nv.mul(2).add(a2.sqrt()).add(.0001)).clamp(0,20);
    return {strength,angle:nv.mul(nv),peak:distribution.mul(a2.add(.0001))};
  }

  async function skin(name) {
    const face=name==='面', body=name==='肌';
    const [normal,rd,lut,highlight,sdf,regions]=await Promise.all([
      actor(body ? 'body_01_N' : 'face_01_N'),common('body_01_RD'),common('femaleskincolor01_lut_D'),
      face && common('face_01_hl_M'),face && common('female_face_01_SDF'),face && common('female_face_01_cm_M')
    ]);
    const n=detail(texture(normal));
    let incidence=n.dot(light).sub(.1), cast=visibility, fillShadow=visibility;
    let scatter=float(.3), glossMask=float(1);
    if (face) {
      const side=light.dot(right), front=light.dot(forward);
      const cosine=front.div(vec2(side,front).length().max(.0001));
      const u=side.lessThan(0).select(uv().x,uv().x.oneMinus());
      const field=texture(sdf,vec2(u,uv().y));
      const edge=cosine.oneMinus().clamp(.002,1.998);
      const terminator=smoothstep(edge.sub(1).max(0),edge.min(1),field.r.add(field.g).mul(.5));
      const mask=texture(regions);
      incidence=mix(terminator.mul(2).sub(1).add(cosine.max(0)),incidence,mask.g);
      const gaze=vec2(view.dot(right),view.dot(forward));
      const profile=gaze.y.div(gaze.length().max(.0001));
      cast=mix(1,visibility,mask.b.mul(smoothstep(.25,.75,profile).oneMinus()).max(mask.g));
      fillShadow=mix(1,cast,mask.g);
      scatter=mix(.7,.3,mask.b).mul(mask.r).mul(mix(profile.add(.5).saturate(),1,mask.g));
      glossMask=mask.g;
    }
    // Only the face atlas differs appreciably from Studio's skin albedo.
    const pigment=face ? base.pow(vec3(.847,.982,.961)) : base;
    const edge=n.dot(view).saturate().oneMinus().mul(.85).mul(scatter);
    const dye=pigment.mul(mix(vec3(1),vec3(.6376,.3763,.2961),edge));
    const {color,lit,specular}=lighting(n,rd,materialColor.a,skinShadow(lut,pigment),
      {skin:true,incidence,cast,fillShadow,dye});
    const sheen=gloss(n,float(.742)).strength.mul(.04*.454).mul(glossMask);
    let result=color.add(specular.mul(sheen));
    if (face) {
      const shift=vec2(view.dot(right).mul(-.03),0);
      result=result.add(texture(highlight,uv().add(shift)).rgb.mul(specular));
    }
    return body ? shorts(safetyPants,result,lit) : result;
  }

  async function eyes(name) {
    const iris=name==='目', glint=name==='目HL';
    const [rd,lut,atlas,reflection]=await Promise.all([common('face_01_RD'),
      !iris && !glint && common('femaleskincolor03_lut_D'),iris && actor('iris_01_D',true),
      iris && common('matcap_08_D',true)]);
    // The projected light rotates around the head without putting a
    // hard upper-lid shadow across the whole eye.
    const horizontal=light.sub(crown.mul(light.dot(crown)));
    const incidence=normalView.dot(horizontal).div(horizontal.length().max(.0001)).sub(.1);
    const options={incidence,cast:float(1)};
    if (!iris && !glint) return lighting(normalView,rd,float(1),skinShadow(lut,base),options).color;

    // The PMX splits the small painted glints out of the iris mesh.
    // Only the circular iris receives parallax and a corneal reflection.
    const centered=uv().sub(.5);
    const weight=smoothstep(.05,.25,centered.dot(centered)).oneMinus();
    const offset=vec2(tangentView.dot(view),bitangentView.dot(view)).mul(vec2(.1,.025)).mul(weight);
    const sample=iris ? texture(atlas,uv().sub(offset)) : materialColor;
    const pigment=sample.rgb.pow(vec3(1.011,1.074,1.062));
    const dye=pigment.mul(mix(vec3(1),vec3(.8811,.9992,1),sample.a)).mul(glint ? 2 : 1);
    const {color,lit}=lighting(normalView,rd,float(1),saturation(pigment,1.4).mul(.55),{...options,dye});
    if (glint) return color;
    const xy=centered.mul(-1.472);
    const z=xy.dot(xy).oneMinus().max(0).sqrt();
    const cornea=tangentView.mul(xy.x).add(bitangentView.mul(xy.y)).add(normalView.mul(z)).normalize();
    const cap=texture(reflection,cornea.xy.mul(vec2(.5,-.5)).add(.5));
    const reflected=cap.rgb.mul(.498).add(vec3(.3817,1.0337,2.3253).mul(cap.a));
    return color.add(reflected.mul(lit.mul(.5).add(.5)));
  }

  async function hair() {
    const [n,p,rd,rs,line]=await Promise.all([actor('hair_01_HN'),actor('hair_01_P'),
      common('hair_03_RD'),actor('hair_01_RS'),common('hairline_03_M')]);
    const hn=texture(n), mask=texture(p);
    // RG lights the fibres; BA describes the smooth lock for both shine
    // lobes. Long locks switch from the head axis to their deformed UV flow.
    const fibre=detail(hn), lock=detail(vec4(hn.ba,0,1));
    // Median linear-light powers from corresponding texels of the
    // archive and Studio albedo. Leave the two shine lobes untinted.
    // Reserve the reflective fraction before tone mapping. Otherwise
    // the broad key alone drives pale locks into the highlight shoulder.
    const reflectance=mask.g.mul(.37);
    const dye=base.pow(vec3(1.225,1.216,1.234)).mul(reflectance.oneMinus());
    const {color,specular}=lighting(fibre,rd,mask.b,saturation(dye,1.12).mul(.5),{dye});
    // The bent lock, not the geometric normal, defines the shine plane.
    // PMX V increases down the atlas, opposite Studio's tangent frame.
    const across=mix(lock.cross(crown),tangentView.negate(),mask.r);
    const strand=lock.cross(across).mul(mix(1,tangentGeometry.w,mask.r));
    const horizontal=v=>vec2(v.dot(right),v.dot(forward));
    const azimuth=v=>v.div(v.length().max(.0001));
    const facing=azimuth(horizontal(lock)).dot(azimuth(horizontal(view))).saturate().pow(2.32);
    const reflected=right.mul(view.dot(right)).add(forward.mul(view.dot(forward))).add(crown.mul(light.dot(up)));
    const half=reflected.mul(2).add(light).normalize().add(view).normalize();
    const along=strand.normalize().dot(half);
    // The fringe can be only a few pixels tall at skating distance.
    // Broaden the lobe by the pixel's angular variance (box filter,
    // variance 1/12), conserving its area after the nonlinear lookup.
    const dx=along.dFdx(), dy=along.dFdy();
    const width=dx.mul(dx).add(dy.mul(dy)).mul(200/12).add(1).sqrt();
    const angle=along.div(width);
    const primary=angle.mul(angle).oneMinus().saturate().pow(100).mul(mask.g);
    const row=along.greaterThan(0).select(facing.mul(facing),0);
    const band=texture(rs,vec2(primary,row.oneMinus()).clamp(.002,.998)).rgb.mul(primary).mul(facing).div(width);
    const outside=band.r.max(band.g).max(band.b).oneMinus();
    const shift=strand.sub(lock.mul(.16)).normalize().dot(half);
    const secondary=shift.mul(shift).oneMinus().saturate().pow(23).mul(mask.a).mul(facing).mul(outside);
    const shine=band.mul(reflectance).add(vec3(.0414,.088,.0856).mul(secondary));
    line.wrapS=RepeatWrapping;
    const strokes=texture(line,vec2(uv().x.mul(8).sub(.45),uv().y)).r;
    const streak=strokes.mul(mask.g).mul(outside).mul(.3);
    const strands=saturation(color.mul(streak.oneMinus()),streak.mul(.66).add(1));
    return strands.add(shine.mul(specular));
  }

  function fabricHighlight(n,surface,ramp,sheer) {
    // The garment uses a stepped lobe, not the metal distribution.
    // Alpha is smoothness in P; red tints the highlight with the fabric.
    const cosine=n.dot(light.add(view).normalize()).saturate();
    const exponent=mix(3,9,surface.a).exp2();
    const lobe=smoothstep(.35,.6,cosine.pow(exponent).mul(surface.a));
    const tint=texture(ramp,vec2(cosine,surface.a.oneMinus())).rgb;
    const spec=mix(tint,tint.mul(base).mul(2),surface.r);
    return spec.mul(lobe).mul(n.dot(light).max(0).sign()).mul(sheer ? 1.1 : .55);
  }

  function inlayReflection(pattern) {
    // This ornament uses a single layer of parallax. Intersect the ray
    // with the sampled height instead of sliding its painted gold detail.
    const slope=vec2(tangentView.dot(view),bitangentView.dot(view)).div(normalView.dot(view).max(.001));
    const ray=slope.mul(-.107);
    const height=texture(pattern,ray).grad(uv().dFdx(),uv().dFdy()).r;
    const reflected=texture(pattern,ray.div(height.add(1))).r;
    return vec3(.3662,.4876,.521).mul(reflected).mul(materialColor.a);
  }

  async function cloth(name) {
    const tail=name==='尾鬃', ornament=name==='Cloth2', sheer=name==='Cloth1Alpha';
    const id=tail ? 'cloth_04' : ornament ? 'cloth_02' : 'cloth_01';
    const [n,p,e,rd,rs,pattern]=await Promise.all([
      actor(id+'_N'),actor(id+'_P'),!tail && !sheer && actor(id+'_E',true),
      common('cloth_04_RD'),common(sheer ? 'cloth_02_RS' : 'cloth_04_RS'),
      ornament && load('other tex/T_fx_object_504_M.png',true)
    ]);
    const normal=detail(texture(n)), surface=texture(p);
    const {color,lit,specular}=lighting(normal,rd,surface.b,base.mul(.5));
    let result=color;
    if (tail || ornament) {
      const rough=surface.a.oneMinus();
      const {strength,angle,peak}=gloss(normal,rough);
      const f0=mix(vec3(surface.g.mul(.04)),base,surface.r);
      const lookup=texture(rs,vec2(tail ? peak : angle,rough.mul(surface.r.oneMinus()).oneMinus()));
      result=result.add(specular.mul(strength).mul(f0).mul(lookup.rgb));
      if (ornament) result=result.add(inlayReflection(pattern));
    } else {
      result=result.add(fabricHighlight(normal,surface,rs,sheer));
    }
    if (e) result=result.add(texture(e).rgb.mul(2));
    return name==='Cloth1' ? shorts(safetyPants,result,lit) : result;
  }

  return async name=>{
    if (name.startsWith('目') || name==='口内') return vec4(display(highlightChroma(await eyes(name))),1);
    const isSkin=name==='面' || name==='肌' || name==='睫眉';
    const color=isSkin ? await skin(name) : name==='发' ? await hair() : await cloth(name);
    const highlight=vec3(.9,.98,1).mul(rim).mul(isSkin ? .08 : name==='发' ? .13 : .19);
    return vec4(display(highlightChroma(color).add(highlight)),1);
  };
}
