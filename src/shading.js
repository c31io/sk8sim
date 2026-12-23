import { LinearFilter, NormalRGPacking, RepeatWrapping } from 'three/webgpu';
import { attribute, cameraViewMatrix, lightTargetDirection, luminance, materialColor,
  mix, normalMap, normalView, objectWorldMatrix, positionGeometry, positionViewDirection,
  shadow, smoothstep, sRGBTransferEOTF, sRGBTransferOETF, tangentGeometry, tangentView,
  texture, uv, vec2, vec3, vec4 } from 'three/tsl';

// Si's default lighting in https://studio.warfarin.wiki/char?id=chr_0036_jsspsi.
// TSL works in linear RGB and view space. Only D maps are sRGB; ramp alpha
// is a light coefficient, not coverage. No changes to the board renderer.
function detail(sample) {
  const normal=normalMap(sample,vec2(1,-1));
  normal.unpackNormalMode=NormalRGPacking;
  return normal;
}

function saturation(rgb,amount) {
  return mix(vec3(luminance(rgb)),rgb,amount).max(0);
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
  const actor=id=>load(`other tex/T_actor_jsspsi_${id}.png`);
  const common=id=>load(`other tex/T_actor_common_${id}.png`);
  const light=lightTargetDirection(key), visibility=shadow(key).x;
  const view=positionViewDirection, base=materialColor.rgb;
  const up=cameraViewMatrix.transformDirection(vec3(0,1,0));
  const axes=objectWorldMatrix(head);
  const headAxis=i=>cameraViewMatrix.transformDirection(axes.element(i).xyz);
  const right=headAxis(0), crown=headAxis(1), forward=headAxis(2);
  const rim=smoothstep(.17,.52,normalView.dot(view).abs()).oneMinus()
    .mul(smoothstep(-.16,.48,normalView.dot(light))).mul(visibility);

  function lighting(n,rd,occlusion,indirect,{skin=false,incidence=n.dot(light).sub(.1),cast=visibility,dye=base}={}) {
    const ramp=x=>texture(rd,vec2(x.mul(.5).add(.5).clamp(.002,.998),.5));
    const keyRamp=ramp(incidence);
    const lit=keyRamp.a.min(occlusion).min(cast);
    const fill=skin ? occlusion : ramp(n.dot(view)).a.mul(occlusion).mul(cast);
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
    const gain=sky.mul(mix(tint,vec3(1),lit).mul(vertical).mul(.2877).add(2));
    return {lit,color:albedo.mul(gain),specular:gain.mul(lit.mul(.5).add(.5).pow(2))};
  }

  async function skin(face) {
    const id=face ? 'face' : 'body';
    const [normal,rd,lut,highlight]=await Promise.all([actor(id+'_01_N'),common(id+'_01_RD'),
      common('femaleskincolor01_lut_D'),face ? common('face_01_hl_M') : null]);
    const n=detail(texture(normal));
    let incidence=n.dot(light).sub(.1), cast=visibility;
    if (face) {
      const [sdf,regions]=await Promise.all([common('female_face_01_SDF'),common('female_face_01_cm_M')]);
      const side=light.dot(right), front=light.dot(forward);
      const cosine=front.div(vec2(side,front).length().max(.0001));
      const u=side.lessThan(0).select(uv().x,uv().x.oneMinus());
      const field=texture(sdf,vec2(u,uv().y));
      const edge=cosine.oneMinus().clamp(.002,1.998);
      const terminator=smoothstep(edge.sub(1).max(0),edge.min(1),field.r.add(field.g).mul(.5));
      const mask=texture(regions);
      incidence=mix(terminator.mul(2).sub(1).add(cosine.max(0)),incidence,mask.g);
      const profile=smoothstep(.25,.75,view.dot(forward)).oneMinus();
      cast=mix(1,visibility,mask.b.mul(profile).max(mask.g));
    }
    const {color,lit}=lighting(n,rd,materialColor.a,skinShadow(lut,base),{skin:true,incidence,cast});
    if (!face) return shorts(safetyPants,color,lit);
    const eyeShift=vec2(view.dot(right).mul(-.03),0);
    return color.add(texture(highlight,uv().add(eyeShift)).rgb.mul(lit.add(1).pow(2)).mul(.6));
  }

  async function hair() {
    const [n,p,rd,rs,line]=await Promise.all([actor('hair_01_HN'),actor('hair_01_P'),
      common('hair_03_RD'),actor('hair_01_RS'),common('hairline_03_M')]);
    // These are response curves, not surface textures. Mip averaging
    // erases the narrow gold/blue transition as the highlight moves.
    for (const ramp of [rd,rs]) {
      ramp.generateMipmaps=false;
      ramp.minFilter=LinearFilter;
    }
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
    const lit=strands.add(shine.mul(specular));
    const bright=luminance(lit).sub(.5).clamp(0,.5);
    return saturation(lit,bright.mul(bright).add(1));
  }

  async function cloth(name) {
    const tail=name==='尾鬃', ribbon=name==='Cloth2';
    const id=tail ? 'cloth_04' : ribbon ? 'cloth_02' : 'cloth_01';
    const [n,p,e,rd,rs]=await Promise.all([actor(id+'_N'),actor(id+'_P'),tail ? null : actor(id+'_E'),
      common('cloth_04_RD'),common('cloth_04_RS')]);
    const normal=detail(texture(n)), surface=texture(p);
    const {color,lit,specular}=lighting(normal,rd,surface.b,base.mul(.5));
    // Widen the specular distribution when the normal changes by more
    // than the pixel footprint can resolve, especially on the gold trim.
    const dx=normal.dFdx(), dy=normal.dFdy();
    const variance=dx.dot(dx).add(dy.dot(dy)).mul(.3).min(.2);
    const rough=surface.a.oneMinus();
    const a2=rough.pow(4).max(1/16384).add(variance).min(1);
    const bounce=view.add(up.mul(light.dot(up).sub(view.dot(up)))).normalize();
    const half=light.add(bounce.mul(2)).add(view.mul(3)).normalize();
    const nv=normal.dot(view).saturate(), nh=normal.dot(half);
    const distribution=a2.div(nh.mul(nh).mul(a2.sub(1)).add(1).pow(2));
    const gloss=distribution.mul(.5).div(nv.mul(2).add(a2.sqrt()).add(.0001)).min(20);
    const f0=mix(vec3(surface.g.mul(.04)),base,surface.r);
    const lookup=texture(rs,vec2(nv.mul(nv),rough.mul(surface.r.oneMinus()).oneMinus()));
    let result=color.add(specular.mul(gloss).mul(f0).mul(lookup.rgb));
    if (e) result=result.add(texture(e).rgb.mul(2));
    return name==='Cloth1' ? shorts(safetyPants,result,lit) : result;
  }

  return async name=>{
    const isSkin=name==='面' || name==='肌';
    let color;
    if (isSkin) color=await skin(name==='面');
    else if (name==='发') color=await hair();
    else if (name.startsWith('Cloth') || name==='尾鬃') color=await cloth(name);
    else return vec4(base.mul(name.startsWith('目') ? 1.75 : 1.15),1);
    const highlight=vec3(.9,.98,1).mul(rim).mul(isSkin ? .08 : name==='发' ? .13 : .19);
    return vec4(display(color.add(highlight)),1);
  };
}
