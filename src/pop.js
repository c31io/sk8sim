// Starting excitation in N·m, not a joint or board motion. The five
// channels are world hip XYZ, knee extension and plantarflexion.
export function extension() {
  // Loaded socket relative to COM (m), boot pitch, bank and knee plane
  // (rad). Only this boundary stance is shared with the two-foot approach.
  return {stance:new Float64Array([-.1233166,-.096,-.1386064,.2736298,.1476162,-.231753]),effort:new Float64Array([
    158.535,26.134,115.808,154.177,43.083,
    172.261,30.318,81.685,180,90,
    68.737,27.301,127.724,12.291,22.87
  ])};
}

export function legCommand({effort,stance},settings) {
  return {effort,stance,scale:settings.popScale,travel:settings.travelScale,shoe:settings.shoe,
    yaw:settings.feet[1].angle*Math.PI/180,
    kneeLimit:Math.min(180,settings.kneeTorque),ankleLimit:Math.min(90,settings.ankleTorque)};
}
