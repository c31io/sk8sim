// Assumed per-limb capacities, not injury thresholds. Same on either side.
export const capacities={kneeTorque:400,ankleTorque:200,kneeSpeed:26,ankleSpeed:24};
export const channels=Object.keys(capacities);
// Native sample in body/actuation.h: demands, reactions, signed active
// fractions, hip torque and cumulative work. Only the first four are hard limits.
const fields=[...channels,'ankleForce','ankleCompression','ankleShear','plantarEffort','inversionEffort','twistEffort','hipTorque'];
export const jointStride=fields.length+1;

export function jointSamples(first,values) {
  return {first,values,
    energy(t,i) { return values[(2*Math.round(t)+i)*jointStride+fields.length]; },
    read(t,i,out) {
      const offset=(2*Math.round(t)+i)*jointStride;
      for (let j=0;j<fields.length;j++) out[fields[j]]=values[offset+j];
    }
  };
}
