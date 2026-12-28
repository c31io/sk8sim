import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {parentPort,workerData} from 'node:worker_threads';
import {loadModel,preset,rolloutMargin,tricks} from '../src/model.js';
import {score} from '../src/optimize.js';
import {checkMotionQuality,checkOutcome} from './motion.js';

const solutions=[];
const simulate=await loadModel(workerData,{solutions});

// Compare every sample on the generating machine, without storing recordings
// or requiring a different compiler to produce bit-identical WASM.
function samples(m) {
  return createHash('sha256').update(m.frames).update(m.poses).update(m.joints.values)
    .update(JSON.stringify([m.strike,m.release,m.catchTime,m.land,m.finish])).digest('hex');
}

function fit(trick) {
  const settings=preset(trick), m=simulate(trick,settings,true);
  const reference=simulate.reference(trick,settings);
  // Motor samples are doubles. JSON objects with numeric keys cannot be
  // passed to the native input buffers; use the same arrays as playback.
  const encoded=JSON.stringify(reference,(_,v)=>{
    if (typeof v==='number' && !Number.isFinite(v)) throw new Error('Non-finite fitted command');
    return ArrayBuffer.isView(v) ? Array.from(v) : v;
  });
  return {reference:JSON.parse(encoded),initial:score(m),digest:samples(m)};
}

function validate(m,name) {
  assert.notEqual(rolloutMargin(m),null,`${name}: no supported roll-away`);
  checkOutcome(m,name);
  checkMotionQuality(m,name);
  return score(m);
}

function verify(trick,solution,digest) {
  solutions[trick]=solution;
  const settings=preset(trick), name=tricks[trick];
  assert.equal(simulate.reference(trick,settings),solution.reference,`${name}: saved reference not used`);
  const m=simulate(trick,settings,!!digest);
  if (digest) assert.equal(samples(m),digest,`${name}: saved commands changed the recorded motion`);
  const initial=validate(m,name);
  for (const action of ['stance','launch']) {
    const result=solution[action], label=`${name} ${action}`;
    if (!result) {
      assert.equal(initial.energy,undefined,`${label}: supported starting run omitted`);
      continue;
    }
    const {changes,initialEnergy,energy}=result;
    assert.equal(initialEnergy,initial.energy??null,`${label}: starting energy`);
    const changed=Object.keys(changes);
    const winner=changed.length ? validate(simulate(trick,{...settings,...changes}),label) : initial;
    if (changed.length) assert.deepEqual(changed,[action==='launch' ? 'drive' : 'feet']);
    assert.equal(energy,winner.energy,`${label}: unsupported or incorrect energy`);
    assert.ok(energy>0 && energy<=(initialEnergy??Infinity),`${label}: energy increased`);
    assert.ok(winner.margin>=.9*(initial.margin??0),`${label}: lost support reserve`);
    if (action==='launch') assert.ok(winner.clearance>=Math.min(.006,initial.clearance??.006),`${label}: lost clearance`);
  }
}

parentPort.on('message',({kind,trick,settings,reference,ceiling,solution,digest})=>{
  if (reference) solutions[trick]={reference};
  if (kind==='fit') parentPort.postMessage(fit(trick));
  else if (kind==='score') parentPort.postMessage(score(simulate(trick,settings),ceiling));
  else {
    verify(trick,solution,digest);
    parentPort.postMessage(null);
  }
});
