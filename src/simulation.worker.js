import { loadModel, rolloutMargin } from './model.js';
import { recordRun } from './playback.js';
import { optimizeStance } from './stance.js';

const ready=fetch('/physics.wasm').then(response=>response.arrayBuffer()).then(loadModel);
self.onmessage=async ({data:{trick,settings,action}})=>{
  try {
    const simulate=await ready;
    if (action==='spring') {
      const m=simulate(trick,settings);
      self.postMessage({result:m.trucks.clearance>=.001 && rolloutMargin(m)!==null});
      return;
    }
    const result=action==='stance' ? optimizeStance(simulate,trick,settings) :
      {recording:recordRun(simulate,trick,settings)};
    if (!result) return self.postMessage({result});
    const {frames,poses,values}=result.recording;
    self.postMessage({result},[frames.buffer,poses.buffer,values.buffer]);
  } catch (error) {
    self.postMessage({error});
  }
};
