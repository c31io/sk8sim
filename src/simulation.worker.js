import { loadModel } from './model.js';
import { recordRun } from './playback.js';

const ready=fetch('/physics.wasm').then(response=>response.arrayBuffer()).then(loadModel);
self.onmessage=async ({data:{trick,settings,test}})=>{
  try {
    const simulate=await ready;
    if (test) {
      const {landing,balanceLost,trucks,roll,yaw}=simulate(trick,settings);
      self.postMessage({result:{landing:!!landing,balanceLost,trucks,roll,yaw}});
      return;
    }
    const result=recordRun(simulate,trick,settings);
    self.postMessage({result},[result.frames.buffer,result.poses.buffer,result.values.buffer]);
  } catch (error) {
    self.postMessage({error});
  }
};
