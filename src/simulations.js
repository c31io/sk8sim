import { playback } from './playback.js';

// One live solver keeps the fitted reference impulses. Keep just the last
// completed recording per trick; input scrubbing cannot grow the cache.
export function simulations() {
  const worker=new Worker(new URL('./simulation.worker.js',import.meta.url),{type:'module'});
  const cache=new Map();
  let active,queued;
  function start(job) {
    active=job;
    worker.postMessage(job.input);
  }
  worker.onmessage=({data:{result,error}})=>{
    const {input,key,resolve,reject}=active;
    active=null;
    if (queued) {
      start(queued);
      queued=null;
    }
    if (error) return reject(error);
    if (input.action==='spring' || !result) return resolve(result);
    const {recording,settings,initialEnergy,energy}=result;
    const model=playback(recording);
    const solvedKey=settings ? JSON.stringify([input.trick,settings,'solve']) : key;
    cache.set(input.trick,{key:solvedKey,model});
    resolve(settings ? {model,settings,initialEnergy,energy} : model);
  };
  worker.onerror=event=>{
    active?.reject(event.error ?? new Error(event.message));
    queued?.reject(event.error ?? new Error(event.message));
    active=queued=null;
  };
  return (trick,settings,action='solve')=>{
    const key=JSON.stringify([trick,settings,action]);
    if (queued?.key===key) return queued.promise;
    if (queued) {
      queued.resolve(null);
      queued=null;
    }
    const cached=cache.get(trick);
    if (cached?.key===key) return Promise.resolve(cached.model);
    if (active?.key===key) return active.promise;
    const job={input:{trick,settings,action},key,...Promise.withResolvers()};
    if (active) queued=job;
    else start(job);
    return job.promise;
  };
}
