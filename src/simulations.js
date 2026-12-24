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
    if (input.test) return resolve(result);
    const model=playback(result);
    cache.set(input.trick,{key,model});
    resolve(model);
  };
  worker.onerror=event=>{
    active?.reject(event.error ?? new Error(event.message));
    queued?.reject(event.error ?? new Error(event.message));
    active=queued=null;
  };
  return (trick,settings,test=false)=>{
    const key=JSON.stringify([trick,settings,test]);
    if (queued?.key===key) return queued.promise;
    if (queued) {
      queued.resolve(null);
      queued=null;
    }
    const cached=cache.get(trick);
    if (cached?.key===key) return Promise.resolve(cached.model);
    if (active?.key===key) return active.promise;
    const job={input:{trick,settings,test},key,...Promise.withResolvers()};
    if (active) queued=job;
    else start(job);
    return job.promise;
  };
}
