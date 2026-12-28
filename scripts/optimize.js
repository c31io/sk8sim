import {readFile} from 'node:fs/promises';
import {availableParallelism} from 'node:os';
import {parseArgs} from 'node:util';
import {Worker} from 'node:worker_threads';
import {preset} from '../src/model.js';
import {search} from '../src/optimize.js';
import {fingerprint,readSolutions,saveSolutions,slugs} from './solutions.js';

// Compile once, then give each thread its own instance and shooting workspace.
// Grow on demand: even a single trick can have parallel stance and drive polls.
function pool(module,limit) {
  const workers=[], idle=[], queue=[];
  function submit(task) {
    const job=Promise.withResolvers();
    queue.push({task,job});
    if (idle.length) idle.pop()();
    else if (workers.length<limit) {
      const worker=new Worker(new URL('./optimization.worker.js',import.meta.url),{workerData:module});
      workers.push(worker);
      const known=new Set();
      let active;
      function next() {
        active=queue.shift();
        if (!active) return idle.push(next);
        const {trick,reference,...request}=active.task;
        // Send a fitted plan at most once per thread, not once per candidate.
        if (reference && !known.has(trick)) {
          request.reference=reference;
          known.add(trick);
        }
        worker.postMessage({trick,...request});
      }
      worker.on('message',result=>{ active.job.resolve(result); next(); });
      worker.on('error',error=>active.job.reject(error));
      worker.on('exit',code=>active?.job.reject(new Error(`Optimization worker exited (${code})`)));
      next();
    }
    return job.promise;
  }
  return {submit,workers,close:()=>Promise.all(workers.map(worker=>worker.terminate()))};
}

async function fit(trick,submit) {
  const settings=preset(trick);
  const {reference,initial,digest}=await submit({kind:'fit',trick});
  async function winner(action) {
    const trials=search(trick,settings,action);
    trials.consider(settings,initial);
    for (const batch of trials.batches) {
      const scores=await Promise.all(batch.map(inputs=>submit({kind:'score',trick,reference,
        settings:inputs,ceiling:trials.best?.energy})));
      batch.forEach((inputs,i)=>trials.consider(inputs,scores[i]));
    }
    if (!trials.best) return null;
    const {settings:best,initialEnergy,energy}=trials.best;
    const changes=best===settings ? {} : action==='launch' ? {drive:best.drive} : {feet:best.feet};
    return {changes,initialEnergy,energy};
  }
  const [stance,launch]=await Promise.all([winner('stance'),winner('launch')]);
  const solution={reference,stance,launch};
  await submit({kind:'verify',trick,solution,digest});
  return solution;
}

async function main() {
  const {values}=parseArgs({options:{trick:{type:'string'},workers:{type:'string'},verify:{type:'boolean'}}});
  const ids=slugs.map((_,id)=>id);
  const selected=values.trick?.toLowerCase().replaceAll(' ','-');
  const tricks=ids.filter(id=>selected===undefined || selected===slugs[id] || selected===String(id));
  if (!tricks.length) throw new Error(`Unknown trick. Choose ${slugs.join(', ')} or 0–${slugs.length-1}.`);
  const limit=Number(values.workers??availableParallelism());
  if (!Number.isSafeInteger(limit) || limit<1) throw new Error('--workers must be a positive integer.');
  const saved=values.verify && readSolutions();
  const source=values.verify ? null : fingerprint();
  await import('./compile.js');
  const module=await WebAssembly.compile(await readFile('public/physics.wasm'));
  const {submit,workers,close}=pool(module,limit);
  console.log(`${saved?'Verifying':'Optimizing'} ${tricks.map(i=>slugs[i]).join(', ')} (up to ${limit} workers)`);
  try {
    const results=await Promise.all(tricks.map(async trick=>{
      let solution;
      if (saved) await submit({kind:'verify',trick,solution:saved[trick]});
      else solution=await fit(trick,submit);
      console.log(`Verified ${slugs[trick]}`);
      return [slugs[trick],solution];
    }));
    if (!saved) saveSolutions(Object.fromEntries(results),source);
    console.log(`${results.length} tricks verified with ${workers.length} workers.`);
  } finally {
    await close();
  }
}

main().catch(error=>{
  console.error(error.message);
  process.exitCode=1;
});
