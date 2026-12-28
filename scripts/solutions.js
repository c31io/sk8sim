import {createHash} from 'node:crypto';
import {existsSync,readFileSync,readdirSync,renameSync,rmSync,writeFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {tricks} from '../src/model.js';

const file='src/solutions.json';
export const slugs=tricks.map(name=>name.toLowerCase().replaceAll(' ','-'));

// Hash the solver sources, not compiler output: Linux deployments and a
// Windows checkout can use different clang versions and line endings.
export function fingerprint(watch) {
  const hash=createHash('sha256').update('sk8sim-solutions-v1\0');
  const native=readdirSync('src',{recursive:true}).filter(path=>/\.(c|cpp|h)$/.test(path))
    .map(path=>'src/'+path.replaceAll('\\','/')).sort();
  const model=['actuation','anthropometry','body-motion','dynamics','geometry','loads','model',
    'obstacle','ollie','optimize','playback','pose','shooting','sole','spin','takeoff','trucks'];
  for (const path of ['scripts/compile.js',...native,...model.map(name=>`src/${name}.js`)]) {
    watch?.(resolve(path));
    hash.update(path+'\0').update(readFileSync(path,'utf8').replaceAll('\r\n','\n')).update('\0');
  }
  const {dependencies}=JSON.parse(readFileSync('package.json','utf8'));
  return hash.update(dependencies.three).digest('hex');
}

function checksum(slug,source,solution) {
  return createHash('sha256').update(JSON.stringify([slug,source,solution])).digest('hex');
}

function existing() {
  return existsSync(file) ? JSON.parse(readFileSync(file,'utf8')) : {};
}

export function readSolutions({required=true,watch}={}) {
  watch?.(resolve(file));
  const source=fingerprint(watch), saved=existing(), invalid=[];
  const solutions=slugs.map(slug=>{
    const entry=saved[slug];
    if (!entry) invalid.push(`${slug} missing`);
    else if (entry.source!==source) invalid.push(`${slug} stale`);
    else if (entry.checksum!==checksum(slug,source,entry.solution)) invalid.push(`${slug} damaged`);
    else return entry.solution;
  });
  if (invalid.length) {
    const message=`${file}: ${invalid.join(', ')}. Run npm run optimize.`;
    if (required) throw new Error(message);
    console.warn(`${message} Using live fits for these tricks.`);
  }
  return solutions;
}

export function saveSolutions(results,source) {
  if (source!==fingerprint()) throw new Error('Physics changed during optimization. Run npm run optimize again.');
  const previous=Object.keys(results).length===slugs.length ? {} : existing();
  const saved={};
  for (const slug of slugs) {
    const solution=results[slug];
    saved[slug]=solution ? {source,checksum:checksum(slug,source,solution),solution} : previous[slug];
  }
  const text=JSON.stringify(saved,null,2)+'\n', temp=`${file}.${process.pid}.tmp`;
  try {
    writeFileSync(temp,text);
    renameSync(temp,file);
  } finally {
    rmSync(temp,{force:true});
  }
  console.log(`Saved ${file} (${Buffer.byteLength(text)} bytes)`);
}
