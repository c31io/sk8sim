import {createServer} from 'node:http';
import {Readable} from 'node:stream';
import {mkdtemp,readFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {existsSync} from 'node:fs';
import assert from 'node:assert/strict';
import {chromium} from 'playwright';
import sirv from 'sirv';
import {GET} from '../api/skater.js';
import {rigFile,rigUrl,rigVersion} from '../src/rig-version.js';
const app=sirv('dist',{dev:true});

// Use the real SDK with a local response unless explicitly testing the store.
if (!process.argv.includes('--live')) {
  delete process.env.VERCEL_OIDC_TOKEN;
  delete process.env.BLOB_STORE_ID;
  process.env.BLOB_READ_WRITE_TOKEN='vercel_blob_rw_teststore_testtoken';
  globalThis.fetch=async url=>{
    assert.ok(new URL(url).hostname.endsWith('.private.blob.vercel-storage.com'));
    assert.equal(new URL(url).pathname,'/skater/'+rigFile);
    return new Response(await readFile('.skater/'+rigFile));
  };
}
const req=(url,headers)=>GET(new Request('http://localhost'+url,{headers}));
assert.equal((await req(rigUrl,{'sec-fetch-site':'cross-site'})).status,403);
const nextUrl='/api/skater?v='+(rigVersion+1);

let reads=0;
const server=createServer(async (request,res)=>{
  if(request.url!==rigUrl && request.url!==nextUrl) return app(request,res);
  reads++;
  assert.equal(request.headers.authorization,undefined);
  const response=await req(request.url,request.headers);
  const current=request.url===rigUrl;
  assert.equal(response.status,current ? 200 : 404);
  assert.equal(response.headers.has('www-authenticate'),false);
  assert.equal(response.headers.get('cache-control'),current ? 'private, max-age=31536000, immutable' : 'private, no-store');
  res.writeHead(response.status,Object.fromEntries(response.headers));
  if(response.body) Readable.fromWeb(response.body).pipe(res);
  else res.end();
});
await new Promise(r=>server.listen(0,'127.0.0.1',r));
const profile=await mkdtemp(join(tmpdir(),'sk8sim-cache-'));
let browser;
try {
  const launch=()=>chromium.launchPersistentContext(profile,{
    channel:existsSync(chromium.executablePath())?undefined:'chrome',
    args:['--enable-unsafe-webgpu','--ignore-gpu-blocklist'],viewport:{width:1440,height:960}
  });
  browser=await launch();
  const page=browser.pages()[0];
  const errors=[];
  page.on('pageerror',error=>errors.push(error.message));
  page.on('request',r=>{assert(!r.url().includes('.skater/'))});
  await page.goto('http://runtime.localhost:'+server.address().port);
  await page.waitForSelector('canvas[data-backend=webgpu]');
  const click=async name=>page.getByRole('button',{name,exact:true}).click();
  await click('Skater');
  await page.locator('#display button[aria-busy]').waitFor({state:'detached'});
  assert.equal(await page.locator('#display [aria-pressed=true]').innerText(),'Skater');
  await page.locator('.stage').screenshot({path:'.playwright/runtime-rig.png'});
  await click('Feet'); await click('Skater');
  assert.equal(reads,1);
  assert.deepEqual(errors,[]);
  const checkCache=async tab=>tab.evaluate(async url=>(await (await fetch(url)).arrayBuffer()).byteLength,rigUrl);
  await page.reload();
  const size=await checkCache(page);
  assert.ok(size>0);
  assert.equal(reads,1,'reload should reuse the cached rig');
  await browser.close();
  browser=await launch();
  const reopened=browser.pages()[0];
  await reopened.goto('http://runtime.localhost:'+server.address().port);
  assert.equal(await checkCache(reopened),size);
  assert.equal(reads,1,'rig should survive browser restart');
  for (let i=0;i<2;i++) {
    assert.equal(await reopened.evaluate(async url=>(await fetch(url)).status,nextUrl),404);
    assert.equal(reads,2+i,'new versions must miss the cache and errors must stay uncached');
  }
  console.log('Skater rendering, reload, browser restart and version cache checks passed.');
} finally {
  await browser?.close();
  server.close();
  await rm(profile,{recursive:true,force:true,maxRetries:3});
}
