import {createServer} from 'node:http';
import {Readable} from 'node:stream';
import {readFile} from 'node:fs/promises';
import {existsSync} from 'node:fs';
import assert from 'node:assert/strict';
import {chromium} from 'playwright';
import sirv from 'sirv';
import {GET} from '../api/skater.js';
const app=sirv('dist',{dev:true});

// Use the real SDK with a local response unless explicitly testing the store.
if (!process.argv.includes('--live')) {
  delete process.env.VERCEL_OIDC_TOKEN;
  delete process.env.BLOB_STORE_ID;
  process.env.BLOB_READ_WRITE_TOKEN='vercel_blob_rw_teststore_testtoken';
  globalThis.fetch=async url=>{
    assert.match(String(url),/\.private\.blob\.vercel-storage\.com\/skater\/si-v1\.sk8rig$/);
    return new Response(await readFile('.skater/si-v1.sk8rig'));
  };
}
const req=headers=>GET(new Request('http://localhost/api/skater',{headers}));
assert.equal((await req({'sec-fetch-site':'cross-site'})).status,403);

let reads=0;
const server=createServer(async (request,res)=>{
  if(request.url!='/api/skater') return app(request,res);
  reads++;
  assert.equal(request.headers.authorization,undefined);
  const response=await req(request.headers);
  assert.equal(response.status,200);
  assert.equal(response.headers.has('www-authenticate'),false);
  assert.equal(response.headers.get('cache-control'),'private, no-store');
  res.writeHead(response.status,Object.fromEntries(response.headers));
  if(response.body) Readable.fromWeb(response.body).pipe(res);
  else res.end();
});
await new Promise(r=>server.listen(0,'127.0.0.1',r));
let browser;
try {
  browser=await chromium.launch({channel:existsSync(chromium.executablePath())?undefined:'chrome',args:['--enable-unsafe-webgpu','--ignore-gpu-blocklist']});
  const page=await browser.newPage({viewport:{width:1440,height:960}});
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
  console.log('Anonymous Skater streaming, WebGPU rendering and reuse passed.');
} finally {
  await browser?.close();
  server.close();
}
