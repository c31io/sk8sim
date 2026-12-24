// npm run intro -- [output.mp4] [--draft]   (local PMX, WebGPU Chromium, FFmpeg)
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, renameSync, rmSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { pipeline } from 'node:stream/promises';
import { chromium } from 'playwright';
import { createServer } from 'vite';

const args=process.argv.slice(2), draft=args.includes('--draft');
const paths=args.filter(arg=>arg!=='--draft');
if (paths.length>1 || (paths.length && !/\.mp4$/i.test(paths[0]))) throw new Error('Usage: npm run intro -- [output.mp4] [--draft]');
const output=resolve(paths[0] ?? 'intro.mp4');
if (existsSync(output)) throw new Error(`Choose a new output path: ${output} already exists`);
if (!existsSync('.skater/祀.pmx')) throw new Error('Install the local Skater model first. See SKATER.md.');
const fps=draft ? 30 : 60, width=draft ? 1280 : 1920;
const temp=mkdtempSync(join(dirname(output),'.sk8sim-'));
const movie=join(temp,'intro.mp4');
let browser,server;
try {
  server=await createServer({logLevel:'error',appType:'custom',server:{host:'127.0.0.1',port:0,hmr:false,open:false}});
  server.middlewares.use('/film',(_,res)=>{
    res.setHeader('Content-Type','text/html; charset=utf-8');
    res.end('<!doctype html><title>SK8SIM · Offline render</title>');
  });
  await server.listen();
  browser=await chromium.launch({channel:existsSync(chromium.executablePath()) ? undefined : 'chrome',
    args:['--enable-unsafe-webgpu','--ignore-gpu-blocklist']});
  const page=await browser.newPage();
  page.on('pageerror',error=>console.error(error));
  await page.goto(new URL('film',server.resolvedUrls.local[0]).href);
  const count=await page.evaluate(async width=>{
    const {studio}=await import('/scripts/intro-scene.js');
    window.film=await studio(width);
    return film.count;
  },width);
  let frames=0;
  async function* render() {
    for (let i=0;i<count;i++) {
      const shot=await page.evaluate(([i,fps])=>film.prepare(i,fps),[i,fps]);
      console.log(`${(frames/fps).toFixed(2)} s  ${shot.name}  ·  ${shot.frames} frames`);
      for (let j=0;j<shot.frames;j++) {
        const jpeg=await page.evaluate(j=>film.frame(j),j);
        yield Buffer.from(jpeg,'base64');
        frames++;
      }
    }
  }
  // One frame per source sample, independent of browser and solver latency.
  // Backpressure bounds memory; never publish a partial or failed encode.
  const ffmpeg=spawn('ffmpeg',['-hide_banner','-loglevel','error','-f','image2pipe','-framerate',String(fps),
    '-c:v','mjpeg','-i','pipe:0','-an','-c:v','libx264','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709',
    '-pix_fmt','yuv420p','-colorspace','bt709','-color_range','tv','-crf','16','-movflags','+faststart',movie],
    {stdio:['pipe','ignore','inherit']});
  const encoded=new Promise((done,fail)=>{
    ffmpeg.once('error',fail);
    ffmpeg.once('close',code=>code===0 ? done() : fail(new Error(`FFmpeg exited with code ${code}`)));
  });
  await Promise.all([pipeline(render(),ffmpeg.stdin),encoded]);
  renameSync(movie,output);
  console.log(`${output} · ${width}×${width*9/16} · ${fps} fps · ${frames} frames · ${(frames/fps).toFixed(2)} s`);
} finally {
  await browser?.close();
  await server?.close();
  rmSync(temp,{recursive:true,force:true});
}
