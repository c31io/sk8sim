// npm run intro -- [output.mp4] [--landscape | --draft]
// Default: compact portrait in videos/. Supply a path to export elsewhere.
import { execFileSync, spawn } from 'node:child_process';
import { existsSync, mkdirSync, mkdtempSync, renameSync, rmSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { pipeline } from 'node:stream/promises';
import { chromium } from 'playwright';
import { createServer } from 'vite';

const args=process.argv.slice(2);
const draft=args.includes('--draft'), portrait=!draft && !args.includes('--landscape');
const paths=args.filter(arg=>arg!=='--draft' && arg!=='--landscape');
if (paths.length>1 || (paths.length && !/\.mp4$/i.test(paths[0])))
  throw new Error('Usage: npm run intro -- [output.mp4] [--landscape | --draft]');
const filename=paths[0] ?? (portrait ? 'intro-mobile.mp4' : 'intro.mp4');
const output=resolve(dirname(filename)==='.' ? 'videos' : '.',filename);
if (existsSync(output)) throw new Error(`Choose a new output path: ${output} already exists`);
if (!existsSync('.skater/祀.pmx')) throw new Error('Install the local Skater model first. See SKATER.md.');
const [width,height,fps]=portrait ? [720,1280,30] : draft ? [1280,720,30] : [1920,1080,60];
// Budget about 4 MB for the mobile cut. Let the moving shots
// borrow bits from the title cards without spiking the streaming rate.
const quality=portrait ? ['-preset','slow','-b:v','960k','-maxrate','1350k','-bufsize','1920k'] : ['-crf','16'];
mkdirSync(dirname(output),{recursive:true});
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
  const count=await page.evaluate(async ([width,height])=>{
    const {studio}=await import('/scripts/intro-scene.js');
    window.film=await studio(width,height);
    return film.count;
  },[width,height]);
  let frames=0;
  const cues=[];
  async function* render() {
    for (let i=0;i<count;i++) {
      const shot=await page.evaluate(([i,fps])=>film.prepare(i,fps),[i,fps]);
      console.log(`${(frames/fps).toFixed(2)} s  ${shot.name}  ·  ${shot.frames} frames`);
      for (const cue of shot.cues) cues.push({...cue,at:Math.round(frames*1000/fps+cue.ms)});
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
    '-pix_fmt','yuv420p','-colorspace','bt709','-color_range','tv',...quality,movie],
    {stdio:['pipe','ignore','inherit']});
  const encoded=new Promise((done,fail)=>{
    ffmpeg.once('error',fail);
    ffmpeg.once('close',code=>code===0 ? done() : fail(new Error(`FFmpeg exited with code ${code}`)));
  });
  await Promise.all([pipeline(render(),ffmpeg.stdin),encoded]);
  // The cue sheet is complete only after rendering. Copy the picture
  // unchanged and mix the same recordings as the web player.
  const mixed=join(temp,'mixed.mp4');
  const inputs=[];
  const delays=cues.map(({sound,at,duration,fade,dip},i)=>{
    let envelope='';
    if (sound==='roll') {
      inputs.push('-stream_loop','-1','-t',String(duration/1000));
      envelope=`afade=t=in:d=0.012,afade=t=out:st=${(duration-fade)/1000}:d=${fade/1000},`;
      if (dip) {
        const ramp=ms=>`clip((t-${ms/1000})/0.04,0,1)`;
        envelope+=`aeval='val(0)*(1-${1-dip.gain}*(${ramp(dip.start)}-${ramp(dip.end)}))',`;
      }
    }
    inputs.push('-i',`public/${sound}.wav`);
    return `[${i+1}:a]${envelope}adelay=${at}[a${i}]`;
  });
  const tracks=cues.map((_,i)=>`[a${i}]`).join('');
  // Derive timestamps from sample count through the silent credits as
  // well: the last impact input has no timestamps beyond its own end.
  const mix=`${tracks}amix=inputs=${cues.length}:normalize=0,apad=whole_dur=${frames/fps},asetpts=N/SR/TB[audio]`;
  execFileSync('ffmpeg',['-v','error','-i',movie,...inputs,
    '-filter_complex',[...delays,mix].join(';'),'-map','0:v','-map','[audio]','-c:v','copy',
    '-c:a','aac','-b:a','80k','-movflags','+faststart',mixed],{stdio:'inherit'});
  renameSync(mixed,output);
  console.log(`${output} · ${width}×${height} · ${fps} fps · ${frames} frames · ${(frames/fps).toFixed(2)} s`);
} finally {
  await browser?.close();
  await server?.close();
  rmSync(temp,{recursive:true,force:true});
}
