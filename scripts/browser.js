import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { chromium } from 'playwright';
import { preview } from 'vite';

const server = await preview({ preview: { host: '127.0.0.1', port: 0 } });
let browser;
try {
  browser = await chromium.launch({
    channel: existsSync(chromium.executablePath()) ? undefined : 'chrome',
    args: ['--enable-unsafe-webgpu','--ignore-gpu-blocklist'],
  });
  const page = await browser.newPage({ viewport: { width:1440, height:960 } });
  page.setDefaultTimeout(15000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', msg => { if (msg.type() === 'error') errors.push(msg.text()); });
  await page.goto(server.resolvedUrls.local[0]);
  await page.waitForFunction(() => document.querySelector('#engine').textContent !== 'Initializing');
  assert.equal(await page.locator('canvas').getAttribute('data-backend'), 'webgpu', errors.join('\n'));
  await page.evaluate(() => document.fonts.ready);
  const stage = page.locator('.stage');
  await page.screenshot({ path:'.playwright/desktop.png',fullPage:true });
  // Read the browser-composited image, not a canvas flag or a renderer draw count.
  async function pixels() {
    const png = await stage.screenshot();
    return page.evaluate(async src => {
      const img = new Image(); img.src = `data:image/png;base64,${src}`; await img.decode();
      const ctx = new OffscreenCanvas(img.width,img.height).getContext('2d');
      ctx.drawImage(img,0,0);
      const {data} = ctx.getImageData(0,img.height*.2,img.width,img.height*.6);
      let grip = 0, purple = 0, orange = 0, purpleX = 0, purpleY = 0;
      for (let i = 0; i < data.length; i += 4) {
        const r = data[i], g = data[i+1], b = data[i+2];
        if (r < 75 && g < 75 && b < 95) grip++;
        if (b > 170 && b-r > 70 && b-g > 85) {
          purple++;
          purpleX+=(i/4)%img.width;
          purpleY+=Math.floor(i/4/img.width);
        }
        if (r > 180 && r-g > 75 && r-b > 100) orange++;
      }
      return {grip,purple,orange,purpleX:purpleX/purple,purpleY:purpleY/purple};
    },png.toString('base64'));
  }
  const visible = await pixels();
  assert.ok(visible.grip > 5000 && visible.purple > 800 && visible.orange > 800, `Missing deck or shoes: ${JSON.stringify(visible)}`);
  await page.click('#feet');
  const hidden = await pixels();
  assert.ok(hidden.grip > visible.grip && hidden.purple < visible.purple/2, 'Contact toggle did not change board pixels');
  await page.click('#feet');
  for (const [i,side] of ['Left','Right'].entries()) {
    const text = await page.locator('.estimate').nth(i).innerText();
    assert.ok(text.includes(`${side} foot`) && /\d+ N/.test(text) && /\d+ ms/.test(text) && /\d+ cm/.test(text), text);
  }
  const click = name => page.getByRole('button', {name, exact:true}).click();
  const arrows=page.locator('#pushes .shaft:visible');
  const phase=name=>page.locator('#sequence').getByText(name,{exact:true}).click();
  const cursor=()=>page.locator('#cursor').evaluate(path=>path.getCTM().e);
  async function plottedWidth(start,duration) {
    await page.fill('#time',String(start));
    const left=await cursor();
    await page.fill('#time',String(start+duration));
    return await cursor()-left;
  }
  const vertical=()=>arrows.evaluateAll(paths=>paths.map(path=>path.getScreenCTM().b));
  const down=await vertical();
  assert.ok(down.length===2 && down.every(y=>y>.95),'3D preload should push down at both feet');
  await click('Foot push directions');
  assert.equal(await arrows.count(),0);
  await click('Foot push directions');
  await click('Top');
  assert.equal(await page.locator('#pushes .axial path:visible').count(),2,'top view must show pressure into the deck');
  const ready=await pixels();
  await page.fill('#time','321');
  const sliding=await pixels();
  assert.ok(sliding.purpleX<ready.purpleX-25 && sliding.orange>800,'front sole slides up the grip as the back foot pops');
  await phase('Strike');
  assert.equal(await arrows.count(),1);
  assert.match(await page.locator('#pushes text:visible').textContent(),/^L/);
  const flick=await pixels();
  const pin=await page.locator('#pushes .pin:visible').boundingBox();
  const toeX=pin.x+pin.width/2-(await stage.boundingBox()).x;
  assert.ok(toeX<sliding.purpleX-45 && toeX<flick.purpleX-40 && flick.purpleY>sliding.purpleY+35 && flick.orange>800,
    'the toe, not the middle of the shoe, should press the heel-side pocket');
  await click('3D');
  await stage.screenshot({path:'.playwright/slide.png'});
  await page.fill('#time','440');
  await stage.screenshot({path:'.playwright/flick.png'});
  await click('Skater dynamics');
  await click('Side');
  const player=page.locator('.player');
  const rider=page.locator('#rider-overlay .rider-dot');
  const board=page.locator('#rider-overlay .board-dot');
  const stats=page.locator('#rider-panel');
  await player.screenshot({path:'.playwright/rider.png'});
  const bodyBox=await rider.boundingBox(), boardBox=await board.boundingBox();
  assert.ok(bodyBox.y+70<boardBox.y,'rider COM above the deck in side view');
  const airStats=await stats.innerText();
  const riderL=await page.locator('#rider-plot .axes').innerText();
  await page.fill('#time','485');
  assert.notEqual(await stats.innerText(),airStats,'moving rider position and velocity');
  assert.equal(await page.locator('#rider-plot .axes').innerText(),riderL,'no rider torque in free flight');
  await phase('Catch');
  assert.notEqual(await page.locator('#rider-plot .axes').innerText(),riderL,'catch changes angular momentum');
  await page.fill('#time','440');
  assert.equal(await stats.innerText(),airStats,'rider state must not depend on seek order');
  await click('Top');
  await stage.screenshot({path:'.playwright/rider-top.png'});
  assert.ok(Math.abs((await rider.boundingBox()).y-(await board.boundingBox()).y)<60,'plan view removes COM height');
  await click('Skater dynamics');
  await click('3D');
  assert.equal(await page.locator('#pushes text:visible').count(),0);
  const clear=await pixels();
  assert.ok(clear.purple>800 && clear.orange>800,'both shoes stay visible as the deck flips');
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  await stage.screenshot({path:'.playwright/catch.png'});
  await click('Heelflip');
  await phase('Strike');
  await stage.screenshot({path:'.playwright/heel.png'});
  const flickTime=Number(await page.inputValue('#time'));
  await page.locator('#loads').screenshot({path:'.playwright/flick-forces.png'});
  const flickWidth=await plottedWidth(flickTime-10,20);
  const popWidth=await plottedWidth(280,20);
  const jumpWidth=await plottedWidth(50,20);
  await phase('Landing');
  const landingWidth=await plottedWidth(Number(await page.inputValue('#time')),20);
  assert.ok(flickWidth>2*landingWidth && popWidth>2*jumpWidth && Math.abs(flickWidth-popWidth)<.1,
    'pop and flick share a finer time scale than jump and landing');
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  await click('Inputs & air');
  await page.getByRole('slider',{name:'Catch force'}).press('Home');
  assert.equal(await page.locator('#sequence').getByText('Catch',{exact:true}).count(),0);
  await click('Forces');
  await click('Ollie');
  await phase('Strike');
  await stage.screenshot({path:'.playwright/ollie-drag.png'});
  const driveLabels=()=>page.locator('#pushes text:visible').allTextContents();
  await phase('Jump');
  const drive=await driveLabels();
  assert.ok(drive.length===2 && drive.every(label=>parseInt(label.slice(1))>500));
  const peaks=()=>page.locator('#chart circle').evaluateAll(dots=>dots.map(dot=>dot.getCTM().a*dot.cx.baseVal.value+dot.getCTM().e));
  const points=await peaks();
  assert.equal(points.length,4,'show takeoff and landing peaks together');
  await phase('Transfer');
  const [guide,pop]=await driveLabels();
  assert.ok(parseInt(guide.slice(1))<350 && parseInt(pop.slice(1))>500);
  const transferX=await cursor();
  await page.locator('#loads').screenshot({path:'.playwright/drive.png'});
  await phase('Pop');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  await phase('Landing');
  await page.locator('#loads').screenshot({path:'.playwright/impact.png'});
  const impactX=await cursor();
  assert.ok(transferX<impactX && points[0]<transferX && points[2]>impactX,'one increasing elapsed-time axis');
  assert.deepEqual(await peaks(),points,'landing must not replace or rescale the graph');
  const impactTime=Number(await page.inputValue('#time'));
  const peakTimes=await page.locator('.estimate > span:last-child').allTextContents();
  assert.ok(peakTimes.length===2 && peakTimes.every(label=>Number(label.match(/^at (\d+) ms$/)?.[1])>impactTime),'landing peak times use the launch origin');
  const finish=Number(await page.locator('#time').getAttribute('max'));
  async function scrub(t) {
    await page.fill('#time',String(t));
    const progress=await page.locator('#time').evaluate(input=>parseFloat(input.style.getPropertyValue('--progress')));
    assert.ok(Math.abs(progress-100*t/finish)<.001,'the scrubber stays linear in physical time');
    assert.equal(await page.locator('#elapsed').innerText(),(t/1000).toFixed(2));
    return cursor();
  }
  const rollingWidth=await scrub(finish)-await scrub(finish-100);
  const driveWidth=await scrub(150)-await scrub(50);
  const transferWidth=await scrub(300)-await scrub(280);
  const absorptionWidth=await scrub(impactTime+100)-impactX;
  assert.ok(rollingWidth>0 && rollingWidth<driveWidth/2,'steady pressure compresses only on the plot');
  assert.ok(transferWidth>driveWidth && transferWidth>absorptionWidth,'20 ms transfer stays wider than 100 ms of buildup or absorption');
  assert.equal(await scrub(290),transferX,'reverse seek restores the transfer cursor');
  await click('Top');
  await phase('Bone');
  assert.match(await page.locator('#description').innerText(),/2[0-9] mm toe side/);
  await stage.screenshot({path:'.playwright/bone-top.png'});
  await click('Side');
  await stage.screenshot({path:'.playwright/bone-side.png'});
  await click('Classic');
  assert.equal(await page.locator('#sequence').getByText('Bone',{exact:true}).count(),0);
  await click('Boned');
  await phase('Bone');
  await click('Top');
  await click('FS pop shove-it');
  await phase('Pop');
  assert.equal(await arrows.count(),0,'no sideways push during the loaded pop');
  await phase('Shove');
  const [fsGuide,fsRear]=await vertical();
  await stage.screenshot({path:'.playwright/scoop.png'});
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^L/);
  await stage.screenshot({path:'.playwright/shove-catch.png'});
  await click('Foot setup');
  await click('Landing');
  const catchSlider=page.getByRole('slider',{name:'Left · tail'});
  await catchSlider.press('ArrowLeft');
  await phase('Catch');
  assert.match(await page.locator('#sequence .active').innerText(),/175 mm toward the tail/);
  await click('Forces');
  await click('BS pop shove-it');
  await phase('Shove');
  const [bsGuide,bsRear]=await vertical();
  assert.ok(fsRear<-.95 && bsRear>.95 && fsGuide>.6 && bsGuide<-.6,'both shoes reverse the turning couple');
  await click('Kickflip');
  await click('Foot setup');
  await page.screenshot({path:'.playwright/placement.png',fullPage:true});
  await click('Landing');
  const touchdown = Number(await page.inputValue('#time'));
  assert.ok(touchdown>300 && touchdown<Number(await page.locator('#time').getAttribute('max')));
  const landingSlider=page.getByRole('slider',{name:'Right · tail'});
  assert.equal(await landingSlider.inputValue(),'180');
  await landingSlider.press('Home');
  assert.equal(await page.inputValue('#time'),String(touchdown));
  await click('Forces');
  assert.match(await page.locator('#estimates').innerText(),/11 cm toward tail/);
  await click('Foot setup');
  await click('Takeoff');
  assert.equal(await landingSlider.inputValue(),'340');
  const response = () => page.locator('#response').innerText();
  const reference = await response();
  await page.getByRole('slider',{name:'Right · tail'}).press('Home');
  assert.notEqual(await response(),reference,'pop contact must change the computed response');
  await click('Goofy');
  assert.ok(await page.getByRole('slider',{name:'Left · tail'}).isVisible());
  await click('Regular');
  await click('Inputs & air');
  await page.uncheck('#air');
  assert.match(await response(),/0\.00 N/);
  await page.check('#air');
  await page.getByRole('slider',{name:'Crosswind'}).press('End');
  assert.notEqual(await response(),reference,'relative wind must affect the board');
  await click('Reset inputs');
  await page.getByRole('slider',{name:'Pop force'}).press('Home');
  assert.match(await response(),/No launch/);
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await click('Reset inputs');
  await click('Forces');
  await click('Hippie jump');
  await phase('Clear');
  const clearX=await cursor();
  await phase('Landing');
  const clearWidth=await cursor()-clearX;
  assert.ok(clearWidth>0 && clearWidth<await plottedWidth(280,20),'compress the unloaded part of the jump');
  assert.equal(await page.locator('#handoff').isVisible(),false);
  await click('BS pop shove-it');
  for (const [stance,tail,nose] of [['Goofy','L','R'],['Regular','R','L']]) {
    await click(stance);
    for (const [mode,first,pop] of [['Normal','Nose',tail],['Switch','Tail',nose],['Fakie','Tail',tail],['Nollie','Nose',nose]]) {
      await click(mode);
      await phase('Pop');
      assert.ok((await page.locator('#pushes text:visible').textContent()).startsWith(pop),`${stance} ${mode}: wrong popping foot`);
      assert.ok((await page.locator('#run-info').textContent()).includes(`${stance} · ${mode} · Smooth. ${first} first`));
    }
  }
  await click('Rough');
  assert.match(await page.locator('#run-info').textContent(), /BS pop shove-it · Regular · Nollie · Rough/);
  await click('Top');
  for (const t of [0,80,140,200,260,140]) {
    await page.fill('#time',String(t));
    assert.equal(await arrows.count(),0,'near-vertical preload should not flicker into a sideways arrow');
    assert.equal(await page.locator('#pushes .axial path:visible').count(),2);
  }
  await click('Side'); await click('3D');
  await click('Restart');
  await page.selectOption('#speed','1'); await click('Play');
  await page.waitForFunction(() => document.querySelector('#time').value === document.querySelector('#time').max);
  assert.match(await page.locator('#sequence .active').innerText(),/Roll away/);
  assert.match(await page.locator('.estimate').first().innerText(),/18 cm toward tail/);
  assert.match(await page.locator('.estimate').last().innerText(),/18 cm toward nose/);
  assert.equal(await page.locator('#pushes text:visible').count(),2,'both feet loaded on roll-away');
  const riding=await pixels();
  assert.ok(riding.purple>800 && riding.orange>800,'both soles remain on the rolling deck');
  await page.screenshot({path:'.playwright/roll-away.png',fullPage:true});
  const readAngles=async t=>{
    await page.fill('#time',String(t));
    return arrows.evaluateAll(paths=>paths.map(path=>{
      const {a,b}=path.getScreenCTM();
      return Math.atan2(b,a)*180/Math.PI;
    }));
  };
  const end=Number(await page.inputValue('#time'));
  const first=await readAngles(end-320);
  const next=await readAngles(end-316);
  assert.ok(first.length===2 && first.every((angle,i)=>Math.abs(next[i]-angle)<3),'rough roll-away arrows should stay steady');
  assert.deepEqual(await readAngles(end-320),first,'seeking back should restore the same directions');
  await page.locator('#sequence').getByText('Landing',{exact:true}).click();
  assert.match(await page.locator('#sequence .active').innerText(),/Landing/);
  await page.locator('#time').press('ArrowLeft');
  assert.equal(await page.locator('#pushes text:visible').count(),0,'no shoe forces during flight');
  const airborne=await pixels();
  assert.ok(airborne.purple>800 && airborne.orange>800,'both shoes remain visible just before touchdown');
  await click('Restart');
  assert.equal(await page.inputValue('#time'),'0');
  await page.setViewportSize({ width:390, height:844 });
  await page.screenshot({ path:'.playwright/mobile.png',fullPage:true });
  await click('Skater dynamics');
  await phase('Shove');
  await player.screenshot({path:'.playwright/rider-mobile.png'});
  assert.ok(await stats.isVisible() && await rider.isVisible());
  assert.equal(await page.locator('#support').isVisible(),false);
  await phase('Landing');
  assert.ok(await page.locator('#support').isVisible(),'board touchdown must not recenter a rider beyond the trucks');
  await player.screenshot({path:'.playwright/rider-landing.png'});
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'Mobile horizontal overflow');
  assert.deepEqual(errors,[]);
  console.log('WebGPU deck, takeoff/landing edits, roll-away soles, seeking, playback and mobile width passed.');
} finally {
  await browser?.close();
  await server.close();
}
