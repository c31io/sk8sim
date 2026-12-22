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
      let grip = 0, purple = 0, orange = 0;
      for (let i = 0; i < data.length; i += 4) {
        const r = data[i], g = data[i+1], b = data[i+2];
        if (r < 75 && g < 75 && b < 95) grip++;
        if (b > 170 && b-r > 70 && b-g > 85) purple++;
        if (r > 180 && r-g > 75 && r-b > 100) orange++;
      }
      return {grip,purple,orange};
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
  await click('Foot setup');
  await page.screenshot({path:'.playwright/placement.png',fullPage:true});
  const response = () => page.locator('#response').innerText();
  const reference = await response();
  await page.getByRole('slider',{name:'Right · tail'}).press('Home');
  assert.notEqual(await response(),reference,'pop contact must change the computed response');
  await page.check('#goofy');
  assert.ok(await page.getByRole('slider',{name:'Left · tail'}).isVisible());
  await page.uncheck('#goofy');
  await click('Inputs & air');
  await page.uncheck('#air');
  assert.match(await response(),/0\.00 N/);
  await page.check('#air');
  await page.getByRole('slider',{name:'Crosswind'}).press('End');
  assert.notEqual(await response(),reference,'relative wind must affect the board');
  await click('Reset inputs');
  await page.getByRole('slider',{name:'Pop force'}).press('Home');
  assert.match(await response(),/No launch/);
  await click('Reset inputs');
  await click('Forces');
  await click('BS pop shove-it'); await click('Nollie'); await click('Rough');
  assert.match(await page.locator('#run-info').textContent(), /BS pop shove-it · Nollie · Rough/);
  await click('Top'); await click('Side'); await click('3D');
  await page.selectOption('#speed','1'); await click('Play');
  await page.waitForFunction(() => document.querySelector('#time').value === document.querySelector('#time').max);
  await click('Restart');
  assert.equal(await page.inputValue('#time'),'0');
  await page.setViewportSize({ width:390, height:844 });
  await page.screenshot({ path:'.playwright/mobile.png',fullPage:true });
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'Mobile horizontal overflow');
  assert.deepEqual(errors,[]);
  console.log('WebGPU deck and both contact markers rendered. Estimates, controls, playback and mobile width passed.');
} finally {
  await browser?.close();
  await server.close();
}
