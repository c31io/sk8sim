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
  const click = name => page.getByRole('button', {name, exact:true}).click();
  const display = page.locator('#display [aria-pressed=true]');
  assert.equal(await display.innerText(),'Feet');
  await page.screenshot({ path:'.playwright/desktop.png',fullPage:true });
  const capacity=page.locator('#capacity');
  const energy=page.locator('#energy');
  const readWork=async cells=>{
    const values=await cells.allTextContents();
    assert.equal(values.length,3,'left, right and combined cost');
    for (const value of values) assert.match(value,/^\d+\.\d J$/);
    const [left,right,total]=values.map(parseFloat);
    assert.ok(Math.abs(left+right-total)<.16,'both sides contribute to the cost');
    return [left,right,total];
  };
  const liveWork=async ()=>parseFloat(await energy.locator('#spent').textContent());
  const liveForce=async ()=>{
    const values=await energy.locator('#curve-key b').allTextContents();
    for (const value of values) assert.match(value,/^\d+ N$/);
    const [left,right,total]=values.map(parseFloat);
    assert.ok(Math.abs(left+right-total)<=1,'combined downward push');
    return [left,right,total];
  };
  const phaseWork=name=>readWork(energy.getByRole('row').filter({
    has:page.getByRole('rowheader',{name,exact:true}),
  }).getByRole('cell'));
  assert.ok(await energy.getByRole('img',{name:/force in newtons/}).isVisible());
  assert.equal(await liveWork(),0);
  const support=await liveForce();
  assert.ok(Math.abs(support[2]-40*9.81)<1,'support body weight before driving');
  assert.deepEqual(await page.locator('#pushes text:visible').allTextContents(),[`L ${support[0]} N`,`R ${support[1]} N`]);
  assert.equal(await capacity.innerText(),'Within joint limits');
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),1);
  await page.getByRole('button',{name:'Inputs & air',exact:true}).click();
  await page.getByRole('slider',{name:'Knee speed',exact:true}).press('Home');
  assert.match(await capacity.innerText(),/^Stopped · (left|right) (ankle|knee) (speed|torque)/);
  const lastValid=Number(await page.locator('#time').getAttribute('max'));
  assert.ok(lastValid>0 && await page.locator('#sequence').getByText('Roll away').count()===0);
  await click('Energy');
  assert.equal(await energy.getByRole('rowheader',{name:'Landing'}).count(),0,'no absorption after an early stop');
  await page.fill('#time',String(lastValid));
  assert.equal(await liveWork(),(await phaseWork('Takeoff'))[2],'stop at the last feasible pose');
  assert.deepEqual(await phaseWork('Run total'),await phaseWork('Takeoff'));
  await click('Inputs & air');
  await capacity.click();
  assert.equal(await display.innerText(),'Legs');
  assert.equal(Number(await page.inputValue('#time')),lastValid+1);
  assert.match(await capacity.innerText(),/^Requested only/);
  assert.ok(await page.locator('#joints .over:visible').count()>0);
  await page.locator('.player').screenshot({path:'.playwright/joint-limit.png'});
  await click('Feet');
  await page.uncheck('#preview');
  assert.equal(Number(await page.locator('#time').getAttribute('max')),lastValid);
  await click('Legs');
  assert.equal(await page.locator('#ankle-peaks tbody tr').count(),1,'no landing peaks beyond a stopped attempt');
  await click('Feet');
  await page.getByRole('button',{name:'Reset inputs',exact:true}).click();
  await click('Energy');
  await page.getByRole('button',{name:'Hippie jump',exact:true}).click();
  assert.equal(await capacity.innerText(),'Within joint limits');
  await page.getByRole('button',{name:'Inputs & air',exact:true}).click();
  await page.getByRole('slider',{name:'Knee speed',exact:true}).press('Home');
  assert.match(await capacity.innerText(),/knee speed/);
  await page.getByRole('button',{name:'Reset inputs',exact:true}).click();
  await click('Energy');
  await page.getByRole('button',{name:'Kickflip',exact:true}).click();
  assert.ok(!await page.isChecked('#preview'));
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
  assert.equal(await page.locator('#position-label').innerText(),'Takeoff positions');
  for (const [i,side] of ['L','R'].entries()) {
    const text = await page.locator('.estimate').nth(i).innerText();
    assert.ok(text.startsWith(side) && /\d+ cm/.test(text),text);
  }
  const takeoff=await phaseWork('Takeoff');
  assert.ok(takeoff.every(work=>work>0));
  const jump=await phaseWork('Jump'), transfer=await phaseWork('Transfer'), snap=await phaseWork('Pop');
  assert.ok(takeoff.every((n,i)=>Math.abs(n-jump[i]-transfer[i]-snap[i])<.21),'takeoff includes the transfer and pop once');
  await click('Legs');
  const pass=page.locator('#passage');
  await click('Side');
  for (const [name,kind] of [['Ollie','4 decks'],['Hippie jump','Rod'],['Heelflip','3 decks'],
    ['FS pop shove-it','3 decks'],['BS pop shove-it','3 decks'],['Kickflip','3 decks']]) {
    await click(name);
    assert.equal(await capacity.innerText(),'Within joint limits',name);
    assert.ok((await pass.innerText()).startsWith(kind) && (await pass.innerText()).endsWith('mm clear'),name);
    await pass.click();
    assert.ok(Number(await page.inputValue('#time'))>300);
    const joints=page.locator('#joints');
    assert.match(await joints.innerText(),/Knee flexion.*°/);
    assert.equal(await page.locator('.skeleton .knee:visible').count(),2);
    if (name==='Ollie' || name==='Hippie jump') await stage.screenshot({path:`.playwright/crossing-${kind[0]}.png`});
    if (name==='Ollie') {
      await page.locator('#sequence').getByText('Level',{exact:true}).click();
      assert.match(await page.locator('#description').innerText(),/^Level .* 0° nose/);
      await stage.screenshot({path:'.playwright/high-ollie-side.png'});
      await page.locator('#sequence').getByText('Bone',{exact:true}).click();
      assert.match(await page.locator('#description').innerText(),/^Bone .* -[23]\d° nose/);
      const centers=selector=>page.locator(`.skeleton .${selector}`).evaluateAll(nodes=>
        nodes.map(node=>node.getBoundingClientRect().y));
      const [front,rear]=await centers('ankle');
      assert.ok(front>rear+8,'raised rear ankle through the nose dip');
      await stage.screenshot({path:'.playwright/high-bone-side.png'});
      await click('Top');
      const [left,right]=await centers('hip');
      assert.ok(Math.abs(left-right)>5,'pelvis opens toward the guide foot');
      await stage.screenshot({path:'.playwright/high-bone-top.png'});
      await click('Side');
    }
  }
  await page.click('#feet');
  await page.fill('#time','600');
  assert.ok(!(await page.locator('#joints').innerText()).includes('NaN'));
  await page.click('#feet');
  await click('3D');
  await click('Feet');
  await click('Restart');
  assert.ok(await pass.isVisible());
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
  await phase('Pop');
  const popTime=Number(await page.inputValue('#time'));
  const strikeStart=parseInt(await page.locator('#sequence button').filter({hasText:/^Strike/}).locator('time').innerText());
  await page.fill('#time',String(strikeStart));
  assert.equal(await liveWork(),takeoff[2],'flick begins at the end of takeoff');
  await page.fill('#time',String(Math.round((popTime+strikeStart)/2)));
  const sliding=await pixels();
  assert.ok(sliding.purpleX<ready.purpleX-25 && sliding.orange>800,'front sole slides up the grip as the back foot pops');
  await phase('Strike');
  assert.equal(await arrows.count(),1);
  const flickBadge=await page.locator('#pushes text:visible').textContent();
  assert.match(flickBadge,/^L \d+ N$/);
  assert.equal(parseFloat(flickBadge.slice(1)),(await liveForce())[0]);
  const flick=await pixels();
  const pin=await page.locator('#pushes .pin:visible').boundingBox();
  const toeX=pin.x+pin.width/2-(await stage.boundingBox()).x;
  // The pointed foot is foreshortened from above. Its pressure marker
  // must still lead the moving sole, not sit on its centroid.
  assert.ok(toeX<flick.purpleX-20 && flick.purpleX<sliding.purpleX && flick.purpleY>sliding.purpleY && flick.orange>800,
    'the toe, not the middle of the shoe, should press the heel-side pocket');
  await click('3D');
  await stage.screenshot({path:'.playwright/slide.png'});
  const flightTime=Number(await page.inputValue('#time'))+80;
  await page.fill('#time',String(flightTime));
  const airborneWork=await liveWork(), flickWork=await phaseWork('Flick');
  assert.notEqual(flickWork[0],0,'the guide foot works during the flick');
  assert.deepEqual(await liveForce(),[0,0,0]);
  assert.ok(airborneWork>takeoff[2]+flickWork[2],'flight effort is separate from the jump and flick');
  await stage.screenshot({path:'.playwright/flick.png'});
  await click('Legs');
  await click('Side');
  const player=page.locator('.player');
  const rider=page.locator('#rider-overlay .rider-dot');
  const board=page.locator('#rider-overlay .board-dot');
  const stats=page.locator('#rider-panel');
  await player.screenshot({path:'.playwright/rider.png'});
  const anklePeaks=page.locator('#ankle-peaks button');
  assert.equal(await anklePeaks.count(),4);
  for (const [i,button] of (await anklePeaks.all()).entries()) {
    const [,side,value,time]=(await button.innerText()).match(/^([LR]) ([\d.]+)\s+(\d+) ms$/);
    await button.click();
    assert.equal(await page.inputValue('#time'),time);
    const row=i%2 ? 'Ankle · N·m' : 'Ankle force · N';
    const live=page.locator('#joints tr').filter({hasText:row}).locator('td').nth(side==='L'?0:1);
    assert.equal(await live.innerText(),value,'seek to the ankle that actually took the peak load');
    assert.equal(Number(time)>flightTime,i>=2,'separate takeoff and landing peaks');
  }
  await phase('Strike');
  await stage.screenshot({path:'.playwright/kick-knee.png'});
  await click('Top');
  await stage.screenshot({path:'.playwright/kick-open.png'});
  await click('Side');
  await page.fill('#time',String(flightTime+65));
  await stage.screenshot({path:'.playwright/kick-through.png'});
  await page.fill('#time',String(flightTime));
  const bodyBox=await rider.boundingBox(), boardBox=await board.boundingBox();
  assert.ok(bodyBox.y+70<boardBox.y,'rider COM above the deck in side view');
  const airStats=await stats.innerText();
  const riderL=await page.locator('#rider-plot .axes').innerText();
  await page.fill('#time',String(flightTime+45));
  assert.notEqual(await stats.innerText(),airStats,'moving rider position and velocity');
  assert.equal(await page.locator('#rider-plot .axes').innerText(),riderL,'no rider torque in free flight');
  assert.deepEqual(await liveForce(),[0,0,0]);
  assert.ok(await liveWork()>airborneWork,'moving the limbs in flight has a cost without a foot push');
  await phase('Catch');
  assert.notEqual(await page.locator('#rider-plot .axes').innerText(),riderL,'catch changes angular momentum');
  await page.fill('#time',String(flightTime));
  assert.equal(await stats.innerText(),airStats,'rider state must not depend on seek order');
  await click('Top');
  await stage.screenshot({path:'.playwright/rider-top.png'});
  assert.ok(Math.abs((await rider.boundingBox()).y-(await board.boundingBox()).y)<60,'plan view removes COM height');
  const spinLength=()=>page.locator('#rider-overlay .board-l').evaluate(el=>el.getTotalLength());
  const flipping=await spinLength();
  await page.fill('#time','320');
  assert.ok(await spinLength()>flipping+20,'strong pitch at pop should draw a longer arrow than free spin');
  await page.fill('#time','0');
  assert.equal(await page.locator('#rider-overlay :is(.rider-l,.board-l):visible').count(),0,
    'hide small momentum without hiding the centers');
  assert.ok(await rider.isVisible() && await board.isVisible());
  await page.fill('#time',String(flightTime));
  assert.equal(await page.locator('#rider-overlay :is(.rider-l,.board-l):visible').count(),2);
  assert.equal(await spinLength(),flipping,'restore the same vector after seeking');
  // The optional PMX is local-only. A slow first load must not switch
  // back over a more recent selection or restart the active trick.
  await click('Skater');
  await click('Feet');
  assert.equal(await display.innerText(),'Feet');
  await click('3D');
  await click('Skater');
  await page.locator('#display button[aria-busy]').waitFor({state:'detached'});
  const status=await page.locator('#display-status').innerText();
  if (existsSync('.skater/祀.pmx')) {
    assert.equal(await display.innerText(),'Skater',status);
    assert.equal(await page.inputValue('#time'),String(flightTime));
    assert.ok(await stats.isVisible() && await page.locator('.skeleton').isHidden());
    await stage.screenshot({path:'.playwright/skater.png'});
    const posed=await pixels();
    assert.ok(posed.grip>1200,`expected a textured skater above the deck, got ${posed.grip} dark pixels`);
    await click('Side');
    await page.fill('#time','0');
    await stage.screenshot({path:'.playwright/skater-drive.png'});
    const drivePixels=await pixels();
    // Two input events can land within one WebGPU animation frame. The
    // second pose must not reuse the first event's airborne bone matrices.
    await page.locator('#time').evaluate((slider,t)=>{
      for (const value of [t,0]) {
        slider.value=value;
        slider.dispatchEvent(new Event('input',{bubbles:true}));
      }
    },flightTime);
    assert.equal((await pixels()).grip,drivePixels.grip,'same grounded pose after an immediate reverse seek');
    await pass.click();
    await stage.screenshot({path:'.playwright/skater-air.png'});
    await phase('Landing');
    await stage.screenshot({path:'.playwright/skater-land.png'});
    await phase('Roll away');
    await stage.screenshot({path:'.playwright/skater-compressed.png'});
    await page.fill('#time',await page.getAttribute('#time','max'));
    await stage.screenshot({path:'.playwright/skater-riding.png'});
    await page.fill('#time',String(flightTime));
    await click('3D');
    assert.equal((await pixels()).grip,posed.grip,'reverse seek restores the skater and trailing fabric');
    await click('Side');
    await click('Goofy');
    await click('Ollie');
    await phase('Bone');
    await stage.screenshot({path:'.playwright/skater-goofy.png'});
    await click('Regular');
    await click('Side');
    await page.fill('#time','700');
    await stage.screenshot({path:'.playwright/ollie-ankle.png'});
    await click('Kickflip');
  } else {
    assert.match(status,/npm run skater/);
    assert.equal(await display.innerText(),'Feet');
  }
  await click('Legs');
  await page.fill('#time',String(flightTime));
  assert.equal(await page.locator('.skeleton .knee:visible').count(),2);
  await click('Feet');
  assert.ok(await stats.isHidden() && await rider.isHidden());
  await click('3D');
  assert.equal(await page.locator('#pushes text:visible').count(),0);
  const clear=await pixels();
  assert.ok(clear.purple>800 && clear.orange>800,'both shoes stay visible as the deck flips');
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  await stage.screenshot({path:'.playwright/catch.png'});
  await click('Heelflip');
  await click('Top');
  await page.fill('#time','0');
  await stage.screenshot({path:'.playwright/heel-setup.png'});
  await click('3D');
  await phase('Strike');
  await stage.screenshot({path:'.playwright/heel.png'});
  const flickTime=Number(await page.inputValue('#time'));
  await energy.screenshot({path:'.playwright/flick-work.png'});
  const flickWidth=await plottedWidth(flickTime-10,20);
  const popWidth=await plottedWidth(280,20);
  const jumpWidth=await plottedWidth(50,20);
  await phase('Landing');
  const landingWidth=await plottedWidth(Number(await page.inputValue('#time')),20);
  assert.ok(flickWidth>2*landingWidth && popWidth>2*jumpWidth && Math.abs(flickWidth-popWidth)<.1,
    'pop and flick share a finer time scale than jump and landing');
  await page.fill('#time','600');
  assert.equal(await page.locator('#pushes text:visible').count(),0);
  await stage.screenshot({path:'.playwright/heel-600.png'});
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  const catchCard=page.locator('#sequence .active');
  const rearTime=parseInt(await catchCard.locator('time').innerText());
  const lag=Number((await catchCard.innerText()).match(/follows ([0-9]+) ms later/)[1]);
  await page.fill('#time',String(rearTime+lag-1));
  assert.equal(await page.locator('#pushes text:visible').count(),1);
  await page.fill('#time',String(rearTime+lag+1));
  assert.equal(await page.locator('#pushes text:visible').count(),2);
  await click('Inputs & air');
  await page.getByRole('slider',{name:'Catch scale'}).press('Home');
  assert.equal(await page.locator('#sequence').getByText('Catch',{exact:true}).count(),0);
  await click('Energy');
  assert.equal(await energy.getByRole('rowheader',{name:'Catch'}).count(),0,'no catch work for a missed catch');
  await click('Ollie');
  await phase('Strike');
  await stage.screenshot({path:'.playwright/ollie-drag.png'});
  const driveLabels=async ()=>(await page.locator('#pushes text:visible').allTextContents()).map(label=>parseFloat(label.slice(1)));
  await phase('Jump');
  const drive=await driveLabels(), jumpX=await cursor();
  assert.ok(drive.length===2 && drive.every(n=>n>0));
  await phase('Transfer');
  const atTransfer=await driveLabels();
  assert.ok(atTransfer[0]<drive[0] && atTransfer[1]>drive[1],'transfer the load to the popping foot');
  assert.deepEqual(atTransfer,(await liveForce()).slice(0,2));
  const transferX=await cursor();
  await energy.screenshot({path:'.playwright/drive.png'});
  await phase('Pop');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R \d+ N$/);
  await phase('Landing');
  await energy.screenshot({path:'.playwright/impact.png'});
  const impactX=await cursor();
  const impactTime=Number(await page.inputValue('#time'));
  const atImpact=await liveWork(), absorbed=await phaseWork('Landing');
  assert.ok(absorbed.every(n=>n>0),'braking costs energy on both sides');
  await phase('Roll away');
  const atBottom=await liveWork();
  assert.ok(Math.abs(atBottom-atImpact-absorbed[2])<.16,'landing cost excludes both takeoff and standing back up');
  const totals=await phaseWork('Run total');
  const phases=await energy.locator('tbody tr:not(.part) td:last-child').allTextContents();
  assert.ok(Math.abs(phases.reduce((sum,s)=>sum+parseFloat(s),0)-totals[2])<.051*(phases.length+1),
    'every interval billed once');
  assert.ok(jumpX<transferX && transferX<impactX && impactX<await cursor(),'one increasing elapsed-time axis');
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
  assert.deepEqual(await driveLabels(),atTransfer,'reverse seek restores force without replaying');
  await click('Top');
  await phase('Bone');
  const boneOffset=(await page.locator('#description').innerText()).match(/(\d+) mm (toe|heel) side of COM/);
  assert.ok(boneOffset && Number(boneOffset[1])<50,'board stays laterally close to the rider');
  await stage.screenshot({path:'.playwright/bone-top.png'});
  await click('Side');
  await stage.screenshot({path:'.playwright/bone-side.png'});
  const boneTime=Number(await page.inputValue('#time'));
  await phase('Level');
  assert.ok(Number(await page.inputValue('#time'))<boneTime);
  assert.match(await page.locator('#description').innerText(),/0° nose/);
  await stage.screenshot({path:'.playwright/ollie-level.png'});
  await phase('Back drag');
  assert.ok(Number(await page.inputValue('#time'))>boneTime);
  assert.match(await page.locator('#pushes text:visible').textContent(),/^R/);
  await stage.screenshot({path:'.playwright/ollie-pull.png'});
  await phase('Landing');
  const trucks=(await page.locator('#description').innerText()).match(/Nose (\d+) ms · Tail (\d+) ms/);
  assert.ok(trucks && trucks.slice(1).every(t=>Number(t)>=impactTime && Number(t)<=impactTime+1),'both trucks land within 1 ms');
  assert.match(await page.locator('#description').innerText(),/Centered under COM|\b1 mm (toe|heel) side of COM/);
  await stage.screenshot({path:'.playwright/ollie-touch.png'});
  await click('Legs');
  await page.click('#feet');
  await click('Foot setup');
  assert.equal(await display.innerText(),'Feet');
  assert.equal(await page.locator('#feet').getAttribute('aria-pressed'),'true');
  assert.match(await page.locator('#placement p').innerText(),/intended stance/);
  const aim=page.getByRole('slider',{name:'Right · tail'});
  await aim.press('ArrowLeft');
  const actual=Number((await page.locator('#description').innerText()).match(/R: ([0-9]+) mm toward tail/)[1]);
  assert.ok(Math.abs(actual-Number(await aim.inputValue()))<10,'rear foot follows the edited landing reach');
  await aim.press('ArrowRight');
  await click('Energy');
  await click('Side');
  await phase('Bone');
  await click('Top');
  await click('FS pop shove-it');
  await phase('Pop');
  // Top is 0.001 rad off vertical. The downward load can contribute
  // up to .001/.025 of the shortest visible arrow's projected length.
  assert.ok((await vertical()).every(y=>Math.abs(y)<.04),'no sideways push during the loaded pop');
  await phase('Shove');
  const [fsGuide,fsRear]=await vertical();
  await stage.screenshot({path:'.playwright/scoop.png'});
  await phase('Level');
  const levelTime=Number(await page.inputValue('#time'));
  assert.match(await page.locator('#description').innerText(),/0° pitch/);
  await stage.screenshot({path:'.playwright/shove-level.png'});
  await phase('Catch');
  assert.match(await page.locator('#pushes text:visible').textContent(),/^L/);
  assert.ok(Math.abs(parseFloat(await page.locator('#description').innerText()))>160,'shove catch near the half-turn');
  const caughtTime=Number(await page.inputValue('#time'));
  assert.ok(caughtTime-levelTime>150,'shove turns over a level deck well before the catch');
  const caughtPixels=await pixels();
  await page.fill('#time',String(caughtTime-35));
  const approaching=await pixels();
  assert.ok(Math.hypot(approaching.purpleX-caughtPixels.purpleX,approaching.purpleY-caughtPixels.purpleY)>3,
    'front shoe travels with the turning grip');
  await phase('Catch');
  await stage.screenshot({path:'.playwright/shove-catch.png'});
  const caughtAt=async()=>Number((await page.locator('#sequence .active').innerText()).match(/([0-9]+) mm toward the tail/)[1]);
  const originalGrip=await caughtAt();
  await phase('Landing');
  assert.match(await page.locator('#description').innerText(),/heel side of COM/);
  await click('Foot setup');
  await click('Landing');
  const catchSlider=page.getByRole('slider',{name:'Left · tail'});
  await catchSlider.press('ArrowLeft');
  await catchSlider.press('ArrowLeft');
  await phase('Catch');
  const editedGrip=await caughtAt();
  assert.equal(editedGrip,originalGrip-10);
  await phase('Landing');
  assert.ok((await page.locator('#description').innerText()).includes(`L: ${editedGrip} mm toward tail`));
  await click('Energy');
  await click('BS pop shove-it');
  await phase('Shove');
  const [bsGuide,bsRear]=await vertical();
  assert.ok(fsRear<-.95 && bsRear>.95 && fsGuide>.3 && bsGuide<-.3,'both shoes reverse the turning couple');
  await phase('Landing');
  assert.match(await page.locator('#description').innerText(),/toe side of COM/);
  await click('Kickflip');
  await click('Foot setup');
  await page.screenshot({path:'.playwright/placement.png',fullPage:true});
  await click('Landing');
  const touchdown = Number(await page.inputValue('#time'));
  assert.ok(touchdown>300 && touchdown<Number(await page.locator('#time').getAttribute('max')));
  const landingSlider=page.getByRole('slider',{name:'Right · tail'});
  assert.equal(await landingSlider.inputValue(),'205');
  await landingSlider.press('ArrowRight');
  const editedTouch=Number(await page.inputValue('#time'));
  assert.notEqual(editedTouch,touchdown,'the new rear grip should change flight');
  const reported=Number((await page.locator('#description').innerText()).match(/R: ([0-9]+) mm toward tail/)[1]);
  assert.notEqual(reported,Number(await landingSlider.inputValue()));
  await click('Energy');
  assert.ok((await page.locator('#estimates').innerText()).includes(`${reported/10} cm toward tail`));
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
  await page.getByRole('slider',{name:'Pop scale'}).press('Home');
  assert.match(await response(),/No launch/);
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await click('Reset inputs');
  await click('Energy');
  await click('Hippie jump');
  await click('Inputs & air');
  const spring=page.getByRole('slider',{name:'Bushing stiffness'});
  const stock=await spring.inputValue();
  await spring.press('Home');
  assert.ok(await page.locator('#bite').isVisible(),'very soft setup should bite');
  assert.equal(await page.inputValue('#time'),await page.locator('#time').getAttribute('max'));
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await click('Find softest landing setup');
  await page.waitForSelector('#fit-status:text(\"Softest tested\")');
  assert.ok(Number(await spring.inputValue())<Number(stock),'a level landing should allow softer trucks than the single-wheel proof load');
  assert.ok(await page.locator('#bite').isHidden());
  const tightest=await page.inputValue('#time');
  await click('Restart');
  await page.click('#clearance');
  assert.equal(await page.inputValue('#time'),tightest);
  assert.ok(parseFloat(await page.locator('#wheel-gap').innerText())>=1);
  await page.click('#stock');
  await click('Ollie');
  await page.getByRole('slider',{name:'Approach lean'}).press('End');
  await page.fill('#time','100');
  const truckValue=id=>page.locator(id).innerText().then(parseFloat);
  assert.ok(await truckValue('#nose-steer')*await truckValue('#tail-steer')<0,'trucks steer oppositely');
  await player.screenshot({path:'.playwright/carve.png'});
  await phase('Bone');
  const carvedOffset=(await page.locator('#description').innerText()).match(/(\d+) mm (toe|heel) side of COM/);
  // At full lean the lighter rider travels slightly farther toe-side
  // than the board. The relative offset reverses, not the world travel.
  assert.ok(carvedOffset && Number(carvedOffset[1])<Number(boneOffset[1]) && carvedOffset[2]==='heel');
  assert.ok(await truckValue('#side-travel')>90,'board travel is distinct from the bone relative to the rider');
  await phase('Wheel contact');
  assert.ok(await truckValue('#side-travel')>80,'carve carries sideways into wheel contact');
  await page.screenshot({path:'.playwright/steering.png',fullPage:true});
  await click('Reset inputs');
  await click('Energy');
  await click('Hippie jump');
  await phase('Clear');
  const clearX=await cursor();
  await phase('Landing');
  const clearWidth=await cursor()-clearX;
  await page.fill('#time',String(Number(await page.inputValue('#time'))-40));
  await stage.screenshot({path:'.playwright/hippie-approach.png'});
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
  assert.ok(await page.getByRole('button',{name:'Rough · To-do'}).isDisabled());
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
  const landingCard=await page.locator('#sequence button').filter({hasText:/^Landing/}).innerText();
  for (const [i,endName] of ['tail','nose'].entries()) {
    const mm=Number(landingCard.match(new RegExp(`([0-9]+) mm toward ${endName}`))[1]);
    assert.ok((await page.locator('.estimate').nth(i).innerText()).includes(`${mm/10} cm toward ${endName}`));
  }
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
  assert.ok(first.length===2 && first.every((angle,i)=>Math.abs(next[i]-angle)<3),'roll-away arrows should stay steady');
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
  await click('Legs');
  await phase('Shove');
  await player.screenshot({path:'.playwright/rider-mobile.png'});
  assert.ok(await stats.isVisible() && await rider.isVisible());
  assert.equal(await page.locator('#support').isVisible(),false);
  await phase('Landing');
  assert.match(await page.locator('#support').innerText(),/mm inside wheel support/);
  await player.screenshot({path:'.playwright/rider-landing.png'});
  await click('Hippie jump');
  await click('Inputs & air');
  await page.getByRole('slider',{name:'Crosswind'}).press('End');
  await phase('Balance lost');
  assert.equal(await page.locator('#support').innerText(),'Outside wheel support');
  assert.equal(await page.locator('#sequence').getByText('Roll away',{exact:true}).count(),0);
  await player.screenshot({path:'.playwright/rider-miss.png'});
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'Mobile horizontal overflow');
  assert.deepEqual(errors,[]);
  console.log('WebGPU deck, takeoff/landing edits, roll-away soles, seeking, playback and mobile width passed.');
} finally {
  await browser?.close();
  await server.close();
}
