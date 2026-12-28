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
  let modelRequests=0;
  page.on('request',request=>{ if (request.url().endsWith('.pmx')) modelRequests++; });
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', msg => { if (msg.type() === 'error') errors.push(msg.text()); });
  const stage=page.locator('.stage');
  const phases=page.getByRole('group',{name:'Setup phase'});
  const editPhase=name=>phases.getByRole('button',{name,exact:true}).click();
  const selectedTrick=page.locator('#tricks [aria-pressed=true]'), loading=page.locator('#loading');
  // Hold the real worker response so even a fast machine has a usable
  // board and editable setup before any motion or readings are available.
  const gate=Promise.withResolvers();
  await page.route('**/physics.wasm',async route=>{
    await gate.promise;
    await route.continue();
  },{times:1});
  try {
    await page.goto(server.resolvedUrls.local[0]);
    assert.equal(await selectedTrick.innerText(),'Kickflip');
    assert.equal(await page.locator('h1').innerText(),'Kickflip');
    assert.match(await page.locator('#description').innerText(),/Toe flick/);
    assert.match(await loading.innerText(),/Solving Kickflip/);
    assert.deepEqual(await phases.locator('button').allInnerTexts(),['Roll-in','Pop','Flicking','Catching','Landing','Roll-away']);
    assert.ok(await page.getByLabel('Shoe length').isEnabled());
    await page.getByRole('button',{name:'Goofy',exact:true}).click();
    assert.match(await page.locator('.estimate').last().innerText(),/^R.*nose/s);
    await page.getByRole('button',{name:'Regular',exact:true}).click();
    assert.ok(await page.locator('#play').isDisabled() && await page.locator('#time').isDisabled());
    assert.equal(await page.locator('#response strong:not(:empty), #chart svg, #sequence button').count(),0);
    await page.locator('canvas[data-backend=webgpu]').waitFor({timeout:45000});
    await page.screenshot({path:'.playwright/loading-desktop.png',fullPage:true});
    await page.setViewportSize({width:390,height:844});
    await page.screenshot({path:'.playwright/loading-mobile.png',fullPage:true});
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    const badge=await loading.boundingBox(), camera=await page.locator('#camera').boundingBox();
    assert.ok(badge.y+badge.height<camera.y,'loading leaves the camera controls clear');
    await page.setViewportSize({width:1440,height:960});
    await page.getByRole('button',{name:'Top',exact:true}).click();
    assert.ok((await pixels()).grip>10000,'the board is visible before the first fitted pose');
    await page.getByRole('button',{name:'3D',exact:true}).click();
    await editPhase('Flicking');
    assert.ok(await page.getByLabel('Toe below COM target').isEnabled());
    assert.ok(await page.locator('#inspect-goal').isDisabled() && await page.locator('#condition-overlay').isHidden());
    await editPhase('Landing');
    const auto=page.locator('#landing-positions').getByLabel('Right · tail');
    assert.ok(await auto.isDisabled() && await auto.getAttribute('aria-valuetext')==='Auto');
    assert.ok(await page.getByLabel('Bushing stiffness').isEnabled());
    await editPhase('Roll-in');
    await page.uncheck('#air');
    assert.ok(await page.locator('#solve').isDisabled());
  } finally {
    gate.resolve();
  }
  // The saved commands still need a board integration and full body fit.
  await page.waitForFunction(() => document.querySelector('#engine').textContent !== 'Initializing',null,{timeout:45000});
  assert.equal(await page.locator('canvas').getAttribute('data-backend'), 'webgpu', errors.join('\n'));
  await page.evaluate(() => document.fonts.ready);
  const settled=(timeout=45000)=>page.locator('#tricks[aria-busy]').waitFor({state:'detached',timeout});
  const click=async name=>{
    await page.getByRole('button',{name,exact:true}).click();
    await settled(name.startsWith('Optimize ') ? 120000 : 45000);
  };
  const solve=page.getByRole('button',{name:'Solve',exact:true});
  const adjust=async (slider,key)=>{
    await slider.press(key);
    await click('Solve');
  };
  const display = page.locator('#display [aria-pressed=true]');
  assert.equal(await display.innerText(),'Feet');
  assert.equal(await selectedTrick.innerText(),'Kickflip');
  assert.ok(await loading.isHidden());
  assert.ok(await page.locator('#play').isEnabled());
  assert.ok(!await page.isChecked('#air') && await solve.isEnabled(),'edits during startup stay pending');
  assert.ok(parseFloat(await page.locator('#response strong').last().innerText())>0,'initial run still has air');
  await click('Reset inputs');
  await click('Solve');
  await page.getByRole('banner').scrollIntoViewIfNeeded();
  await page.screenshot({ path:'.playwright/desktop.png',fullPage:true });
  const capacity=page.locator('#capacity');
  const energy=page.getByRole('region',{name:'Solution'});
  const pass=page.locator('#passage'), description=page.locator('#description');
  const forceLabels=page.locator('#pushes text:visible');
  const time=async()=>Number(await page.inputValue('#time'));
  const seek=t=>page.fill('#time',String(Math.round(t)));
  const finishTime=async()=>Number(await page.getAttribute('#time','max'));
  const card=name=>page.locator('#sequence button').filter({has:page.getByText(name,{exact:true})});
  const startOf=async name=>parseInt(await card(name).locator('time').innerText());
  async function phase(name) {
    const button=card(name), title=await button.getAttribute('title');
    const inspect=title ? Number(title.match(/^Inspect motion at ([\d.]+) ms$/)[1]) : await startOf(name);
    await button.click();
    const at=await time();
    assert.equal(at,Math.round(inspect),`seek to ${name}`);
    return at;
  }
  async function crossing() {
    const inspect=Number((await pass.getAttribute('title')).match(/^Inspect crossing at (\d+) ms$/)[1]);
    await pass.click();
    assert.equal(await time(),inspect,'seek to the measured obstacle crossing');
    return inspect;
  }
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
    for (const value of values) assert.match(value,/^-?\d+ N$/);
    const [left,right,total]=values.map(parseFloat);
    assert.ok(Math.abs(left+right-total)<=1,'combined downward push');
    return [left,right,total];
  };
  async function checkForces() {
    const [left,right]=await liveForce();
    const labels=await forceLabels.allTextContents();
    const expected=[`L ${left} N`,`R ${right} N`];
    for (const [i,n] of [left,right].entries()) {
      if (n) assert.ok(labels.includes(expected[i]),`${expected[i]} missing from the board`);
    }
    assert.deepEqual(labels,expected.filter(label=>labels.includes(label)),'signed reactions match the live force legend');
    assert.equal(await page.locator('#pushes .pin:visible').count(),labels.length);
    return [left,right];
  }
  const workRow=name=>energy.getByRole('row').filter({
    has:page.getByRole('rowheader',{name,exact:true}),
  });
  const phaseWork=name=>readWork(workRow(name).getByRole('cell'));
  async function interval(name) {
    const range=await workRow(name).getAttribute('title');
    const [,start,end]=range.match(/^(\d+)–(\d+) ms$/);
    assert.ok(+end>+start,`${name} has positive duration`);
    return [+start,+end];
  }
  assert.ok(await energy.getByRole('img',{name:/force in newtons/}).isVisible());
  assert.ok(await energy.locator('#work-table').isVisible());
  await editPhase('Flicking');
  const goals=page.locator('#conditions'), overlay=page.locator('#condition-overlay');
  const leadMode=goals.getByLabel('Knee lead mode'), depthMode=goals.getByLabel('Toe below COM mode');
  const measuredLead=goals.locator('#follow-goals .condition span').last();
  const loadedLead=goals.locator('#loaded-goals .condition span');
  await click('Loaded lead');
  const originalLead=await loadedLead.innerText();
  await goals.getByLabel('Loaded lead mode').selectOption('preferred');
  await goals.getByLabel('Loaded lead target').fill('30');
  assert.equal(await loadedLead.innerText(),originalLead);
  await click('Solve');
  assert.equal(await leadMode.inputValue(),'auto');
  const reached=await loadedLead.innerText();
  assert.ok(Number.isFinite(parseInt(reached)) && Number.isFinite(parseInt(await measuredLead.innerText())) && await overlay.isVisible());
  const hip=page.locator('#joints tr').filter({hasText:'Hip · N·m'}).locator('td');
  const moments=await hip.allInnerTexts();
  assert.ok(moments.every(value=>Number(value)>0));
  await click('Goofy');
  assert.equal(await loadedLead.innerText(),reached);
  assert.deepEqual(await hip.allInnerTexts(),moments.reverse());
  await click('Regular');
  const activation=page.getByLabel(/Muscle activation/), reach=goals.getByLabel(/Extra lateral reach/);
  const recruitment=energy.locator('#recruitment'), activity=energy.locator('#drive-activity');
  const defaultReach=await reach.isChecked();
  const launch=page.locator('#motor-peaks');
  const motorValues=()=>launch.locator('tbody tr').evaluateAll(rows=>rows.map(row=>
    Array.from(row.querySelectorAll('td'),cell=>cell.textContent)));
  async function recruitmentBySide() {
    assert.ok(await activity.isVisible());
    const text=await activity.innerText();
    const [,left,right]=text.match(/left (\d+% \/ \d+%) · right (\d+% \/ \d+%)$/);
    for (const pair of [left,right]) {
      const levels=pair.split(' / ').map(parseFloat);
      assert.ok(levels.every(n=>n>=0 && n<=100) && levels.some(n=>n>0),text);
    }
    return [left,right];
  }
  await editPhase('Pop');
  await activation.check();
  await editPhase('Flicking');
  await reach.uncheck();
  await depthMode.selectOption('auto');
  assert.ok(await recruitment.isHidden() && await solve.isEnabled());
  await click('Solve');
  assert.match(await recruitment.innerText(),/toe-off \d+% \/ \d+%/);
  await recruitmentBySide();
  {
    const grip=goals.getByLabel(/Continuous grip/), tail=energy.locator('#tail-response');
    const reference=await tail.innerText();
    await grip.check();
    assert.equal(await tail.innerText(),reference);
    await click('Solve');
    const response=await tail.innerText();
    assert.notEqual(response,reference);
    assert.match(response,/ms loaded.*Tail rise from strike: \d+ mm.*ground.*normal pressure.*friction/);
    const angles=energy.locator('#pop-angles'), push=await angles.innerText();
    assert.match(push,/Rear push .*° from hip to pad .*° from shin .*° from vertical/);
    await reach.check();
    await depthMode.selectOption('preferred');
    await leadMode.selectOption('fixed');
    await editPhase('Pop');
    assert.ok(await launch.isVisible());
    const gains=page.locator('#motor-gains');
    await gains.locator('summary').click();
    await gains.getByLabel('Right · ankle').press('ArrowLeft');
    await click('Goofy');
    await editPhase('Flicking');
    assert.ok(await reach.isChecked());
    assert.equal(await depthMode.inputValue(),'preferred');
    assert.equal(await leadMode.inputValue(),'fixed');
    assert.equal(await goals.getByLabel('Loaded lead mode').inputValue(),'preferred');
    assert.equal(await tail.innerText(),response);
    assert.equal(await angles.innerText(),push);
    await click('Regular');
    await click('Reset inputs');
    assert.ok(!await grip.isChecked() && !await activation.isChecked());
    assert.equal(await reach.isChecked(),defaultReach);
  }
  await click('Solve');
  assert.ok(await recruitment.isHidden());
  assert.equal(await loadedLead.innerText(),originalLead);
  await editPhase('Pop');
  {
    const gains=page.locator('#motor-gains');
    const left=gains.getByLabel('Left · knee'), right=gains.getByLabel('Right · knee');
    for (const stance of ['Regular','Goofy']) {
      await click(stance);
      const baseline=await motorValues();
      await left.fill('80');
      assert.ok(await solve.isEnabled());
      assert.deepEqual(await motorValues(),baseline,'drive edits are pending until Solve');
      await click(stance==='Regular'?'Goofy':'Regular');
      assert.equal(await right.inputValue(),'80','pending gains follow the mirrored leg');
      assert.equal(await left.inputValue(),'100');
      await click(stance);
      await click('Solve');
      const reduced=await motorValues();
      assert.ok(Number(reduced[0][1])<Number(baseline[0][1]),`${stance}: weakening the left knee reduces its motor peak`);
      await click('Reset inputs');
      assert.equal(await left.inputValue(),'100');
      assert.deepEqual(await motorValues(),reduced,'reset stages the preset');
      await click('Solve');
      assert.deepEqual(await motorValues(),baseline,`${stance}: restoring drive restores both legs`);
    }
    await gains.locator('summary').click();
  }
  await click('Regular');
  await editPhase('Flicking');
  await click('Knee lead');
  const inspectGoal=goals.locator('#inspect-goal');
  const checkFollowThrough=async()=>assert.equal(await inspectGoal.innerText(),`Inspect follow-through · ${await time()} ms`);
  await checkFollowThrough();
  const freeLead=await measuredLead.innerText();
  assert.equal(await leadMode.inputValue(),'auto');
  assert.ok(Number.isFinite(parseInt(freeLead)) && await overlay.isVisible());
  const handle=overlay.locator('.handle');
  const ring=await handle.boundingBox();
  await page.mouse.move(ring.x+ring.width/2,ring.y+ring.height/2);
  await page.mouse.down();
  await page.mouse.move(ring.x+ring.width/2-32,ring.y+ring.height/2);
  await page.mouse.up();
  assert.equal(await leadMode.inputValue(),'preferred');
  assert.equal(await measuredLead.innerText(),freeLead);
  assert.ok(await solve.isEnabled() && await loading.isHidden());
  const leadTarget=parseInt(freeLead)>0 ? -50 : 50;
  await page.getByLabel('Knee lead target').fill(String(leadTarget));
  await page.locator('.workspace').screenshot({path:'.playwright/conditions-pending.png'});
  await click('Goofy');
  assert.equal(await measuredLead.innerText(),freeLead);
  await click('Solve');
  assert.ok(Math.abs(parseInt(await measuredLead.innerText())-leadTarget)<Math.abs(parseInt(freeLead)-leadTarget));
  await checkFollowThrough();
  await click('Regular');
  await page.fill('#time','0');
  assert.ok(await overlay.isHidden());
  await editPhase('Catching');
  assert.equal(await time(),await startOf('Catch'));
  assert.ok(await measuredLead.isHidden());
  await click('Front catch');
  assert.ok(await overlay.isVisible());
  await goals.getByLabel('Front catch mode').selectOption('fixed');
  await goals.getByLabel('Front catch target').fill('195');
  await editPhase('Landing');
  const frontStation=page.getByRole('slider',{name:'Left · nose'});
  assert.equal(await frontStation.inputValue(),'195');
  assert.ok(await overlay.isHidden());
  await frontStation.press('ArrowRight');
  await editPhase('Catching');
  assert.equal(await goals.getByLabel('Front catch target').inputValue(),'200');
  await editPhase('Flicking');
  await click('Reset inputs');
  await depthMode.selectOption('fixed');
  await goals.getByLabel('Toe below COM target').press('End');
  await click('Solve');
  assert.match(await capacity.innerText(),/Fixed toe depth missed/);
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await capacity.click();
  assert.ok(await overlay.isVisible());
  await page.uncheck('#preview');
  await click('Reset inputs');
  await click('Solve');
  assert.equal(await leadMode.inputValue(),'auto');
  await page.setViewportSize({width:390,height:844});
  await phases.scrollIntoViewIfNeeded();
  for (const name of ['Landing','Flicking']) {
    await editPhase(name);
    const {y,height}=await phases.boundingBox();
    assert.ok(y>=0 && y+height<=844,`${name}: the changing rider readouts must not scroll setup out of view`);
  }
  await page.screenshot({path:'.playwright/conditions-mobile.png',fullPage:true});
  assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  await page.setViewportSize({width:1440,height:960});
  await editPhase('Roll-in');
  await click('Feet');
  await click('3D');
  await click('Restart');
  assert.equal(await liveWork(),0);
  const support=await liveForce();
  assert.ok(Math.abs(support[2]-40*9.81)<1,'support body weight before driving');
  assert.ok(support[0]>0 && support[1]>0,'both feet support the rider before takeoff');
  assert.deepEqual(await forceLabels.allTextContents(),[`L ${support[0]} N`,`R ${support[1]} N`]);
  const legendColors=await energy.locator('#curve-key span').evaluateAll(nodes=>nodes.slice(0,2).map(n=>getComputedStyle(n).color));
  assert.notEqual(legendColors[0],legendColors[1]);
  assert.deepEqual(await page.locator('#pushes .pin:visible').evaluateAll(nodes=>nodes.map(n=>getComputedStyle(n).fill)),
    legendColors,'reaction pins use the matching left and right force colors');
  assert.equal(await capacity.innerText(),'Within joint limits');
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),1);
  await editPhase('Pop');
  assert.ok(await solve.isDisabled());
  const kneeSpeed=page.getByRole('slider',{name:'Knee speed',exact:true});
  await kneeSpeed.press('Home');
  await editPhase('Roll-in');
  await page.uncheck('#air');
  assert.ok(await solve.isEnabled() && await loading.isHidden());
  assert.ok(await page.locator('#wind').isHidden());
  assert.equal(await capacity.innerText(),'Within joint limits');
  await page.check('#preview');
  assert.equal(await capacity.innerText(),'Within joint limits','preview uses the last solved run');
  await page.uncheck('#preview');
  await page.check('#air');
  await click('Solve');
  assert.ok(await solve.isDisabled());
  assert.match(await capacity.innerText(),/^Stopped · (left|right) (ankle|knee) (speed|torque)/);
  const lastValid=Number(await page.locator('#time').getAttribute('max'));
  assert.ok(lastValid>0 && await page.locator('#sequence').getByText('Roll away').count()===0);
  assert.equal(await energy.getByRole('rowheader',{name:'Landing'}).count(),0,'no absorption after an early stop');
  await page.fill('#time',String(lastValid));
  assert.equal(await liveWork(),(await phaseWork('Takeoff'))[2],'stop at the last feasible pose');
  assert.deepEqual(await phaseWork('Run total'),await phaseWork('Takeoff'));
  await editPhase('Pop');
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
  await click('Reset inputs');
  assert.match(await capacity.innerText(),/^Stopped/,'reset stages the defaults');
  await click('Solve');
  await page.getByRole('button',{name:'Hippie jump',exact:true}).click();
  assert.ok(await loading.isVisible());
  assert.equal(await loading.innerText(),'Solving Hippie jump…');
  assert.equal(await selectedTrick.innerText(),'Kickflip','leave the displayed trick selected during the solve');
  await page.locator('.wrap:has(#tricks)').screenshot({path:'.playwright/loading-trick.png'});
  await settled();
  assert.ok(await loading.isHidden());
  assert.equal(await selectedTrick.innerText(),'Hippie jump');
  assert.equal(await capacity.innerText(),'Within joint limits');
  await editPhase('Jump');
  await kneeSpeed.press('Home');
  await click('Kickflip');
  assert.equal(await capacity.innerText(),'Within joint limits','pending limits do not travel to another trick');
  await click('Hippie jump');
  assert.equal(await kneeSpeed.inputValue(),'2');
  assert.equal(await capacity.innerText(),'Within joint limits');
  await click('Optimize launch');
  assert.match(await page.locator('#launch-status').innerText(),/No tested launch/);
  assert.ok(await solve.isEnabled(),'a failed launch search leaves the draft pending');
  assert.equal(await kneeSpeed.inputValue(),'2');
  assert.equal(await capacity.innerText(),'Within joint limits','failed searches leave the displayed attempt intact');
  await click('Solve');
  assert.match(await capacity.innerText(),/knee speed/);
  await click('Reset inputs');
  await click('Solve');
  assert.ok(await activity.isHidden() && await goals.isHidden() && await energy.locator('#pop-angles').isHidden());
  assert.equal(await page.getByRole('slider',{name:'Pop scale'}).count(),0,'no tail stroke on a hippie jump');
  // On unchanged presets the saved winners still produce a full recording.
  for (const [phase,action] of [['Roll-in','stance'],['Jump','launch']]) {
    await editPhase(phase);
    await click(`Optimize ${action}`);
    assert.match(await page.locator(`#${action}-status`).innerText(),/ J$/);
    assert.ok(await solve.isDisabled() && await card('Roll away').isVisible());
    assert.equal(await capacity.innerText(),'Within joint limits');
    await click('Reset inputs');
    await click('Solve');
  }
  await activation.check();
  assert.ok(await solve.isEnabled() && await activity.isHidden());
  await click('Solve');
  const active=await recruitmentBySide();
  await click('Goofy');
  assert.deepEqual(await recruitmentBySide(),active.reverse(),'bilateral activity follows the legs outside kickflip');
  await click('Regular');
  await click('Reset inputs');
  await click('Solve');
  assert.ok(!await activation.isChecked() && await activity.isHidden());
  {
    const drive=page.getByLabel('Drive effort'), impulse=page.locator('#launch-impulse');
    const effort=Number(await drive.inputValue())+8;
    const before=await impulse.innerText();
    await drive.fill(String(effort));
    assert.equal(await impulse.innerText(),before,'a pending effort does not change measured impulse');
    await click('Solve');
    const high=parseFloat((await impulse.innerText()).split(': ')[1]);
    await click('Goofy');
    await click('Optimize launch');
    assert.ok(await solve.isDisabled() && await card('Roll away').isVisible());
    const text=await page.locator('#launch-status').innerText();
    const [,start,end]=text.match(/Estimated effort: ([\d.]+) J → ([\d.]+) J/) ?? [];
    assert.ok(+end<+start && Number(await drive.inputValue())<effort,text);
    const fitted=await impulse.innerText();
    assert.ok(parseFloat(fitted.split(': ')[1])<high,'less upward impulse than the overdriven jump');
    await click('Regular');
    assert.equal(await impulse.innerText(),fitted,'mirror the same solved launch');
    await click('Reset inputs');
    await click('Solve');
  }
  await editPhase('Roll-away');
  {
    const rise=page.getByRole('slider',{name:'Rise time'}), rolling=await startOf('Roll away');
    assert.equal(await time(),rolling);
    const duration=await finishTime(), before=await phaseWork('Roll away');
    await seek(rolling+150);
    const pressure=await checkForces();
    await rise.press('Home');
    assert.equal(await finishTime(),duration);
    assert.deepEqual(await phaseWork('Roll away'),before);
    assert.deepEqual(await checkForces(),pressure,'pending rise time must not change recorded forces');
    await click('Solve');
    assert.equal(await startOf('Roll away'),rolling);
    assert.equal(await finishTime(),rolling+Number(await rise.inputValue())+150);
    await seek(rolling+150);
    assert.ok((await checkForces())[0]>pressure[0],'a faster rise needs more push');
    assert.notDeepEqual(await phaseWork('Roll away'),before);
    await click('Reset inputs');
    await click('Solve');
    assert.equal(await finishTime(),duration);
  }
  await editPhase('Roll-in');
  {
    const placement=page.locator('#roll-in'), status=placement.locator('#stance-status');
    const optimize=placement.getByRole('button',{name:'Optimize stance',exact:true});
    assert.equal(await optimize.getAttribute('id'),'optimize-stance');
    const angle=placement.getByLabel('Left · angle');
    await angle.press('ArrowRight');
    const edited=await angle.inputValue();
    assert.ok(await solve.isEnabled());
    await optimize.click();
    await settled(120000);
    assert.ok(await optimize.isEnabled());
    assert.ok(await status.isVisible() && (await status.innerText()).trim());
    assert.ok(await solve.isDisabled(),'optimization applies the pending inputs');
    assert.equal(await angle.inputValue(),edited,'keep the manually chosen angle');
    assert.equal(await capacity.innerText(),'Within joint limits');
    assert.ok(await card('Roll away').isVisible());
    await editPhase('Roll-in');
    for (const [i,side] of ['Left','Right'].entries()) {
      const across=placement.getByLabel(`${side} · across`);
      const value=Number(await across.inputValue());
      assert.equal(await across.locator('..').locator('output').innerText(),`${value} mm`);
      const offset=value ? `${Math.abs(value)} mm ${value<0?'heel':'toe'} side` : 'centered';
      const end=i?'tail':'nose', length=Number(await placement.getByLabel(`${side} · ${end}`).inputValue());
      const estimate=await energy.locator('.estimate').nth(i).innerText();
      assert.ok(estimate.includes(`${length/10} cm toward ${end} · ${offset}`),estimate);
    }
    await click('Reset inputs');
    await click('Solve');
  }
  await click('Kickflip');
  await editPhase('Roll-in');
  assert.ok(!await page.isChecked('#preview'));
  // Read the browser-composited image, not a canvas flag or a renderer draw count.
  async function pixels(pin) {
    const png = await stage.screenshot();
    return page.evaluate(async ({src,pin}) => {
      const img = new Image(); img.src = `data:image/png;base64,${src}`; await img.decode();
      const ctx = new OffscreenCanvas(img.width,img.height).getContext('2d');
      ctx.drawImage(img,0,0);
      const top=Math.floor(img.height*.2);
      const {data} = ctx.getImageData(0,top,img.width,img.height*.6);
      let grip = 0, left = 0, right = 0, leftX = 0, leftY = 0, nearest = Infinity;
      for (let i = 0; i < data.length; i += 4) {
        const r = data[i], g = data[i+1], b = data[i+2];
        if (r < 75 && g < 75 && b < 95) grip++;
        // The soles use unlit materials; exclude shaded deck graphics.
        if (r>240 && Math.abs(r-g-5)<4 && b<18) {
          left++;
          const x=(i/4)%img.width, y=top+Math.floor(i/4/img.width);
          leftX+=x;
          leftY+=y;
          if (pin) nearest=Math.min(nearest,(pin.x-x)**2+(pin.y-y)**2);
        }
        if (Math.abs(r-177)<12 && Math.abs(g-r-15)<5 && Math.abs(b-g-1)<4) right++;
      }
      return {grip,left,right,leftX:leftX/left,leftY:leftY/left,nearest:Math.sqrt(nearest)};
    },{src:png.toString('base64'),pin});
  }
  const visible = await pixels();
  assert.ok(visible.grip > 5000 && visible.left > 800 && visible.right > 800, `Missing deck or shoes: ${JSON.stringify(visible)}`);
  await page.click('#feet');
  const hidden = await pixels();
  assert.ok(hidden.grip > visible.grip && hidden.left < visible.left/2 && hidden.right < visible.right/2, 'Contact toggle did not change board pixels');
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
  await click('Goofy');
  assert.deepEqual(await liveForce(),[support[1],support[0],support[2]]);
  assert.deepEqual(await phaseWork('Takeoff'),[takeoff[1],takeoff[0],takeoff[2]]);
  assert.match(await page.locator('.estimate').last().innerText(),/^R.*nose/s);
  await stage.screenshot({path:'.playwright/goofy-setup.png'});
  await click('Regular');
  await click('Legs');
  await click('Side');
  const wheelSupport=page.locator('#support');
  const impactLoads=()=>page.locator('#nose-load, #tail-load').allTextContents();
  const truckValue=id=>page.locator(id).innerText().then(parseFloat);
  async function checkRide(name) {
    const landing=await phase('Landing');
    assert.match(await wheelSupport.innerText(),/^\d+ mm inside wheel support$/,name);
    const rolling=await phase('Roll away'), end=await finishTime();
    assert.ok(landing<rolling && rolling<end,`${name}: landing, absorption, rollout`);
    const [,distance,speed]=(await description.innerText()).match(/([\d.]+) m from landing · exit speed ([\d.]+) m\/s/);
    assert.ok(+distance>1 && +speed>0,`${name}: moving forward`);
    assert.ok(await page.locator('#bite').isHidden());
    await seek(end);
    assert.equal(await page.locator('#sequence .active span').innerText(),'Roll away');
    assert.match(await wheelSupport.innerText(),/^\d+ mm inside wheel support$/,name);
    assert.ok((await impactLoads()).every(s=>parseFloat(s)>0) && await truckValue('#wheel-gap')>0,
      `${name}: both trucks loaded without wheel bite`);
    const [left,right]=await checkForces();
    assert.ok(left>0 && right>0 && Math.abs(left+right-40*9.81)<=1,`${name}: riding on both feet`);
    assert.equal(await liveWork(),(await phaseWork('Run total'))[2],`${name}: account for all work through rollout`);
    return landing;
  }
  for (const [name,kind,roll,yaw] of [['Ollie','4 decks',0,0],['Hippie jump','Rod',0,0],['Heelflip','3 decks',360,0],
    ['FS pop shove-it','3 decks',0,180],['BS pop shove-it','3 decks',0,-180],['Kickflip','3 decks',-360,0]]) {
    await click(name);
    const strokes=roll ? ['Pop','Flicking','Catching'] : yaw ? ['Scoop','Catching'] :
      kind==='Rod' ? ['Jump'] : ['Pop','Sliding','Catching'];
    const labels=['Roll-in',...strokes,'Landing','Roll-away'];
    const choices=phases.getByRole('button');
    assert.equal(await choices.count(),labels.length,name);
    for (const [i,label] of labels.entries()) {
      assert.ok(await choices.nth(i).and(phases.getByRole('button',{name:label,exact:true})).isVisible(),`${name}: ${label}`);
    }
    assert.equal(await capacity.innerText(),'Within joint limits',name);
    const clearance=await pass.innerText();
    assert.ok(clearance.startsWith(`${kind} · `) && / · \d+ mm clear$/.test(clearance),`${name}: ${clearance}`);
    assert.ok(!await page.isChecked('#preview'));
    const metrics=page.locator('#response strong');
    assert.equal(await metrics.first().innerText(),kind==='Rod'?'Rolling':'Wheel contact',name);
    const turns=async()=>(await metrics.allTextContents()).slice(1,4).map(parseFloat);
    const [bank,pitch,turn]=await turns();
    // The response rounds each component to the nearest degree.
    assert.ok(Math.hypot(bank-roll,pitch,turn-yaw)<16 && (!roll || Math.abs(bank-roll)<=8) &&
      (!yaw || Math.abs(turn-yaw)<=8),`${name}: ${bank}° roll, ${pitch}° pitch, ${turn}° yaw`);
    const landing=await checkRide(name);
    const at=await crossing();
    assert.ok(at>await startOf(kind==='Rod'?'Lift off':'Pop') && at<landing,`${name}: obstacle before touchdown`);
    assert.ok(await wheelSupport.isHidden());
    const knees=page.locator('#joints tr').filter({hasText:'Knee flexion'}).locator('td');
    const angles=await knees.allTextContents();
    const effort=page.locator('#joints tr').filter({hasText:/Point \/ lift|Invert \/ evert|Toe in \/ out/}).locator('td');
    const fractions=await effort.allTextContents();
    assert.ok(fractions.length===6 && fractions.every(x=>/^-?\d+$/.test(x)));
    const motors=await motorValues();
    assert.equal(motors.length,2);
    for (const [hip,knee,ankle,release] of motors) {
      assert.ok([hip,knee,ankle].every(value=>Number(value)>0),`${name}: active hip, knee and ankle drive`);
      assert.match(release,/^(\d+(\.5)? ms|Loaded)$/,name);
    }
    await click('Goofy');
    assert.equal(await time(),at);
    assert.deepEqual(await turns(),[-bank||0,pitch,-turn||0],`${name}: mirror the rotation axes`);
    assert.deepEqual(await knees.allTextContents(),angles.reverse(),`${name} mirrors the solved knee angles`);
    assert.deepEqual(await motorValues(),motors.reverse(),`${name}: mirror launch peaks and release times`);
    assert.deepEqual(await effort.allTextContents(),[1,0,3,2,5,4].map(i=>fractions[i]),
      `${name} swaps ankle efforts without reversing their anatomical signs`);
    assert.equal(await pass.innerText(),clearance);
    assert.equal(await checkRide(`${name} Goofy`),landing);
    await click('Regular');
    await click('Restart');
    assert.equal(await crossing(),at);
    const joints=page.locator('#joints');
    assert.match(await joints.innerText(),/Knee flexion.*°/);
    assert.equal(await page.locator('.skeleton .knee:visible').count(),2);
    if (name==='Ollie' || name==='Hippie jump') await stage.screenshot({path:`.playwright/crossing-${kind[0]}.png`});
    if (name==='Ollie') {
      await stage.screenshot({path:'.playwright/high-ollie-side.png'});
      await click('Top');
      for (const joint of ['hip','knee','ankle']) assert.equal(await page.locator(`.skeleton .${joint}:visible`).count(),2);
      await stage.screenshot({path:'.playwright/high-ollie-top.png'});
      await click('Side');
    }
  }
  await page.click('#feet');
  await phase('Landing');
  assert.ok(!(await page.locator('#joints').innerText()).includes('NaN'));
  await page.click('#feet');
  await click('3D');
  await click('Feet');
  await click('Restart');
  assert.ok(await pass.isVisible());
  const arrows=page.locator('#pushes .shaft:visible');
  const cursor=()=>page.locator('#cursor').evaluate(path=>path.getCTM().e);
  async function plottedWidth(start,duration) {
    await page.fill('#time',String(start));
    const left=await cursor();
    await page.fill('#time',String(start+duration));
    return await cursor()-left;
  }
  const vertical=()=>arrows.evaluateAll(paths=>paths.map(path=>path.getScreenCTM().b));
  const up=await vertical();
  assert.ok(up.length===2 && up.every(y=>y<-.45),'both reactions should rise from the grip');
  await click('Board reaction directions');
  assert.equal(await arrows.count(),0);
  await click('Board reaction directions');
  const checkTopReactions=async ()=>{
    assert.equal(await page.locator('#pushes .axial path:visible').count(),0,'no downward reactions');
    assert.equal(await page.locator('#pushes > g:has(.shaft:visible, .axial circle:last-child:visible)').count(),2);
  };
  await click('Top');
  await checkTopReactions();
  const popTime=await phase('Pop');
  const flickCard=card('Flick');
  const onset=await startOf('Flick');
  await seek(onset);
  assert.equal(await liveWork(),takeoff[2],'flick begins at the end of takeoff');
  const strike=await phase('Strike');
  const peakTime=await phase('Flick');
  const [flightStart,flightEnd]=await interval('Flight');
  assert.ok(popTime<=strike && strike<flightStart && onset<=peakTime && peakTime<flightStart,
    'inspect strike and peak guide pressure before free flight');
  const [guideForce]=await checkForces();
  assert.ok(guideForce>0 && (await flickCard.innerText()).includes(`${guideForce} N down at peak (${peakTime} ms)`));
  const pin=await page.locator('#pushes > g').filter({has:page.getByText(/^L /)}).locator('.pin:visible').boundingBox();
  const bounds=await stage.boundingBox();
  const toe={x:pin.x+pin.width/2-bounds.x,y:pin.y+pin.height/2-bounds.y};
  const flick=await pixels(toe);
  // Compare both projected coordinates with the actual yellow sole, not
  // a prescribed sweep or the leftmost point of a rotated shoe.
  assert.ok(flick.nearest<12 && Math.hypot(toe.x-flick.leftX,toe.y-flick.leftY)>20 && flick.right>800,
    'the guide pressure pin should be on the shoe, away from midsole');
  await click('3D');
  await stage.screenshot({path:'.playwright/slide.png'});
  const flightTime=Math.round((2*flightStart+flightEnd)/3);
  const laterFlight=Math.round((flightStart+2*flightEnd)/3);
  await page.fill('#time',String(flightTime));
  const flightShoes=await pixels();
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
    assert.equal(Number(time)>await startOf('Landing'),i>=2,'separate takeoff and landing peaks');
  }
  await phase('Flick');
  await stage.screenshot({path:'.playwright/kick-knee.png'});
  await click('Top');
  await stage.screenshot({path:'.playwright/kick-open.png'});
  await click('Side');
  await seek(laterFlight);
  await stage.screenshot({path:'.playwright/kick-through.png'});
  await page.fill('#time',String(flightTime));
  const bodyBox=await rider.boundingBox(), boardBox=await board.boundingBox();
  assert.ok(bodyBox.y<boardBox.y,'rider COM above the deck in side view');
  const airStats=await stats.innerText();
  const riderL=await page.locator('#rider-plot .axes').innerText();
  await click('Centers of mass');
  assert.equal(await page.locator('#rider-overlay :is(.rider-dot,.board-dot,.trajectory,.plumb,.upper,.ground-dot,.board-l,.horizontal):visible').count(),0);
  assert.equal(await page.locator('.skeleton .knee:visible').count(),2);
  const position=await page.locator('#com-position').innerText();
  await seek(laterFlight);
  assert.notEqual(await page.locator('#com-position').innerText(),position,'COM readout stays live with markers off');
  await click('Centers of mass');
  assert.ok(await rider.isVisible() && await board.isVisible());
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
  assert.ok(Math.abs((await rider.boundingBox()).y-(await board.boundingBox()).y)<boardBox.y-bodyBox.y,
    'plan view removes COM height');
  async function checkMomentum(id,threshold) {
    const axes=await page.locator(`#${id}-plot .axes b`).allTextContents();
    const values=axes.map((s,i)=>{
      assert.ok(s.startsWith('XYZ'[i]+' '),s);
      return Number(s.slice(2));
    });
    const magnitude=Math.hypot(...values);
    assert.ok(Number.isFinite(magnitude) && values.length===3);
    const marker=page.locator(`#rider-overlay .${id}-l`);
    // Three components rounded to two decimals can shift the norm by up to .009.
    if (Math.abs(magnitude-threshold)>.009) assert.equal(await marker.isVisible(),magnitude>=threshold,`${id}: momentum visibility`);
    return marker.getAttribute('d');
  }
  const flipping=await checkMomentum('board',.125);
  assert.ok(await page.locator('#rider-overlay .board-l').isVisible());
  await phase('Strike');
  assert.notEqual(await checkMomentum('board',.125),flipping,'board vector responds to the changing spin');
  await page.fill('#time','0');
  assert.equal(await page.locator('#rider-overlay :is(.rider-l,.board-l):visible').count(),0,
    'hide small momentum without hiding the centers');
  assert.ok(await rider.isVisible() && await board.isVisible());
  await page.fill('#time',String(flightTime));
  assert.ok(await page.locator('#rider-overlay .board-l').isVisible());
  await checkMomentum('rider',1);
  assert.equal(await checkMomentum('board',.125),flipping,'restore the same vector after seeking');
  await phase('Jump');
  await checkMomentum('rider',1);
  await page.fill('#time',String(flightTime));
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
    await click('Centers of mass');
    assert.ok(await rider.isHidden() && await board.isHidden() && await stats.isVisible());
    await stage.screenshot({path:'.playwright/skater-clean.png'});
    await click('Goofy');
    assert.equal(await page.inputValue('#time'),String(flightTime));
    assert.ok(await rider.isHidden());
    await stage.screenshot({path:'.playwright/goofy-skater.png'});
    await click('Regular');
    await click('Centers of mass');
    const posed=await pixels();
    assert.ok(posed.grip>1200,`expected a textured skater above the deck, got ${posed.grip} dark pixels`);
    const pants=page.getByRole('switch',{name:'Safety pants'});
    await click('Model notes');
    assert.ok(await pants.isChecked());
    await pants.uncheck();
    await page.keyboard.press('Escape');
    const original=await stage.screenshot();
    await click('Model notes');
    await pants.check();
    await page.locator('dialog').screenshot({path:'.playwright/model-notes.png'});
    await page.keyboard.press('Escape');
    const covered=await stage.screenshot();
    assert.ok(!original.equals(covered),'safety pants must update the paused skater');
    assert.equal(await page.inputValue('#time'),String(flightTime));
    await click('Side');
    await page.fill('#time','0');
    await stage.screenshot({path:'.playwright/skater-drive.png'});
    const box=await page.locator('canvas').boundingBox();
    const cx=box.x+box.width/2, cy=box.y+box.height/2;
    await page.mouse.move(cx,cy);
    await page.mouse.down();
    await page.mouse.move(cx-190,cy-7);
    await page.mouse.up();
    await stage.screenshot({path:'.playwright/skater-approach.png'});
    await click('Side');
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
    const canvas=page.locator('canvas'), originalCanvas=await canvas.elementHandle();
    const kickPose=await pixels();
    await click('Ollie');
    await crossing();
    await stage.screenshot({path:'.playwright/skater-ollie.png'});
    const ollieTime=await phase('Landing');
    await stage.screenshot({path:'.playwright/ollie-ankle.png'});
    // The blend can finish before Playwright gets its next turn. Sample
    // the selected trick in the same frame as each transition boundary.
    const presentation=await canvas.evaluateHandle(node=>{
      const frames=[];
      const observer=new MutationObserver(()=>{
        const blending=node.hasAttribute('data-transition');
        frames.push([blending,document.querySelector('#tricks [aria-pressed=true]').textContent]);
        if (!blending) observer.disconnect();
      });
      observer.observe(node,{attributes:true,attributeFilter:['data-transition']});
      return frames;
    });
    await click('Kickflip');
    assert.equal(await page.inputValue('#time'),String(flightTime));
    const transitioning=page.locator('canvas[data-transition]');
    await transitioning.waitFor({state:'detached'});
    assert.deepEqual(await presentation.jsonValue(),[[true,'Ollie'],[false,'Kickflip']]);
    await presentation.dispose();
    assert.equal(await selectedTrick.innerText(),'Kickflip');
    assert.deepEqual(await pixels(),kickPose,'return to the same kickflip pose, camera and cloth');
    await click('Ollie');
    assert.equal(await time(),ollieTime);
    await page.fill('#time','220');
    await transitioning.waitFor({state:'detached'});
    assert.equal(await page.inputValue('#time'),'220','scrubbing interrupts the blend');
    assert.equal(await selectedTrick.innerText(),'Ollie');
    await click('Kickflip');
    await transitioning.waitFor({state:'detached'});
    assert.equal(await display.innerText(),'Skater');
    assert.equal(await originalCanvas.evaluate(node=>node===document.querySelector('canvas')),true);
    assert.equal(modelRequests,1,'trick changes must reuse the PMX');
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
  assert.deepEqual(await pixels(),flightShoes,'restore both shoes after switching displays');
  // Plan view keeps both colors visible even when a sole is edge-on in 3D.
  await click('Top');
  const clear=await pixels();
  assert.ok(clear.left>800 && clear.right>800,'both shoes stay visible as the deck flips');
  await click('3D');
  async function inspectCatch(flip,goofy=false) {
    const at=await phase('Catch'), start=await startOf('Catch');
    const detail=await card('Catch').locator('p').innerText();
    const [,role,first]=detail.match(/^(Front|Back) \((left|right)\) foot /);
    assert.equal(first,(role==='Front')!==goofy?'left':'right',detail);
    const i=first==='left'?0:1;
    const forces=await checkForces();
    assert.ok(forces[i]!==0,`inspect the braking foot: ${detail}`);
    if (flip) {
      const [,lead,second,delay,follow]=detail.match(/brakes for ([\d.]+) ms\. (left|right) foot follows (\d+) ms later for ([\d.]+) ms\./);
      const width=Number(lead), lag=Number(delay), duration=Number(follow);
      assert.notEqual(first,second);
      assert.ok(width>0 && duration>0);
      if (lag>1) {
        await seek(start+Math.min(width,lag)/2);
        const single=await checkForces();
        assert.ok(single[i]!==0 && single[1-i]===0,detail);
        assert.equal(await forceLabels.count(),1);
      }
      // Probe both pressure intervals, not an assumed overlap or catch order.
      for (const [side,t] of [[i,start+width/2],[1-i,start+lag+duration/2]]) {
        await seek(t);
        assert.notEqual((await checkForces())[side],0,detail);
      }
      if (lag+1<width) {
        await seek(start+lag+1);
        assert.ok((await checkForces()).every(n=>n!==0),`both feet braking: ${detail}`);
      }
      await seek(at);
    }
    return forces;
  }
  const catching=await inspectCatch(true);
  await stage.screenshot({path:'.playwright/catch.png'});
  await click('Goofy');
  assert.deepEqual(await inspectCatch(true,true),catching.reverse());
  await click('Regular');
  await click('Heelflip');
  await click('Top');
  await page.fill('#time','0');
  await stage.screenshot({path:'.playwright/heel-setup.png'});
  await click('3D');
  await phase('Strike');
  await stage.screenshot({path:'.playwright/heel.png'});
  await energy.screenshot({path:'.playwright/flick-work.png'});
  async function plotScale(name) {
    const [start,end]=await interval(name);
    return await plottedWidth(start,end-start)/(end-start);
  }
  const flickScale=await plotScale('Flick'), popScale=await plotScale('Pop');
  assert.ok(flickScale>2*await plotScale('Landing') && popScale>2*await plotScale('Jump') &&
    Math.abs(flickScale-popScale)<.001,'pop and flick share a finer time scale than jump and landing');
  const [heelStart,heelEnd]=await interval('Flight');
  await seek((heelStart+heelEnd)/2);
  assert.equal(await forceLabels.count(),0);
  await stage.screenshot({path:'.playwright/heel-flight.png'});
  await inspectCatch(true);
  await editPhase('Catching');
  await adjust(page.getByRole('slider',{name:'Catch scale'}),'Home');
  assert.equal(await page.locator('#sequence').getByText('Catch',{exact:true}).count(),0);
  assert.equal(await energy.getByRole('rowheader',{name:'Catch'}).count(),0,'no catch work for a missed catch');
  await click('Ollie');
  await editPhase('Catching');
  assert.ok(await page.getByRole('slider',{name:'Return scale'}).isVisible());
  await editPhase('Sliding');
  assert.ok(await page.getByRole('slider',{name:'Guide scale'}).isVisible());
  assert.ok(await page.getByRole('slider',{name:'Flick scale'}).isHidden());
  await page.fill('#time','0');
  const [frontLoad,rearLoad]=await checkForces();
  assert.ok(frontLoad>0 && rearLoad>0 && Math.abs(frontLoad+rearLoad-40*9.81)<=1,'ollie starts supported');
  await stage.screenshot({path:'.playwright/ollie-support.png'});
  await phase('Strike');
  await stage.screenshot({path:'.playwright/ollie-drag.png'});
  await phase('Jump');
  const drive=await checkForces(), jumpX=await cursor();
  assert.ok(drive[0]+drive[1]>frontLoad+rearLoad,'push against the board during the jump');
  const transferTime=await phase('Transfer');
  const atTransfer=await checkForces(), transferX=await cursor();
  assert.notDeepEqual(atTransfer,drive,'the live pressures respond to the transfer seek');
  const [transferStart,transferEnd]=await interval('Transfer');
  assert.ok(transferStart<=transferTime && transferTime<=transferEnd);
  assert.equal(await energy.locator('#handoff').innerText(),`${transferEnd-transferStart} ms transfer`);
  await energy.screenshot({path:'.playwright/drive.png'});
  await phase('Pop');
  assert.ok((await checkForces())[1]>0,'popping foot loads the tail');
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
  const costs=await energy.locator('#work-table tbody tr:not(.part) td:last-child').allTextContents();
  assert.ok(Math.abs(costs.reduce((sum,s)=>sum+parseFloat(s),0)-totals[2])<.051*(costs.length+1),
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
  const transferScale=(await scrub(transferEnd)-await scrub(transferStart))/(transferEnd-transferStart);
  const absorptionWidth=await scrub(impactTime+100)-impactX;
  assert.ok(rollingWidth>0 && rollingWidth<driveWidth/2,'steady pressure compresses only on the plot');
  assert.ok(transferScale>driveWidth/100 && transferScale>absorptionWidth/100,'transfer gets more space per ms than jump or landing');
  assert.equal(await scrub(transferTime),transferX,'reverse seek restores the transfer cursor');
  assert.deepEqual(await checkForces(),atTransfer,'reverse seek restores force without replaying');
  await click('Top');
  await crossing();
  const offset=/Centered under COM|\d+ mm (toe|heel) side of COM/;
  assert.match(await description.innerText(),offset);
  await stage.screenshot({path:'.playwright/ollie-top.png'});
  await click('Side');
  // Inspect the contacts this solve actually produced, including extra
  // pressure pulses. No particular pitch minimum or recovery is required.
  for (const button of await page.locator('#sequence button').all()) {
    const label=await button.locator('span').innerText();
    if (!/^(Level|Bone|Back drag|Left pressure|Right pressure)$/.test(label)) continue;
    await button.click();
    assert.ok(await time()>=parseInt(await button.locator('time').innerText()) && await time()<=impactTime);
    if (label==='Level') assert.match(await description.innerText(),/0° nose/);
    if (label.endsWith('pressure')) {
      const [,peak]=(await button.innerText()).match(/(-?\d+) N down at peak/);
      assert.equal((await checkForces())[label.startsWith('Left')?0:1],Number(peak));
    }
    if (label==='Back drag') await checkForces();
  }
  await phase('Landing');
  const trucks=(await description.innerText()).match(/Nose (\d+) ms · Tail (\d+) ms/);
  const straightTravel=await page.locator('#side-travel').innerText();
  const rolling=await startOf('Roll away');
  for (const [i,t] of trucks.slice(1).entries()) {
    assert.ok(+t>=impactTime && +t<=rolling,'truck loads during landing');
    await seek(+t);
    assert.ok(parseFloat((await impactLoads())[i])>0,'truck carries load at its reported contact');
  }
  await phase('Landing');
  assert.match(await description.innerText(),offset);
  await stage.screenshot({path:'.playwright/ollie-touch.png'});
  await click('Legs');
  await page.click('#feet');
  await editPhase('Landing');
  assert.equal(await display.innerText(),'Feet');
  assert.equal(await page.locator('#feet').getAttribute('aria-pressed'),'true');
  assert.match(await page.locator('#phase-cue').innerText(),/intended stance/);
  const aim=page.getByRole('slider',{name:'Right · tail'});
  const rearLanding=async()=>Number((await description.innerText()).match(/R: (\d+) mm toward tail/)[1]);
  const beforeReach=await rearLanding();
  await adjust(aim,'ArrowLeft');
  assert.ok(await rearLanding()<beforeReach,'shortening the intended stance pulls the rear plant inward');
  await adjust(aim,'ArrowRight');
  assert.equal(await rearLanding(),beforeReach,'restoring reach restores the landing');
  await click('Top');
  await click('FS pop shove-it');
  await editPhase('Scoop');
  assert.equal(await page.locator('#sequence .active span').innerText(),'Shove');
  assert.ok(await page.getByRole('slider',{name:'Shove scale'}).isVisible());
  assert.ok(await page.getByRole('slider',{name:'Guide scale'}).isVisible());
  await phase('Pop');
  await checkForces();
  async function scoop() {
    await phase('Shove');
    await checkForces();
    const detail=await card('Shove').innerText();
    const shafts=await vertical();
    assert.equal(shafts.length,2,'both scoop reactions are visible in plan view');
    for (const [i,side] of ['left','right'].entries()) {
      const [,direction]=detail.match(new RegExp(`${side} toward the (toe|heel) side`));
      assert.equal(Math.sign(shafts[i]),direction==='toe'?1:-1,`${side}: reaction opposes the displayed deck push`);
    }
    return shafts;
  }
  const [fsGuide,fsRear]=await scoop();
  await stage.screenshot({path:'.playwright/scoop.png'});
  if (await card('Level').count()) {
    await phase('Level');
    assert.match(await description.innerText(),/0° pitch/);
    await stage.screenshot({path:'.playwright/shove-level.png'});
  }
  await inspectCatch(false);
  assert.match(await description.innerText(),/^-?\d+° yaw · -?\d+° pitch/);
  await stage.screenshot({path:'.playwright/shove-catch.png'});
  const frontLanding=async()=>Number((await card('Landing').innerText()).match(/L: (\d+) mm toward tail/)[1]);
  const originalGrip=await frontLanding();
  await phase('Landing');
  assert.match(await description.innerText(),offset);
  await editPhase('Landing');
  // The readout rounds the fitted grip to 1 mm. Arrow keys start from
  // the nearest slider step, and an edit overrides the fit exactly.
  async function initialGrip(slider,reported) {
    const value=Number(await slider.inputValue());
    const step=Number(await slider.getAttribute('step'));
    assert.ok(Math.abs(value-reported)<=step/2,'slider should start at the nearest step to the fitted grip');
    return {value,step};
  }
  const catchSlider=page.getByRole('slider',{name:'Left · tail'});
  const frontGrip=await initialGrip(catchSlider,originalGrip);
  await catchSlider.press('ArrowLeft');
  await adjust(catchSlider,'ArrowLeft');
  const editedGrip=Number(await catchSlider.inputValue());
  assert.equal(editedGrip,frontGrip.value-2*frontGrip.step);
  await inspectCatch(false);
  assert.equal(await frontLanding(),editedGrip);
  await phase('Landing');
  assert.ok((await description.innerText()).includes(`L: ${editedGrip} mm toward tail`));
  await click('BS pop shove-it');
  const [bsGuide,bsRear]=await scoop();
  assert.ok(fsRear*bsRear<0 && fsGuide*bsGuide<0 && fsGuide*fsRear<0,'both reactions reverse the turning couple');
  await phase('Landing');
  assert.match(await description.innerText(),offset);
  await click('Kickflip');
  await editPhase('Roll-in');
  const landingSlider=page.getByRole('slider',{name:'Right · tail'});
  const takeoffTail=await landingSlider.inputValue();
  await page.screenshot({path:'.playwright/placement.png',fullPage:true});
  await editPhase('Landing');
  assert.equal(await time(),await startOf('Landing'));
  const rearGrip=await initialGrip(landingSlider,await rearLanding());
  await seek(0);
  assert.equal(await landingSlider.inputValue(),String(rearGrip.value),'scrubbing does not switch editors');
  assert.equal(await energy.locator('#position-label').innerText(),'Takeoff positions');
  async function brakingLoads() {
    const t=await startOf('Landing'), rolling=await startOf('Roll away');
    await seek((t+rolling)/2);
    const loads=await impactLoads();
    await phase('Landing');
    return loads;
  }
  const originalLoads=await brakingLoads();
  const direction=rearGrip.value===Number(await landingSlider.getAttribute('max'))?-1:1;
  await landingSlider.press(direction>0?'ArrowRight':'ArrowLeft');
  assert.deepEqual(await brakingLoads(),originalLoads,'landing edits leave the displayed run intact');
  await page.locator('aside').screenshot({path:'.playwright/pending-landing.png'});
  await click('Solve');
  assert.equal(await page.locator('#sequence .active span').innerText(),'Landing');
  assert.notDeepEqual(await brakingLoads(),originalLoads,'the new rear grip should change the landing loads');
  const reported=await rearLanding();
  assert.equal(reported,rearGrip.value+direction*rearGrip.step);
  assert.equal(reported,Number(await landingSlider.inputValue()));
  assert.ok((await energy.locator('#estimates').innerText()).includes(`${reported/10} cm toward tail`));
  await editPhase('Roll-in');
  assert.equal(await landingSlider.inputValue(),takeoffTail,'landing edits leave the takeoff setup alone');
  const response = () => page.locator('#response').innerText();
  const reference = await response();
  await adjust(page.getByRole('slider',{name:'Right · tail'}),'Home');
  assert.notEqual(await response(),reference,'pop contact must change the computed response');
  await click('Reset inputs');
  await page.uncheck('#air');
  await click('Solve');
  assert.match(await response(),/0\.00 N/);
  await page.check('#air');
  await adjust(page.getByRole('slider',{name:'Crosswind'}),'End');
  assert.notEqual(await response(),reference,'relative wind must affect the board');
  await click('Reset inputs');
  await editPhase('Pop');
  await adjust(page.getByRole('slider',{name:'Pop scale'}),'Home');
  assert.match(await response(),/No launch/);
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await click('Reset inputs');
  await click('Solve');
  await click('Hippie jump');
  await editPhase('Landing');
  await adjust(page.getByRole('slider',{name:'Left · across'}),'Home');
  const spring=page.getByRole('slider',{name:'Bushing stiffness'});
  const stock=await spring.inputValue();
  await adjust(spring,'Home');
  assert.ok(await page.locator('#bite').isVisible(),'off-center landing on very soft trucks should bite');
  assert.equal(await page.inputValue('#time'),await page.locator('#time').getAttribute('max'));
  assert.equal(await page.locator('#sequence').getByText('Roll away').count(),0);
  await click('Reset inputs');
  const fitView=existsSync('.skater/祀.pmx') ? 'Skater' : 'Legs';
  await click(fitView);
  const beforeFit=await page.locator('#com-position').innerText();
  await click('Find softest landing setup');
  await page.waitForSelector('#fit-status:text(\"Softest tested\")');
  await settled();
  assert.ok(await solve.isDisabled(),'a successful fit applies the pending inputs without a second click');
  assert.ok(Number(await spring.inputValue())<Number(stock),'a level landing should allow softer trucks than the same-rail landing');
  assert.ok(await page.locator('#bite').isHidden());
  assert.equal(await display.innerText(),fitView);
  assert.notEqual(await page.locator('#com-position').innerText(),beforeFit,'the rider updates to the fitted landing');
  await stage.screenshot({path:'.playwright/fitted-landing.png'});
  await click('Feet');
  const tightest=await page.inputValue('#time');
  await click('Restart');
  await page.click('#clearance');
  assert.equal(await page.inputValue('#time'),tightest);
  assert.ok(parseFloat(await page.locator('#wheel-gap').innerText())>=1);
  await page.click('#stock');
  await click('Solve');
  await click('Ollie');
  await editPhase('Roll-in');
  const approachLean=page.getByRole('slider',{name:'Approach lean'});
  await adjust(approachLean,'End');
  await page.fill('#time','100');
  assert.ok(await truckValue('#nose-steer')*await truckValue('#tail-steer')<0,'trucks steer oppositely');
  await player.screenshot({path:'.playwright/carve.png'});
  // Maximum lean tests steering, not the ability to ride out a miss.
  if (!await capacity.isDisabled()) {
    assert.match(await capacity.innerText(),/^Stopped · (left|right) (ankle|knee) (speed|torque)/);
    assert.equal(await card('Roll away').count(),0);
    await page.check('#preview');
    await settled();
    assert.match(await capacity.innerText(),/^Requested only/);
  }
  await crossing();
  assert.match(await description.innerText(),offset);
  const crossingTravel=await truckValue('#side-travel');
  assert.ok(crossingTravel>0,'carve moves the board off the original travel line');
  await phase(await card('Landing').count() ? 'Landing' : 'Wheel contact');
  assert.ok(await truckValue('#side-travel')>crossingTravel,'steering carries through flight to wheel contact');
  await page.uncheck('#preview');
  await settled();
  // A gentle carve must actually land and roll away without preview.
  await approachLean.fill('6');
  await click('Solve');
  assert.equal(await capacity.innerText(),'Within joint limits');
  await phase('Landing');
  assert.match(await description.innerText(),offset);
  assert.notEqual(await page.locator('#side-travel').innerText(),straightTravel,'lean changes lateral travel into wheel contact');
  assert.ok(await card('Roll away').isVisible());
  await page.screenshot({path:'.playwright/steering.png',fullPage:true});
  await click('Reset inputs');
  await click('Solve');
  await click('Hippie jump');
  await phase('Clear');
  const clearX=await cursor();
  await phase('Landing');
  const clearWidth=await cursor()-clearX;
  await page.fill('#time',String(Number(await page.inputValue('#time'))-40));
  await stage.screenshot({path:'.playwright/hippie-approach.png'});
  const off=await startOf('Lift off');
  assert.ok(clearWidth>0 && clearWidth<await plottedWidth(off-20,20),'compress the unloaded part of the jump');
  assert.equal(await page.locator('#handoff').isVisible(),false);
  await click('BS pop shove-it');
  const popAt=await phase('Pop');
  const popForces=await checkForces();
  assert.ok(popForces[1]>0);
  const yaw=page.locator('#response strong').nth(3);
  const turn=parseFloat(await yaw.innerText());
  await click('Goofy');
  assert.equal(await time(),popAt);
  assert.deepEqual(await checkForces(),popForces.reverse());
  assert.equal(parseFloat(await yaw.innerText()),-turn);
  assert.match(await page.locator('#run-info').textContent(),/BS pop shove-it\. Nose first/);
  await click('Regular');
  await click('Top');
  const driveDuration=await startOf('Transfer');
  for (const fraction of [0,.25,.5,.75,.9,.5]) {
    await seek(fraction*driveDuration);
    await checkTopReactions();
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
  assert.ok(riding.left>800 && riding.right>800,'both soles remain on the rolling deck');
  await page.screenshot({path:'.playwright/roll-away.png',fullPage:true});
  const readAngles=async t=>{
    await page.fill('#time',String(t));
    return arrows.evaluateAll(paths=>paths.map(path=>{
      const {a,b}=path.getScreenCTM();
      return Math.atan2(b,a)*180/Math.PI;
    }));
  };
  const end=Number(await page.inputValue('#time'));
  const ridingTime=Math.round((end+await startOf('Roll away'))/2);
  const first=await readAngles(ridingTime);
  const next=await readAngles(ridingTime+4);
  assert.ok(first.length===2 && first.every((angle,i)=>Math.abs(next[i]-angle)<3),'roll-away arrows should stay steady');
  assert.deepEqual(await readAngles(ridingTime),first,'seeking back should restore the same directions');
  await phase('Landing');
  assert.match(await page.locator('#sequence .active').innerText(),/Landing/);
  await page.locator('#time').press('ArrowLeft');
  assert.equal(await time(),await startOf('Landing')-1);
  await checkForces();
  const airborne=await pixels();
  assert.ok(airborne.left>800 && airborne.right>800,'both shoes remain visible just before touchdown');
  const [freeStart,freeEnd]=await interval('Flight');
  await seek((freeStart+freeEnd)/2);
  assert.equal(await forceLabels.count(),0,'no shoe forces during free flight');
  await click('Restart');
  assert.equal(await page.inputValue('#time'),'0');
  await page.setViewportSize({ width:390, height:844 });
  await page.screenshot({ path:'.playwright/mobile.png',fullPage:true });
  await editPhase('Roll-in');
  assert.ok(await page.locator('#optimize-stance').isVisible());
  assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),'Mobile foot controls fit the viewport');
  assert.ok(await energy.locator('#chart').isVisible() && await energy.locator('#work-table').isVisible());
  await click('Legs');
  await phase('Shove');
  await player.screenshot({path:'.playwright/rider-mobile.png'});
  assert.ok(await stats.isVisible() && await rider.isVisible());
  assert.equal(await page.locator('#support').isVisible(),false);
  await phase('Landing');
  assert.match(await page.locator('#support').innerText(),/mm inside wheel support/);
  await player.screenshot({path:'.playwright/rider-landing.png'});
  await click('Hippie jump');
  await adjust(page.getByRole('slider',{name:'Crosswind'}),'End');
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
