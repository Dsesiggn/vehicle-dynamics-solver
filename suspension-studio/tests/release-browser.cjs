// Run against a freshly started application server with playwright-core installed.
// Each scenario gets an isolated browser context, including cookies, storage and HTTP cache.
const {after, before, test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs/promises');
const path = require('node:path');
const {chromium} = require('playwright-core');

const origin = new URL(process.argv[2] || 'http://127.0.0.1:8769').origin;
const coverageDir = process.env.STUDIO_BROWSER_COVERAGE;
let browser;

before(async () => {
  browser = await chromium.launch({channel: process.env.STUDIO_BROWSER_CHANNEL});
  if (coverageDir) await fs.mkdir(coverageDir, {recursive: true});
});
after(async () => { await browser?.close(); });

function scenario(name, route, exercise) {
  test(name, async () => {
    const context = await browser.newContext();
    try {
      const page = await context.newPage();
      const errors = [];
      const result = [];
      async function collectCoverage() {
        const scripts = await page.coverage.stopJSCoverage();
        for (const script of scripts) {
          if (!script.url.startsWith(origin + '/suspension-studio/')) continue;
          const pathname = new URL(script.url).pathname;
          if (pathname.startsWith('/suspension-studio/src/') || pathname.endsWith('.html') ||
              pathname === '/suspension-studio/') result.push(script);
        }
      }
      async function reload() {
        if (coverageDir) {
          // Flush before Chromium destroys the old page's V8 execution context.
          await collectCoverage();
          await page.coverage.startJSCoverage({resetOnNavigation: false});
        }
        await page.reload();
      }
      page.on('pageerror', error => errors.push(error.message));
      page.on('response', response => {
        const resource = response.request().resourceType();
        if (response.status() >= 400 && ['document','script','stylesheet','fetch','xhr'].includes(resource)) {
          errors.push(`${response.status()} ${response.url()}`);
        }
      });
      if (coverageDir) await page.coverage.startJSCoverage({resetOnNavigation: false});
      try {
        await page.goto(origin + route);
        await exercise(page, reload);
        assert.deepEqual(errors, [], 'Page errors or failed application requests');
      } finally {
        if (coverageDir) {
          await collectCoverage();
          const file = path.join(coverageDir, encodeURIComponent(name) + '.json');
          await fs.writeFile(file, JSON.stringify({result}));
        }
      }
    } finally {
      await context.close();
    }
  });
}

async function calculate(page, endpoint, button) {
  const [response] = await Promise.all([
    page.waitForResponse(r => r.url() === origin + endpoint && r.request().method() === 'POST'),
    page.locator(button).click(),
  ]);
  assert.equal(response.status(), 200, endpoint);
  return response.json();
}

scenario('engineering reference and turn selection', '/', async page => {
  assert.equal(new URL(page.url()).pathname, '/suspension-studio/engineering.html');
  await page.locator('#load-reference').click();
  await calculate(page, '/api/v1/ackermann', '#calculate');
  await page.locator('#sample-slider:enabled').waitFor();
  const inside = Number.parseFloat(await page.locator('#inside-value').innerText());
  const outside = Number.parseFloat(await page.locator('#outside-value').innerText());
  assert.equal(inside, 30);
  // Independent ideal geometry for the labeled 1600 mm wheelbase / 1200 mm track fixture.
  const rad = Math.PI / 180;
  const expectedOutside = Math.atan(1 / (1 / Math.tan(inside * rad) + 1200 / 1600)) / rad;
  assert.ok(Math.abs(outside - expectedOutside) <= 0.0005, 'outside heading rounded to 0.001°');
  await page.locator('#ackermann-chart .main-svg').first().waitFor();
  await page.locator('#center-sample').click();
  assert.equal(Number.parseFloat(await page.locator('#outside-value').innerText()), 0);
});

scenario('editor import, preview and saved library', '/suspension-studio/', async (page, reload) => {
  await page.locator('html[data-studio-state="ready"]').waitFor();
  const scene = page.locator('#scene');
  const initialDrawing = await scene.evaluate(canvas => canvas.toDataURL());
  await page.locator('[data-view="front"]').click();
  await page.waitForFunction(image => document.querySelector('#scene').toDataURL() !== image, initialDrawing);
  await page.locator('#design-name').fill('Release audit fixture');
  await page.locator('#hardpoints-step').click();
  await page.locator('#open-hardpoint-import').click();
  const csv = [
    'Axle,Side,Hardpoint,X_mm,Y_mm,Z_mm,Coordinate_system,Frame',
    'front,left,UCA fore,127,-260,-264,SAE_J670_Z_DOWN,FRONT_AXLE',
    'rear,left,UCA fore,-1450,-279,-270,SAE_J670_Z_DOWN,FRONT_AXLE',
  ].join('\n');
  await page.locator('#hardpoint-spreadsheet').setInputFiles({
    name:'audit.csv', mimeType:'text/csv', buffer:Buffer.from(csv),
  });
  await page.locator('#apply-hardpoint-import').click();
  const foreX = page.locator('#hardpoint-rows [data-point="uca_front"][data-axis="0"]');
  assert.equal(Number(await foreX.inputValue()), 127);
  await page.locator('#rear-hardpoints-tab').click();
  assert.equal(Number(await foreX.inputValue()), -1450);
  await page.locator('#save').click();
  await reload();
  await page.locator('#existing-design').click();
  await page.locator('#saved-designs button').filter({hasText:'Release audit fixture'}).click();
  await page.locator('#hardpoints-step').click();
  await page.locator('#rear-hardpoints-tab').click();
  assert.equal(Number(await foreX.inputValue()), -1450, 'saved rear X in the common front-origin editor');
});

scenario('packaging envelopes, U-bar preview and heave interference', '/suspension-studio/', async page => {
  await page.locator('html[data-studio-state="ready"]').waitFor();
  await page.locator('#theme-toggle').click();
  assert.equal(await page.locator('html').getAttribute('data-theme'), 'dark');
  await page.locator('#tire-width').fill('180');
  assert.match(await page.locator('#tire-viewer-note').innerText(), /180 mm/);
  await page.locator('#arb-enabled').check();
  const points = {bend:[40,-210,-200], arm_tip:[-10,-210,-200], link_pickup:[-10,-210,-300]};
  for (const [key, xyz] of Object.entries(points)) {
    for (const [axis, value] of xyz.entries()) {
      await page.locator(`[data-arb-point="${key}"][data-axis="${axis}"]`).fill(String(value));
    }
  }
  assert.match(await page.locator('#arb-status').innerText(), /both drop links shown/i);
  // An oversized test box encloses the axle. Collision with it is a known positive control.
  for (const [axis, value] of [0,0,-200].entries()) {
    await page.locator(`[data-obstacle-kind="engine"][data-obstacle-field="center"][data-axis="${axis}"]`).fill(String(value));
  }
  for (const field of ['length','width','height']) {
    await page.locator(`[data-obstacle-kind="engine"][data-obstacle-field="${field}"]`).fill('2000');
  }
  await page.locator('[data-obstacle-visible="engine"]').check();
  await page.locator('#engine-legend').waitFor({state:'visible'});
  await page.locator('#kinematics-step').click();
  await page.locator('#legacy-motion summary').click();
  await page.locator('#heave-compression').fill('1');
  assert.ok(await page.locator('#legacy-motion').evaluate(panel => panel.open), 'editing clearance inputs keeps the active panel open');
  await page.locator('#heave-rebound').fill('1');
  await page.locator('#link-od').fill('20');
  await page.locator('#run-heave-check').click();
  const engineContact = page.locator('#heave-check-results [data-heave-seek]').filter({hasText:/engine/i}).first();
  const travel = Number(await engineContact.getAttribute('data-heave-seek'));
  await engineContact.click();
  assert.ok(Number.isFinite(travel) && travel >= -1 && travel <= 1);
  assert.ok(Math.abs(Number(await page.locator('#heave-position').inputValue()) - travel) <= 0.1);
});

scenario('heave sweep, bump-steer plot and CSV', '/suspension-studio/', async page => {
  await page.locator('html[data-studio-state="ready"]').waitFor();
  await page.locator('#kinematics-step').click();
  await page.locator('#kinematics-min').fill('-5');
  await page.locator('#kinematics-max').fill('5');
  await page.locator('#kinematics-samples').fill('3');
  const endpoint = '/api/v1/kinematics/sweep';
  const first = await calculate(page, endpoint, '#kinematics-run');
  await page.locator('#kinematics-status[data-state="ready"]').waitFor();
  assert.equal(first.rows[1].values['front.left.deltaToe'], null);
  const bumpSteer = page.locator('figure[data-chart-id="deltaToe"]');
  assert.equal(await bumpSteer.locator('.kinematics-chart-trace').count(), 0);
  assert.equal(await page.locator('figure[data-chart-id="trackChange"] .kinematics-chart-trace').count(), 2);

  await page.locator('#legacy-motion > summary').click();
  const nominal = await calculate(page, endpoint, '#kinematics-run-nominal');
  await page.locator('#kinematics-status[data-state="ready"]').waitFor();
  assert.equal(await page.locator('#legacy-motion').evaluate(panel => panel.open), false, 'a solved sweep takes over the preview');
  assert.equal(await bumpSteer.locator('.kinematics-chart-point').count(), 12);
  assert.equal(await page.locator('#kinematics-toe').inputValue(), '');
  assert.equal(await page.locator('#kinematics-camber').inputValue(), '');
  const [rebound, neutral, bump] = nominal.rows;
  for (const axle of ['front','rear']) {
    for (const side of ['left','right']) {
      const channel = `${axle}.${side}.deltaToe`;
      assert.ok(nominal.rows.every(row => row.poses[axle][side].ok && Number.isFinite(row.values[channel])));
      assert.ok(Math.abs(neutral.values[channel]) < 1e-8);
      assert.ok(Math.abs(bump.values[channel] - rebound.values[channel]) > 1e-4, 'nonconstant fixture curve');
    }
  }
  await page.locator('#kinematics-position').press('End');
  assert.match(await bumpSteer.locator('figcaption').innerText(), /Heave \(mm\): 5/);
  const [download] = await Promise.all([
    page.waitForEvent('download'), page.locator('#kinematics-export').click(),
  ]);
  const csv = await fs.readFile(await download.path(), 'utf8');
  assert.match(csv, /# Assumed 0-degree alignment fields JSON/);
  assert.match(csv, /front\.left\.deltaToe/);
});

scenario('steering linkage sweep and plan view', '/suspension-studio/steering.html', async page => {
  await page.locator('#steering-workspace:not([inert])').waitFor();
  const sweep = await calculate(page, '/api/v1/steering/sweep', '#load-example');
  await page.locator('#steering-engine[data-state="ready"]').waitFor();
  const rows = page.locator('#steering-sweep tr[data-angle]');
  assert.equal(await rows.count(), sweep.rows.length);
  const probe = sweep.rows.find(row => row.steeringWheelDeg === 5);
  assert.ok(probe?.ok);
  for (const side of ['left','right']) {
    assert.ok(Math.abs(probe[side].residual) < 1e-6, 'synthetic steering tie-rod closure in mm');
  }
  await page.locator('#steering-sweep tr[data-angle="5"]').click();
  assert.equal(Number(await page.locator('#steering-angle').inputValue()), 5);
  await page.locator('#steering-mode-plan').click();
  await page.locator('#steering-plan-scene').waitFor({state:'visible'});
});

require('./release-api-client.cjs')(scenario);
require('./release-studio-flows.cjs')(scenario);
require('./release-steering-flows.cjs')(scenario);
require('./release-import-flows.cjs')(scenario);
require('./release-report.cjs')(scenario);
