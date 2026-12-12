// Release browser cases run in individual Chromium contexts through release-browser.cjs.
const assert = require('node:assert/strict');
const fs = require('node:fs/promises');

const route = '/suspension-studio/';
const ready = page => page.locator('html[data-studio-state="ready"]').waitFor();

async function downloadText(page, selector) {
  const [download] = await Promise.all([
    page.waitForEvent('download'), page.locator(selector).click(),
  ]);
  return fs.readFile(await download.path(), 'utf8');
}
async function designSnapshot(page) {
  return JSON.parse(await downloadText(page, '#export'));
}
async function runNominalSweep(page) {
  const [response] = await Promise.all([
    page.waitForResponse(r => new URL(r.url()).pathname === '/api/v1/kinematics/sweep' && r.request().method() === 'POST'),
    page.locator('#kinematics-run-nominal').click(),
  ]);
  assert.equal(response.status(), 200);
  await page.locator('#kinematics-status[data-state="ready"]').waitFor();
  return response.json();
}

module.exports = function registerStudioFlows(scenario) {
  scenario('geometry edits preserve axle frames, and topology reset requires confirmation', route, async page => {
    await ready(page);
    const initial = await designSnapshot(page);
    await page.locator('#show-labels').uncheck();
    await page.locator('#show-steering-axis').check();
    // Capture the real drawing commands for the geometry canvas only.
    await page.evaluate(() => {
      const ctx = document.getElementById('scene').getContext('2d');
      const draw = ctx.fillText;
      window.drawnAxisLabels = [];
      ctx.fillText = function(text, ...args) {
        if (text.endsWith('steering axis')) window.drawnAxisLabels.push(text);
        return draw.call(this, text, ...args);
      };
    });
    await page.locator('#show-labels').check();
    assert.deepEqual(await page.evaluate(() => [...new Set(window.drawnAxisLabels)].sort()),
      ['Left steering axis', 'Right steering axis']);

    await page.locator('#hardpoints-step').click();
    const foreX = page.locator('#hardpoint-rows [data-point="uca_front"][data-axis="0"]');
    const original = initial.axles.front.hardpoints.uca_front[0];
    await foreX.fill('');
    assert.equal(await page.locator('#save').isDisabled(), true);
    await page.locator('#discard-hardpoint-edits').click();
    assert.equal(Number(await foreX.inputValue()), original);
    await foreX.fill(String(original + 4));
    assert.equal((await designSnapshot(page)).axles.front.hardpoints.uca_front[0], original + 4);
    page.once('dialog', dialog => dialog.accept());
    await page.locator('#regenerate').click();
    assert.deepEqual((await designSnapshot(page)).axles.front.hardpoints, initial.axles.front.hardpoints);
    await page.locator('#configure-step').click();

    const center = page.locator('[data-obstacle-kind="engine"][data-obstacle-field="center"][data-axis="0"]');
    const newWheelbase = initial.wheelbase + 100;
    await center.fill('100');
    await page.locator('[data-obstacle-reference="engine"]').selectOption('rear');
    assert.equal(Number(await center.inputValue()), 100, 'changing anchor preserves the ground-frame X');
    await page.locator('#wheelbase').fill(String(newWheelbase));
    assert.equal(Number(await center.inputValue()), 0, 'rear anchor follows the extra 100 mm of wheelbase');
    await page.locator('#rack-length').fill('440');
    await page.locator('#wheel-diameter').fill(String(initial.wheelDiameter + 20));
    const edited = await designSnapshot(page);
    assert.equal(edited.obstacles.engine.center[0], initial.wheelbase + 100);
    assert.equal(edited.axles.front.hardpoints.tie_rod_inner[1], -220);
    for (const axle of ['front', 'rear']) {
      assert.equal(edited.axles[axle].hardpoints.wheel_center[2],
        initial.axles[axle].hardpoints.wheel_center[2] - 10);
    }

    await page.locator('#actuation-attachment').selectOption('lower-wishbone');
    page.once('dialog', dialog => dialog.dismiss());
    await page.locator('[data-topology="macpherson"]').click();
    assert.equal((await designSnapshot(page)).axles.front.actuationAttachment, 'lower-wishbone');
    page.once('dialog', dialog => dialog.accept());
    await page.locator('[data-topology="macpherson"]').click();
    const converted = await designSnapshot(page);
    assert.equal(converted.axles.front.topology, 'macpherson');
    assert.equal(converted.axles.front.actuationAttachment, 'upright');
    assert.ok(converted.axles.front.hardpoints.strut_top);
    assert.equal(converted.axles.front.hardpoints.uca_front, undefined);
    assert.deepEqual(converted.axles.rear, edited.axles.rear);
  });

  scenario('stops interrupt a heave sweep and survive cross-plot inspection and CSV export', route, async page => {
    await ready(page);
    await page.locator('#kinematics-step').click();
    await page.locator('#kinematics-min').fill('-5');
    await page.locator('#kinematics-max').fill('5');
    await page.locator('#kinematics-samples').fill('3');
    const axle = page.locator('#kinematics-input-axle');
    const camber = page.locator('#kinematics-camber');
    await camber.fill('46');
    assert.equal(await camber.getAttribute('aria-invalid'), 'true');
    assert.equal(await page.locator('#kinematics-run').isDisabled(), true);
    await camber.fill('-1.2');
    await axle.focus();
    await axle.selectOption('rear');
    assert.equal(await camber.inputValue(), '');
    await axle.selectOption('front');
    assert.equal(Number(await camber.inputValue()), -1.2);
    await page.locator('[data-kin-action="longitudinal-axis"]').click();

    const channel = 'front.left.damperLength';
    const baseline = await runNominalSweep(page);
    const lengths = baseline.rows.map(row => row.values[channel]);
    assert.ok(lengths.every(Number.isFinite));
    const shortEnd = lengths[0] < lengths[2] ? 0 : 2;
    assert.ok(lengths[shortEnd] < lengths[1] - 0.1 && lengths[2 - shortEnd] > lengths[1] + 0.1);
    // Place a measured stop strictly between two successfully solved positions.
    const minLength = (lengths[shortEnd] + lengths[1]) / 2;
    await page.locator('summary').filter({hasText:'Measured damper travel limits'}).click();
    await page.locator('#kinematics-damper-min').fill(String(minLength));
    const limited = await runNominalSweep(page);
    const failed = limited.rows[shortEnd];
    for (const side of ['left', 'right']) {
      assert.equal(failed.poses.front[side].ok, false);
      assert.equal(failed.poses.front[side].diagnostics.failedConstraint, 'damper_min_length');
      assert.equal(limited.rows[1].poses.front[side].ok, true);
      assert.equal(failed.poses.rear[side].ok, true);
    }
    assert.equal(failed.values[channel], null);
    await page.locator('#kinematics-x-axis').selectOption(channel);
    const chart = page.locator('figure[data-chart-id="deltaToe"]');
    assert.equal(await chart.locator('.kinematics-chart-point').count(), 8,
      'the failed front damper length removes the X value for all four plotted Y series');
    await page.locator('#kinematics-position').press(shortEnd === 0 ? 'Home' : 'End');
    assert.match(await page.locator('#kinematics-path-status').innerText(), /Last accepted:.*First unresolved:/s);

    await page.evaluate(() => {
      const create = URL.createObjectURL.bind(URL), revoke = URL.revokeObjectURL.bind(URL);
      window.csvBlob = {created:null, revoked:null};
      URL.createObjectURL = blob => {
        const value = create(blob);
        if (blob.type.startsWith('text/csv')) window.csvBlob.created = value;
        return value;
      };
      URL.revokeObjectURL = value => { window.csvBlob.revoked = value; revoke(value); };
    });
    const csv = await downloadText(page, '#kinematics-export');
    const line = csv.split(/\r?\n/).find(value => value.startsWith('# Travel failures JSON,'));
    assert.ok(line, 'CSV contains a dedicated travel-failure metadata row');
    const quoted = line.slice(line.indexOf(',') + 1);
    const failures = JSON.parse(quoted.slice(1, -1).replaceAll('""', '"'));
    assert.deepEqual(failures.map(({input, axle, side, diagnostics}) =>
      [input, axle, side, diagnostics.failedConstraint]), [
      [failed.input, 'front', 'left', 'damper_min_length'],
      [failed.input, 'front', 'right', 'damper_min_length'],
    ]);
    await page.waitForFunction(() => window.csvBlob.created && window.csvBlob.revoked === window.csvBlob.created);
  });

  scenario('standalone dashboard validates edits and refreshes its owner-supplied settings', route, async page => {
    await ready(page);
    const observed = await page.evaluate(async () => {
      const {createKinematicsDashboard} = await import('./src/kinematics-dashboard.js');
      const {newDesign} = await import('./src/model.js');
      const {completeKinematicsSettings} = await import('./src/kinematics-settings.js');
      const design = newDesign();
      design.kinematics = completeKinematicsSettings(design.kinematics);
      const container = document.createElement('section');
      const dashboard = createKinematicsDashboard(container, {getDesign: () => design});
      dashboard.sync({valid:true, activeAxle:'front'});
      function edit(id, value, event) {
        const field = container.querySelector('#' + id);
        field.value = value;
        field.dispatchEvent(new Event(event, {bubbles:true}));
      }
      edit('kinematics-camber', '2', 'input');
      const afterReadOnlyEdit = container.querySelector('#kinematics-camber').value;
      edit('kinematics-toe', '48', 'input');
      const pending = dashboard.hasPendingInputs();
      dashboard.resetInputs();
      edit('kinematics-input-axle', 'rear', 'change');
      design.kinematics.axles.rear.staticToeInDeg = 1.25;
      dashboard.refreshSettings();
      return {afterReadOnlyEdit, pending, afterDiscard:dashboard.hasPendingInputs(),
        refreshed:container.querySelector('#kinematics-toe').value, pose:dashboard.getPose('rear')};
    });
    assert.deepEqual(observed, {afterReadOnlyEdit:'', pending:true, afterDiscard:false, refreshed:'1.25', pose:null});
  });
};
