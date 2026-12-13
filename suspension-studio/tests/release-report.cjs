const assert = require('node:assert/strict');
const fs = require('node:fs/promises');

module.exports = function registerReport(scenario) {
  scenario('axle comparison follows the selected sample and exports matching engineering values', '/suspension-studio/', async page => {
    await page.locator('html[data-studio-state="ready"]').waitFor();
    await page.locator('#kinematics-step').click();
    const downloadButton = page.locator('#kinematics-report-export');
    const table = page.locator('#kinematics-report-table');
    assert.equal(await downloadButton.isDisabled(), true);
    await page.locator('[data-kin-mode="roll"]').click();
    await page.locator('#kinematics-report-heave-preset').click();
    assert.equal(await page.locator('[data-kin-mode="heave"]').getAttribute('aria-pressed'), 'true');
    const [response] = await Promise.all([
      page.waitForResponse(r => new URL(r.url()).pathname === '/api/v1/kinematics/sweep' && r.request().method() === 'POST'),
      page.locator('#kinematics-run-nominal').click(),
    ]);
    assert.equal(response.status(), 200);
    const {rows} = await response.json();
    assert.deepEqual(rows.map(r => r.input), Array.from({length:21}, (_, i) => i - 10));
    await table.waitFor();
    assert.deepEqual(await table.locator('thead th').allTextContents(), ['Attribute', 'Unit', 'Front axle', 'Rear axle']);
    assert.equal(await page.locator('#kinematics-report-vehicle thead th').last().innerText(), 'Whole vehicle');
    // Toe is inward-positive on each side. The endpoint span is 0.020 metres.
    const slope = (axle, side) => {
      const key = axle + '.' + side + '.toe';
      assert.ok(rows.every(r => Number.isFinite(r.values[key])), 'fixture has toe throughout travel');
      return (rows[20].values[key] - rows[0].values[key]) / 0.020;
    };
    const bumpSteer = table.locator('tr[data-report-row="heaveInterval.toe"]');
    for (const [index, axle] of ['front','rear'].entries()) {
      const shown = Number(await bumpSteer.locator('td').nth(index + 1).innerText());
      assert.ok(Math.abs(shown - slope(axle, 'left')) < 0.0001);
    }
    await page.locator('#kinematics-report-side').selectOption('right');
    await page.locator('#kinematics-position').press('End');
    const context = await page.locator('#kinematics-report-context').innerText();
    assert.match(context, /10 mm.*21 of 21.*right/i);
    assert.match(context, /assumed 0°/i);
    const [file] = await Promise.all([page.waitForEvent('download'), downloadButton.click()]);
    assert.match(file.suggestedFilename(), /heave-right-sample-21-comparison\.csv$/);
    const {parseHardpointCsv} = await import('../src/hardpoint-import.js');
    const [header, ...records] = parseHardpointCsv(await fs.readFile(await file.path(), 'utf8'));
    const col = key => header.indexOf(key);
    assert.ok(records.every(r => r.length === header.length && r[col('Side')] === 'right' &&
      r[col('Sample')] === '21' && r[col('Selected input')] === '10'));
    const rate = records.find(r => r[col('Attribute')] === 'Bump steer · toe-in change');
    const toe = records.find(r => r[col('Front source')] === 'front.right.toe');
    const vehicle = records.find(r => r[col('Vehicle source')] === 'right.wheelbase');
    assert.ok(rate && toe && vehicle);
    for (const [axle, column] of [['front','Front Axle'],['rear','Rear Axle']]) {
      assert.ok(Math.abs(Number(rate[col(column)]) - slope(axle, 'right')) < 1e-9);
      assert.equal(Number(toe[col(column)]), rows[20].values[axle + '.right.toe']);
    }
    assert.equal(vehicle[col('Front Axle')], '');
    assert.equal(Number(vehicle[col('Vehicle')]), rows[20].values['right.wheelbase']);
    const missing = records.find(r => r[col('Attribute')] === 'Braking forces');
    assert.equal(missing[col('Front Axle')], '');
    assert.match(missing[col('Front reason')], /compliance/i);
    await page.locator('#kinematics-max').fill('8');
    assert.equal(await downloadButton.isDisabled(), true);
    assert.equal(await table.count(), 0);
  });
  scenario('roadwheel sensitivity uses signed corner heading across the selected rack interval', '/suspension-studio/', async page => {
    await page.locator('html[data-studio-state="ready"]').waitFor();
    await page.locator('#kinematics-step').click();
    await page.locator('[data-kin-mode="steering"]').click();
    await page.locator('#kinematics-min').fill('-3');
    await page.locator('#kinematics-max').fill('3');
    await page.locator('#kinematics-samples').fill('3');
    const [response] = await Promise.all([
      page.waitForResponse(r => new URL(r.url()).pathname === '/api/v1/kinematics/sweep' && r.request().method() === 'POST'),
      page.locator('#kinematics-run-nominal').click(),
    ]);
    assert.equal(response.status(), 200);
    const {rows} = await response.json();
    await page.locator('#kinematics-report-table').waitFor();
    const trail = page.locator('tr[data-report-row="steeringInterval.trail"]');
    for (const end of [false, true]) {
      if (end) await page.locator('#kinematics-position').press('End');
      const lo = rows[end ? 1 : 0].values, hi = rows[2].values;
      const deltaHeading = hi['front.left.steer'] - lo['front.left.steer'];
      assert.ok(Math.abs(deltaHeading) > 0.1);
      const expected = (hi['front.left.trail'] - lo['front.left.trail']) / deltaHeading;
      assert.match(await trail.locator('th').innerText(), end ? /0 to 3 mm rack/ : /-3 to 3 mm rack/);
      assert.ok(Math.abs(Number(await trail.locator('td').nth(1).innerText()) - expected) < 1e-5);
      assert.match(await trail.locator('td').nth(2).innerText(), /unavailable/i);
    }
  });
};
