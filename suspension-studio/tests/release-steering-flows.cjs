// Browser checks for steering exports, camera controls, and graceful degradation.
const assert = require('node:assert/strict');
const fs = require('node:fs/promises');

const steering = '/suspension-studio/steering.html';
const engineering = '/suspension-studio/engineering.html';

async function loadEngineeringReference(page) {
  await page.locator('#load-reference').click();
  await page.locator('#calculate').click();
  await page.locator('#sample-slider:enabled').waitFor();
}

async function pointInCanvas(canvas) {
  await canvas.scrollIntoViewIfNeeded();
  const box = await canvas.boundingBox();
  return {x: Math.round(box.x + box.width / 2), y: Math.round(box.y + box.height / 2)};
}

module.exports = function registerSteeringFlows(scenario) {
  for (const [name, route, script, notice, message, control] of [
    ['steering-startup', steering, '**/src/steering-app.js*', '#steering-startup', /steering tool could not start/i, '#steering-workspace[inert]'],
    ['engineering-startup', engineering, '**/src/engineering.js', '#workbench-notice', /workbench could not start/i, '#calculate:disabled'],
  ]) {
    scenario(name + ' reports a missing entry module', route, async (page, reload) => {
      await page.route(script, request => request.abort());
      await reload();
      await page.locator(notice + '.error').waitFor();
      assert.match(await page.locator(notice).innerText(), message);
      assert.equal(await page.locator(control).count(), 1);
    });
  }

  scenario('steering-recovery retries a rejected response and downloads every solved row', steering, async page => {
    await page.locator('#steering-workspace:not([inert])').waitFor();
    const sweep = '**/api/v1/steering/sweep';
    await page.route(sweep, route => route.fulfill({json: {model: 'unrecognized'}}), {times: 1});
    await page.locator('#load-example').click();
    await page.locator('#steering-engine[data-state="error"]').waitFor();
    assert.equal(await page.locator('#export-csv').isDisabled(), true);
    assert.match(await page.locator('#steering-engine-status').innerText(), /model|coordinates|units/i);
    const [response] = await Promise.all([
      page.waitForResponse(r => r.url().endsWith('/api/v1/steering/sweep') && r.request().method() === 'POST'),
      page.locator('#retry-steering').click(),
    ]);
    assert.equal(response.status(), 200);
    const {rows} = await response.json();
    await page.locator('#steering-engine[data-state="ready"]').waitFor();
    assert.equal(rows.length, 73); // -180° to +180° inclusive at 5°.
    const [download] = await Promise.all([page.waitForEvent('download'), page.locator('#export-csv').click()]);
    assert.match(download.suggestedFilename(), /^Synthetic-symmetric-rack-example-sweep\.csv$/i);
    const content = await fs.readFile(await download.path(), 'utf8');
    const lines = content.split(/\r?\n/);
    const parse = line => line.split(',').map(cell => cell.replace(/^"|"$/g, ''));
    const headings = parse(lines.shift());
    assert.equal(lines.length, rows.length);
    assert.equal(await page.locator('#export-contents').inputValue(), content.replaceAll('\r\n', '\n'));
    for (const [index, line] of lines.entries()) {
      const fields = parse(line);
      assert.equal(fields.length, headings.length);
      const row = Object.fromEntries(headings.map((key, column) => [key, fields[column]]));
      const actual = rows[index], angle = -180 + 5 * index;
      assert.equal(Number(row.steering_wheel_deg), angle);
      assert.ok(Math.abs(Number(row.rack_mm) + 60 * angle / 360) < 1e-12);
      assert.equal(row.status, actual.ok ? 'solved' : 'unavailable');
      if (actual.ok) {
        for (const side of ['left', 'right']) {
          assert.equal(Number(row[side + '_heading_deg']), actual[side].headingDeg);
          assert.ok(Math.abs(Number(row[side + '_tie_residual_mm'])) < 1e-7);
        }
        if (angle === 0) {
          assert.equal(Number(row.total_toe_in_deg), 0);
          assert.equal(row.ackermann_percent, '');
        }
      }
    }
  });

  scenario('steering-camera changes view and falls back to plan after context loss', steering, async page => {
    await page.locator('#steering-workspace:not([inert])').waitFor();
    await page.locator('#load-example').click();
    await page.locator('#steering-engine[data-state="ready"]').waitFor();
    await page.locator('#steering-mode-plan').click();
    await page.locator('#steering-mode-3d').click();
    const canvas = page.locator('#steering-scene');
    assert.equal(await canvas.isVisible(), true);
    const status = await page.locator('#steering-status').innerText();
    await page.locator('#steering-camera').selectOption('top');
    assert.equal(await page.locator('#steering-camera').inputValue(), 'top');
    const {x, y} = await pointInCanvas(canvas);
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 22, y + 16);
    await page.mouse.up();
    assert.equal(await page.locator('#steering-camera').inputValue(), 'orbit');
    assert.equal(await canvas.evaluate(node => node.style.cursor), 'grab');
    assert.equal(await canvas.evaluate(node => node.dispatchEvent(new MouseEvent('contextmenu', {cancelable:true}))), false);
    await page.locator('#fit-steering-view').click();
    await canvas.press('Home');
    assert.equal(await page.locator('#steering-camera').inputValue(), 'iso');
    const color = () => page.locator('.steering-3d-pose').evaluate(node => node.style.color);
    const previousColor = await color();
    await page.locator('#theme-toggle').click();
    assert.notEqual(await color(), previousColor);
    await canvas.evaluate(node => node.getContext('webgl2').getExtension('WEBGL_lose_context').loseContext());
    await page.locator('#steering-viewer-notice').waitFor();
    assert.match(await page.locator('#steering-viewer-notice').innerText(), /context was lost/i);
    assert.equal(await page.locator('#steering-mode-3d').isDisabled(), true);
    assert.equal(await page.locator('#steering-plan-scene').isVisible(), true);
    assert.equal(await page.locator('#steering-status').innerText(), status);
  });

  scenario('steering-gestures scales pinch and pan in camera units and releases renderer resources', steering, async page => {
    // Observe the public viewer independently of the application's private viewer instance.
    await page.locator('#steering-workspace:not([inert])').waitFor();
    await page.evaluate(async () => {
      const {SteeringViewer3D} = await import('./src/steering-viewer-3d.js');
      const {exampleSteeringDesign} = await import('./src/steering.js');
      const host = document.createElement('div');
      Object.assign(host.style, {position:'fixed', left:'0', top:'0', width:'420px', height:'320px', zIndex:1000});
      const canvas = document.createElement('canvas');
      canvas.id = 'camera-fixture';
      Object.assign(canvas.style, {width:'100%', height:'100%'});
      host.append(canvas);
      document.body.append(host);
      const viewer = new SteeringViewer3D(canvas);
      viewer.update(exampleSteeringDesign(), null, true);
      viewer.setView('front');
      window.cameraFixture = viewer;
    });
    const canvas = page.locator('#camera-fixture');
    const state = () => page.evaluate(() => {
      const v = window.cameraFixture;
      return {height:v.height, extent:v.worldHeight, target:v.target.toArray(), direction:v.direction.toArray(), pointers:v.pointers.size};
    });
    const initial = await state();
    const cdp = await page.context().newCDPSession(page);
    const touch = (type, points) => cdp.send('Input.dispatchTouchEvent', {
      type, touchPoints:points.map(([id,x,y]) => ({id,x,y})),
    });
    await touch('touchStart', [[1,110,100],[2,210,100]]);
    await touch('touchMove', [[1,110,100],[2,260,100]]);
    await touch('touchEnd', []);
    const pinched = await state();
    assert.ok(Math.abs(pinched.extent / initial.extent - 100 / 150) < 1e-8);
    assert.equal(pinched.pointers, 0);
    assert.deepEqual(pinched.direction, initial.direction);
    // Front camera looks along -Z with +Y up: dragging right shifts the target toward +X.
    assert.ok(Math.abs(pinched.target[0] - initial.target[0] - 25 * pinched.extent / pinched.height) < 1e-7);
    await canvas.press('Shift+ArrowDown');
    const panned = await state();
    assert.ok(Math.abs(panned.target[1] - pinched.target[1] - 12 * pinched.extent / pinched.height) < 1e-7);
    await canvas.press('=');
    assert.ok(Math.abs((await state()).extent / panned.extent - 0.85) < 1e-8);
    await canvas.hover();
    await page.mouse.wheel(0, 120);
    await page.waitForFunction(extent => window.cameraFixture.worldHeight > extent, panned.extent * 0.85);
    await canvas.press('f');
    assert.ok(Math.abs((await state()).extent - initial.extent) < 1e-7);
    const disposal = await page.evaluate(async () => {
      const T = await import('./vendor/three/three.module.js');
      const viewer = window.cameraFixture, geometry = new T.BoxGeometry();
      const materials = [new T.MeshBasicMaterial(), new T.MeshBasicMaterial()];
      const counts = [0,0,0];
      [geometry, ...materials].forEach((resource, index) => resource.addEventListener('dispose', () => counts[index]++));
      viewer.group.add(new T.Mesh(geometry, materials));
      viewer.dispose();
      const wheel = new WheelEvent('wheel', {cancelable:true, deltaY:100});
      viewer.canvas.dispatchEvent(wheel);
      return {counts, detached:!viewer.overlay.isConnected, wheelCancelled:wheel.defaultPrevented, remaining:viewer.group.children.length};
    });
    assert.deepEqual(disposal, {counts:[1,1,1], detached:true, wheelCancelled:false, remaining:0});
  });

  scenario('engineering-controls validates camera transforms, readouts and graphics recovery', engineering, async (page, reload) => {
    await page.route('**/api/v1/health', route => route.fulfill({json:{status:'maintenance'}}), {times:1});
    await reload();
    await page.locator('#workbench-notice.error').waitFor();
    assert.match(await page.locator('#workbench-notice').innerText(), /ENGINE_NOT_READY/);
    // Observe real Three objects on the next render so the camera and disposal tests
    // can use their actual coordinates and disposal events instead of screenshot timing.
    await page.evaluate(async () => {
      const T = await import('./vendor/three/three.module.js');
      const add = T.Group.prototype.add, project = T.OrthographicCamera.prototype.updateProjectionMatrix;
      T.Group.prototype.add = function(...objects) {
        window.referenceGroup = this;
        delete T.Group.prototype.add;
        return add.apply(this, objects);
      };
      T.OrthographicCamera.prototype.updateProjectionMatrix = function(...args) {
        window.referenceCamera = this;
        T.OrthographicCamera.prototype.updateProjectionMatrix = project;
        return project.apply(this, args);
      };
      window.delayedPlotly = window.Plotly;
      window.Plotly = undefined;
    });
    await loadEngineeringReference(page);
    assert.match(await page.locator('#ackermann-chart').innerText(), /plotting library did not load/i);
    await page.evaluate(() => { window.Plotly = window.delayedPlotly; window.dispatchEvent(new Event('load')); });
    await page.locator('#ackermann-chart .main-svg').first().waitFor();
    const camera = () => page.evaluate(() => ({top:window.referenceCamera.top, position:window.referenceCamera.position.toArray()}));
    const original = await camera();
    const canvas = page.locator('#geometry-scene canvas');
    const {x,y} = await pointInCanvas(canvas);
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 35, y + 10);
    await page.mouse.up();
    const orbited = await camera();
    assert.notDeepEqual(orbited.position, original.position);
    assert.equal(orbited.top, original.top);
    await page.mouse.move(x, y);
    assert.deepEqual(await camera(), orbited, 'released pointer no longer orbits the camera');
    await page.mouse.wheel(0, -200);
    await page.waitForFunction(top => window.referenceCamera.top < top, original.top);
    await page.locator('#reset-view').click();
    assert.deepEqual(await camera(), original);
    const gridColor = () => page.locator('#ackermann-chart').evaluate(node => node.layout.xaxis.gridcolor);
    const before = await gridColor();
    await page.locator('#theme-toggle').click();
    await page.waitForFunction(before => document.querySelector('#ackermann-chart').layout.xaxis.gridcolor !== before, before);
    // Inject an optional plotting failure and a real multi-material geometry.
    // Updating the selected sample must release all materials and preserve the calculation.
    await page.evaluate(async () => {
      const T = await import('./vendor/three/three.module.js');
      const materials = [new T.MeshBasicMaterial(), new T.MeshBasicMaterial()];
      window.releasedReferenceMaterials = [0,0];
      materials.forEach((m,i) => m.addEventListener('dispose', () => window.releasedReferenceMaterials[i]++));
      window.referenceGroup.add(new T.Mesh(new T.BoxGeometry(), materials));
      window.Plotly.restyle = () => Promise.reject(new Error('Plotly marker update failed'));
    });
    await page.locator('#center-sample').click();
    assert.equal(Number.parseFloat(await page.locator('#inside-value').innerText()), 0);
    assert.deepEqual(await page.evaluate(() => window.releasedReferenceMaterials), [1,1]);
    await canvas.evaluate(node => node.getContext('webgl2').getExtension('WEBGL_lose_context').loseContext());
    await page.locator('#geometry-scene canvas[hidden]').waitFor({state:'attached'});
    assert.match(await page.locator('#scene-empty').innerText(), /context was lost/i);
    assert.equal(await page.locator('#reset-view').isDisabled(), true);
    await page.locator('#sample-slider').press('End');
    assert.equal(Number.parseFloat(await page.locator('#inside-value').innerText()), 30);
    await page.locator('#wheelbase').fill('1700');
    assert.equal(await page.locator('#sample-slider').isDisabled(), true);
    assert.equal(await page.locator('#inside-value').innerText(), '—');
    assert.match(await page.locator('#workbench-notice').innerText(), /Inputs changed/);
  });
};
