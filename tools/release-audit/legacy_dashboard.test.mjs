import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import test from 'node:test';
import { pathToFileURL } from 'node:url';
import vm from 'node:vm';

// Run the preserved HTML's inline controller. Collect its actual plot payloads
// at the Plotly boundary without depending on a network CDN or opening a GUI.
async function dashboard() {
  const htmlPath = resolve('Dynamics_Dashboard.html');
  const html = readFileSync(htmlPath, 'utf8');
  const elements = new Map();
  const plots = new Map();
  const ttcOption = { disabled: false };
  function element(id) {
    assert.ok(elements.has(id), `Dashboard referenced missing element #${id}`);
    return elements.get(id);
  }
  function register(markup) {
    for (const tag of markup.matchAll(/<[\w-]+\b[^>]*\bid="([^"]+)"[^>]*>/g)) {
      const id = tag[1];
      if (elements.has(id)) continue;
      const field = {
        value: tag[0].match(/\bvalue="([^"]*)"/)?.[1] ?? '',
        style: {}, classList: {add() {}, remove() {}}, addEventListener() {},
        set innerHTML(value) { this.markup = value; register(value); },
        get innerHTML() { return this.markup ?? ''; },
      };
      elements.set(id, field);
    }
  }
  register(html.split('<script>')[0]);
  for (const select of html.matchAll(/<select\b[^>]*\bid="([^"]+)"[^>]*>([\s\S]*?)<\/select>/g)) {
    const options = [...select[2].matchAll(/<option\b[^>]*value="([^"]+)"[^>]*>/g)];
    element(select[1]).value = (options.find(option => /\bselected\b/.test(option[0])) ?? options[0])[1];
  }
  const ctx = vm.createContext({
    document: {
      getElementById: element,
      querySelector(selector) {
        assert.equal(selector, '#mf-mode option[value="ttc"]');
        return ttcOption;
      },
      querySelectorAll: () => [],
    },
    window: {addEventListener() {}},
    fetch: async () => ({ok:false}),
    Plotly: {react: (id, traces) => { element(id); plots.set(id, traces); }},
  });
  const code = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
  assert.equal(code.length, 1, 'Expected the legacy inline controller');
  await vm.runInContext(code[0][1], ctx, {filename:pathToFileURL(htmlPath).href + '#inline-0'});
  return {ctx, element, plots, ttcOption};
}

test('legacy dashboard opens on its built-in geometry and fallback tire model', async () => {
  const {ctx, element, plots, ttcOption} = await dashboard();
  assert.equal(element('mf-mode').value, 'estimate');
  assert.equal(ttcOption.disabled, true);
  assert.equal(element('tire-error').textContent, '');
  assert.match(element('status-bar').innerText, /Base Geometry/);
  assert.equal(plots.size, 6);
  for (const axle of ['front', 'rear']) {
    ctx.renderHardpoints(axle);
    assert.ok(plots.get('chart-3d').some(trace => trace.name?.startsWith('Pushrod')));
  }
  ctx.renderHardpoints('full');
  const sideMarkers = plots.get('chart-3d').filter(trace => trace.mode === 'markers');
  assert.equal(sideMarkers.length, 4);
  for (const [left, right] of [[sideMarkers[0],sideMarkers[1]], [sideMarkers[2],sideMarkers[3]]]) {
    assert.deepEqual(right.x.map(x => -x), left.x);
    assert.deepEqual(right.y, left.y);
    assert.deepEqual(right.z, left.z);
  }
});

test('legacy static loads, braking transfer and aero downforce follow force balance', async () => {
  const {ctx, element, plots} = await dashboard();
  const set = (id, value) => { element(id).value = String(value); };
  const value = id => Number(element(id).value);
  const load = corner => parseFloat(element('load-' + corner).innerText);
  const weight = 9.81 * value('in-mass');
  const share = value('in-wd') / 100;
  set('slider-speed', 0); set('slider-lat', 0); set('slider-long', 0); set('in-aeromode', 'static');
  ctx.updatePhysics();
  for (const corner of ['FL','FR','RL','RR']) {
    const axleShare = corner.startsWith('F') ? share : 1 - share;
    assert.equal(load(corner), Math.round(weight * axleShare / 2));
  }
  assert.equal(parseFloat(element('val-roll').innerText), 0);
  set('slider-long', -0.5);
  ctx.updatePhysics();
  const transfer = 0.5 * weight * value('in-cg') / value('in-wb');
  assert.equal(load('FL'), Math.round((weight * share + transfer) / 2));
  assert.equal(load('RR'), Math.round((weight * (1 - share) - transfer) / 2));
  set('slider-speed', 40); set('slider-long', 0); set('mf-mode', 'direct');
  ctx.updatePhysics();
  assert.equal(element('tire-error').textContent, '');
  const downforce = 0.5 * 1.225 * value('in-cla') * (40 * 0.447) ** 2;
  assert.equal(parseFloat(element('val-tot-df').innerText), Math.round(downforce));
  const total = ['FL','FR','RL','RR'].reduce((sum, corner) => sum + load(corner), 0);
  assert.ok(Math.abs(total - weight - downforce) <= 2, 'Four whole-newton display readings');
  const force = plots.get('tire-preview')[0];
  assert.equal(force.y.length, 481);
  assert.equal(force.y[240], 0);
  assert.ok(force.y[480] > 0);
  assert.ok(Math.abs(force.y[480] + force.y[0]) < 1e-8);
});
