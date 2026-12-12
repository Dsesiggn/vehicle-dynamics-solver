import assert from 'node:assert/strict';
import test from 'node:test';
import {createKinematicsSweepLoader} from '../src/kinematics-api.js';
import {createSteeringSweepLoader, requestSteeringSweep} from '../src/steering-api.js';

test('cancelling a steering request propagates its reason to the in-flight transport', async () => {
  const owner = new AbortController();
  let transportSignal;
  const request = requestSteeringSweep({}, {
    endpoint:'http://127.0.0.1/api/v1/steering/sweep', signal:owner.signal,
    fetchImpl:(_url, {signal}) => {
      transportSignal = signal;
      return new Promise((_resolve, reject) => {
        signal.addEventListener('abort', () => reject(signal.reason), {once:true});
      });
    },
  });
  const reason = new DOMException('Design changed', 'AbortError');
  owner.abort(reason);
  await assert.rejects(request, error => error === reason);
  assert.equal(transportSignal.aborted, true);
  assert.equal(transportSignal.reason, reason);
});

for (const [name, create] of [['steering', createSteeringSweepLoader], ['kinematics', createKinematicsSweepLoader]]) {
  test(`${name} loader works without a state listener and rejects a cancelled result`, async () => {
    let finish, captured;
    const result = {rows:[{input:0}]};
    const loader = create({
      debounceMs:0,
      request:(input, {signal}) => {
        captured = {input, signal};
        return new Promise(resolve => { finish = resolve; });
      },
    });
    const input = {design:{name:'original'}};
    const pending = loader.load(input);
    input.design.name = 'edited';
    assert.equal(captured.input.design.name, 'original');
    loader.cancel();
    assert.equal(captured.signal.aborted, true);
    finish(result);
    assert.deepEqual(await pending, {status:'superseded'});
    const next = loader.load(input);
    finish(result);
    assert.deepEqual(await next, {status:'ready', data:result});
  });
}
