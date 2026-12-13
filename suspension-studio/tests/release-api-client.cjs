const assert = require('node:assert/strict');

module.exports = function registerApiClient(scenario) {
  scenario('transport timeout and caller cancellation remain distinguishable', '/suspension-studio/docs/COORDINATES.md', async page => {
    await page.clock.install({time:new Date('2025-01-01T00:00:00Z')});
    await page.clock.pauseAt(new Date('2025-01-01T00:01:00Z'));
    await page.evaluate(async () => {
      const {engineHealth} = await import('/suspension-studio/src/api-client.js');
      // Keep a request pending until the real client's AbortController cancels it.
      const signals = [];
      window.fetch = (url, {signal}) => {
        if (url.href !== new URL('/api/v1/health', location.href).href) throw Error('Unexpected endpoint');
        signals.push(signal);
        return new Promise((_resolve, reject) => {
          signal.addEventListener('abort', () => reject(signal.reason), {once:true});
        });
      };
      const reason = new DOMException('Superseded by another calculation', 'AbortError');
      const caller = new AbortController();
      const cancelled = engineHealth({signal:caller.signal}).catch(error => error);
      caller.abort(reason);
      window.requestCheck = {
        cancelled:await cancelled === reason && signals[0].aborted,
        timed:engineHealth().then(() => null, error => ({code:error.code, name:error.name})),
        timeoutAborted:() => signals[1].aborted,
      };
    });
    assert.equal(await page.evaluate(() => window.requestCheck.cancelled), true);
    await page.clock.fastForward(14999);
    assert.equal(await page.evaluate(() => window.requestCheck.timeoutAborted()), false);
    await page.clock.fastForward(1);
    assert.deepEqual(await page.evaluate(() => window.requestCheck.timed),
      {code:'ENGINE_TIMEOUT', name:'CalculationError'});
    assert.equal(await page.evaluate(() => window.requestCheck.timeoutAborted()), true);
  });
};
