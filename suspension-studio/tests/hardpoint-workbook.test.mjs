import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {openHardpointWorkbook} from '../src/hardpoint-workbook.js';

// Node has no browser Worker. Run the real classic worker and its bundled
// importScripts dependency in an isolated global; messages cross by value.
class WorkbookWorker {
  constructor(url) {
    this.scope = vm.createContext({ArrayBuffer, Uint8Array, DataView, Date});
    this.scope.self = this.scope;
    this.scope.importScripts = path => {
      const dependency = new URL(path, url);
      vm.runInContext(readFileSync(dependency, 'utf8'), this.scope, {filename:dependency.href});
    };
    this.scope.postMessage = message => this.onmessage({data: structuredClone(message)});
    vm.runInContext(readFileSync(url, 'utf8'), this.scope, {filename:url.href});
  }

  postMessage(data) { this.scope.onmessage({data}); }
  terminate() {}
}

function workbookFile() {
  const {XLSX} = new WorkbookWorker(new URL('../src/hardpoint-workbook-worker.js', import.meta.url)).scope;
  const book = XLSX.utils.book_new();
  const sheet = XLSX.utils.aoa_to_sheet([['point','x','y','z'], [], ['uca_outer',-0.125,null,0]]);
  sheet.A4 = {t:'n', f:'1+1', v:2};
  sheet.B4 = {t:'e', v:7};
  sheet.C4 = {t:'b', v:false};
  sheet.D4 = {t:'n', v:45000, z:'yyyy-mm-dd'};
  sheet.E4 = {t:'n', f:'3+4'};
  sheet['!ref'] = 'A1:E4';
  XLSX.utils.book_append_sheet(book, XLSX.utils.aoa_to_sheet([['Notes']]), 'Cover');
  XLSX.utils.book_append_sheet(book, sheet, 'Front points');
  return new Blob([XLSX.write(book, {bookType:'xlsx', type:'array', compression:true, bookSST:true})]);
}

test('Excel worksheet selection preserves raw numeric values, blanks and row numbers', async t => {
  const previous = globalThis.Worker;
  globalThis.Worker = WorkbookWorker;
  t.after(() => { if (previous) globalThis.Worker = previous; else delete globalThis.Worker; });
  const book = await openHardpointWorkbook(workbookFile());
  assert.deepEqual(book.sheetNames, ['Cover','Front points']);
  assert.deepEqual(await book.readSheet('Cover'), [['Notes']]);
  await assert.rejects(book.readSheet('Missing'), /select an existing worksheet/i);
  const rows = await book.readSheet('Front points');
  assert.deepEqual(rows.slice(0, 3), [['point','x','y','z'], [], ['uca_outer',-0.125,null,0]]);
  assert.deepEqual(rows[3].map(cell => cell.error), [
    'formula cell; paste its value before importing', 'Excel error cell', 'Boolean cell', 'date or time cell',
    'formula cell; paste its value before importing',
  ]);
});

test('empty, oversized and non-workbook files produce an input error before creating a worker', async () => {
  await assert.rejects(openHardpointWorkbook(new Blob([])), /nonempty Excel/i);
  await assert.rejects(openHardpointWorkbook(new Blob([new Uint8Array(8 * 1024 * 1024 + 1)])), /8 MiB/);
  await assert.rejects(openHardpointWorkbook(new Blob(['point,x,y,z'])), /invalid Excel workbook/i);
});

for (const failure of ['startup error', 'timeout']) {
  test(`Excel reader reports a worker ${failure} and releases the worker`, async t => {
    const file = workbookFile();
    const previous = globalThis.Worker;
    let started;
    const posted = new Promise(resolve => { started = resolve; });
    let stops = 0;
    globalThis.Worker = class {
      postMessage() { started(this); }
      terminate() { stops++; }
    };
    t.after(() => { if (previous) globalThis.Worker = previous; else delete globalThis.Worker; });
    t.mock.timers.enable({apis:['setTimeout']});
    const opening = openHardpointWorkbook(file);
    const expected = failure === 'timeout' ? /took too long to read/ : /reader could not open this workbook/;
    const rejected = assert.rejects(opening, expected);
    const worker = await posted;
    if (failure === 'timeout') {
      t.mock.timers.tick(29999);
      assert.equal(stops, 0);
      t.mock.timers.tick(1);
    } else {
      worker.onerror();
    }
    await rejected;
    t.mock.timers.tick(30000);
    assert.equal(stops, 1, 'the completed request has no pending timeout');
  });
}
