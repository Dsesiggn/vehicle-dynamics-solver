// Read a local Excel workbook without uploading it or executing its formulas.
const MiB = 1024 * 1024;
const maxFileBytes = 8 * MiB;
const maxExpandedBytes = 24 * MiB;
const maxEntries = 512;
const archiveError = () => new Error('Invalid Excel workbook package. Save the file as .xlsx or export the hardpoints as CSV.');

// XLSX is a ZIP package. Check both the directory sizes and the actual inflated
// byte counts before handing the original bytes to the spreadsheet reader.
async function checkPackage(file, bytes) {
  const view = new DataView(bytes);
  const u16 = offset => view.getUint16(offset, true);
  const u32 = offset => view.getUint32(offset, true);
  let end = bytes.byteLength - 22;
  const earliest = Math.max(0, end - 65535);
  while (end >= earliest && !(u32(end) === 0x06054b50 && end + 22 + u16(end + 20) === bytes.byteLength)) end--;
  if (end < earliest || u16(end + 4) || u16(end + 6)) throw archiveError();
  const entries = u16(end + 10);
  if (!entries || entries > maxEntries) throw new Error('Use a workbook with at most 512 ZIP entries, or export the hardpoint sheet as CSV.');
  let pos = u32(end + 16);
  const directory = pos;
  if (u16(end + 8) !== entries || pos + u32(end + 12) !== end) throw archiveError();
  let expanded = 0;
  const names = new Set();
  const utf8 = new TextDecoder();
  for (let i = 0; i < entries; i++) {
    if (pos + 46 > end || u32(pos) !== 0x02014b50) throw archiveError();
    const flags = u16(pos + 8), method = u16(pos + 10);
    const compressed = u32(pos + 20), plain = u32(pos + 24);
    const nameLength = u16(pos + 28), local = u32(pos + 42);
    const next = pos + 46 + nameLength + u16(pos + 30) + u16(pos + 32);
    if (next > end || local + 30 > directory || u32(local) !== 0x04034b50) throw archiveError();
    const name = utf8.decode(new Uint8Array(bytes, pos + 46, nameLength));
    if (names.has(name) || u16(local + 6) !== flags || u16(local + 8) !== method) throw archiveError();
    names.add(name);
    if (flags & 1) throw new Error('Remove the workbook password before importing hardpoints.');
    const start = local + 30 + u16(local + 26) + u16(local + 28);
    if (start + compressed > directory || (method !== 0 && method !== 8)) throw archiveError();
    if (!(flags & 8) && (u32(local + 18) !== compressed || u32(local + 22) !== plain)) throw archiveError();
    expanded += plain;
    if (expanded > maxExpandedBytes) throw new Error('Workbook expands beyond 24 MiB. Export the hardpoint table in a smaller workbook or CSV.');
    if (method === 0) {
      if (plain !== compressed) throw archiveError();
    } else {
      if (typeof DecompressionStream !== 'function') throw new Error('This browser cannot open compressed Excel files. Use a current browser or export as CSV.');
      const stream = file.slice(start, start + compressed).stream().pipeThrough(new DecompressionStream('deflate-raw'));
      const reader = stream.getReader();
      let actual = 0;
      for (;;) {
        const {done, value} = await reader.read();
        if (done) break;
        actual += value.byteLength;
        if (actual > plain) {
          await reader.cancel();
          throw archiveError();
        }
      }
      if (actual !== plain) throw archiveError();
    }
    pos = next;
  }
  if (pos !== end || !names.has('[Content_Types].xml') || !names.has('xl/workbook.xml')) throw archiveError();
}

function requestWorkbookData(file, sheet) {
  return new Promise((resolve, reject) => {
    const worker = new Worker(new URL('./hardpoint-workbook-worker.js', import.meta.url));
    function finish(error, result) {
      clearTimeout(timeout);
      worker.terminate();
      if (error) reject(new Error(error));
      else resolve(result);
    }
    const timeout = setTimeout(() => finish('This workbook took too long to read. Export the hardpoint table separately.'), 30000);
    worker.onerror = () => finish('The Excel reader could not open this workbook. Check the file and reload Studio.');
    worker.onmessage = ({data}) => finish(data.error, data.result);
    worker.postMessage({file, sheet});
  });
}

/** Preserve worksheet row numbers and read only the sheet selected for import. */
export async function openHardpointWorkbook(file) {
  if (!(file instanceof Blob) || file.size === 0) throw new Error('Select a nonempty Excel workbook.');
  if (file.size > maxFileBytes) throw new Error('Use an .xlsx file of 8 MiB or less, or export the hardpoint table as CSV.');
  await checkPackage(file, await file.arrayBuffer());
  const sheetNames = await requestWorkbookData(file, null);
  return {
    sheetNames,
    async readSheet(name) {
      if (!sheetNames.includes(name)) throw new Error('Select an existing worksheet.');
      return requestWorkbookData(file, name);
    },
  };
}
