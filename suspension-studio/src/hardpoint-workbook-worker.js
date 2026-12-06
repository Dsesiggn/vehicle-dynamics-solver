/* Isolated classic worker. SheetJS exposes XLSX in this worker only. */
importScripts('../vendor/sheetjs/xlsx.mini.0.20.3.min.js');

function cellValue(cell) {
  if (cell.f !== undefined || cell.F !== undefined) return {error:'formula cell; paste its value before importing'};
  if (cell.t === 'z') return null;
  if (cell.t === 'b') return {error:'Boolean cell'};
  if (cell.t === 'e') return {error:'Excel error cell'};
  if (cell.t === 'd') return {error:'date or time cell'};
  if (cell.t === 's' || cell.t === 'n' && Number.isFinite(cell.v)) return cell.v;
  return {error:'unsupported Excel cell value'};
}

function sheetRows(sheet) {
  if (!sheet || sheet['!type']) throw new Error('Select a worksheet containing a hardpoint table.');
  const rows = [];
  let count = 0;
  for (const [address, cell] of Object.entries(sheet)) {
    if (address.startsWith('!')) continue;
    const value = cellValue(cell);
    if (value == null || value === '') continue;
    const {r, c} = XLSX.utils.decode_cell(address);
    if (r >= 5000 || c >= 256 || ++count > 100000) {
      throw new Error('The hardpoint table must fit within 5,000 rows, 256 columns and 100,000 populated cells. Export the relevant table separately.');
    }
    while (rows.length <= r) rows.push([]);
    const row = rows[r];
    while (row.length <= c) row.push(null);
    row[c] = value;
  }
  return rows;
}

self.onmessage = async ({data: {file, sheet}}) => {
  try {
    const bytes = await file.arrayBuffer();
    if (sheet === null) {
      const {SheetNames} = XLSX.read(bytes, {type:'array', bookSheets:true});
      if (!SheetNames.length) throw new Error('The workbook contains no worksheets.');
      self.postMessage({result:SheetNames});
    } else {
      const workbook = XLSX.read(bytes, {type:'array', sheets:sheet, nodim:true,
        cellFormula:true, sheetStubs:true, cellHTML:false, cellText:false, cellDates:true});
      self.postMessage({result:sheetRows(workbook.Sheets[sheet])});
    }
  } catch (error) {
    self.postMessage({error:'Cannot read Excel worksheet. ' + error.message});
  }
};
