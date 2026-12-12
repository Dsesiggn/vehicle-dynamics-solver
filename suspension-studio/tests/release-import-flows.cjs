const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function surveyWorkbook() {
  const scope = vm.createContext({});
  const vendor = path.join(__dirname, '../vendor/sheetjs/xlsx.mini.0.20.3.min.js');
  vm.runInContext(readFileSync(vendor, 'utf8'), scope);
  const {utils, write} = scope.XLSX;
  const book = utils.book_new();
  const header = ['Axle','Side','Hardpoint','X_vehicle_mm','Y_mm','Z_mm'];
  utils.book_append_sheet(book, utils.aoa_to_sheet([header,
    ['rear','left','UCA fore',-1451,-280,-260],
  ]), 'Rear survey');
  utils.book_append_sheet(book, utils.aoa_to_sheet([header,
    ['front','left','tie_rod_inner',-80,-201,-160],
    ['front','right','tie_rod_inner',-81,223,-161],
    ['front','right','Survey pivot',112,225,-241],
  ]), 'Front survey');
  return Buffer.from(write(book, {bookType:'xlsx', type:'array', compression:true}));
}

async function openImport(page) {
  await page.locator('html[data-studio-state="ready"]').waitFor();
  await page.locator('#hardpoints-step').click();
  await page.locator('#open-hardpoint-import').click();
}

module.exports = function registerImportScenarios(scenario) {
  scenario('import-workbook selects a worksheet, resolves repeated destinations and mirrors the chosen survey', '/suspension-studio/', async page => {
    await openImport(page);
    const upload = page.locator('#hardpoint-spreadsheet');
    await upload.setInputFiles({name:'survey.xlsx', mimeType:'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet', buffer:surveyWorkbook()});
    const sheet = page.locator('#hardpoint-sheet');
    await sheet.selectOption('Rear survey');
    const preview = page.locator('#hardpoint-import-rows tr');
    await preview.first().waitFor();
    assert.deepEqual(await preview.first().locator('td').allTextContents(), ['Rear','UCA fore','-1451','-280','-260']);
    await sheet.selectOption('Front survey');
    const side = page.locator('#hardpoint-source-side');
    await side.selectOption('left');
    assert.deepEqual(await preview.first().locator('td').allTextContents(), ['Front','Tie rod inner','-80','-201','-160']);
    assert.match(await page.locator('#hardpoint-import-notes').innerText(), /Front Rack length .* → 402 mm/);
    await side.selectOption('right');
    const excluded = page.locator('#hardpoint-excluded');
    await excluded.locator('summary').click();
    assert.deepEqual(await excluded.locator('li').allTextContents(), ['Row 2 · tie_rod_inner · left']);
    const assign = row => page.locator(`#hardpoint-mapping [data-row="${row}"][data-field="key"]`);
    await assign(4).selectOption('tie_rod_inner');
    assert.match(await page.locator('#hardpoint-import-errors').innerText(), /Rows 3, 4 use the same destination/);
    assert.equal(await page.locator('#apply-hardpoint-import').isDisabled(), true);
    await assign(4).selectOption('uca_front');
    assert.equal(await assign(3).inputValue(), 'tie_rod_inner', 'reassigning row 4 preserves row 3');
    assert.equal(await page.locator('#hardpoint-import-errors').isVisible(), false);
    assert.match(await page.locator('#hardpoint-import-notes').innerText(), /Front Rack length .* → 446 mm/);
    await page.locator('#apply-hardpoint-import').click();
    const xyz = key => page.locator(`#hardpoint-rows input[data-point="${key}"]`).evaluateAll(inputs => inputs.map(input => Number(input.value)));
    assert.deepEqual(await xyz('tie_rod_inner'), [-81,-223,-161]);
    assert.deepEqual(await xyz('uca_front'), [112,-225,-241]);

    await page.locator('#open-hardpoint-import').click();
    // Observe the release of this exact download URL and still invoke the native method.
    await page.evaluate(() => {
      const revoke = URL.revokeObjectURL.bind(URL);
      window.revokedDownloadUrls = [];
      URL.revokeObjectURL = url => { window.revokedDownloadUrls.push(url); revoke(url); };
    });
    const downloading = page.waitForEvent('download');
    await page.locator('#hardpoint-template').click();
    const download = await downloading;
    assert.equal(download.suggestedFilename(), 'front-hardpoints.csv');
    const csv = readFileSync(await download.path(), 'utf8');
    assert.match(csv, /front,left,UCA fore,112,-225,-241,SAE_J670_Z_DOWN,FRONT_AXLE/);
    await page.waitForFunction(url => window.revokedDownloadUrls.includes(url), download.url());
    await upload.setInputFiles({name:'invalid.xlsx', mimeType:'application/octet-stream', buffer:Buffer.from('unrecognized workbook')});
    await page.locator('#hardpoint-import-errors').waitFor();
    assert.match(await page.locator('#hardpoint-import-errors').innerText(), /invalid Excel workbook/i);
    assert.equal(await page.locator('#apply-hardpoint-import').isDisabled(), true);
    assert.equal(await page.locator('#hardpoint-import-preview').isVisible(), false);
    await page.locator('#close-hardpoint-import').click();
    assert.equal(await page.locator('#hardpoint-import').isVisible(), false);
    assert.deepEqual(await xyz('uca_front'), [112,-225,-241]);
  });

  scenario('import-pages preserves row assignments across pages and discards the preview on cancel', '/suspension-studio/', async page => {
    await openImport(page);
    const input = page.locator('#hardpoint-rows [data-point="uca_front"][data-axis="0"]');
    const before = await input.inputValue();
    const csv = ['Description,X_axle_local_mm,Y_mm,Z_mm',
      ...Array.from({length:51}, (_, i) => `Survey ${i + 1},${100 + i},-250,-240`),
    ].join('\n');
    await page.locator('#hardpoint-spreadsheet').setInputFiles({name:'survey.csv', mimeType:'text/csv', buffer:Buffer.from(csv)});
    const select = (row, field) => page.locator(`#hardpoint-mapping [data-row="${row}"][data-field="${field}"]`);
    await select(2, 'key').selectOption('uca_front');
    const range = page.locator('#hardpoint-assignment-range');
    const previous = page.locator('#hardpoint-assignment-previous');
    const next = page.locator('#hardpoint-assignment-next');
    assert.equal(await range.innerText(), '1–50 of 51');
    assert.equal(await previous.isDisabled(), true);
    await next.click();
    assert.equal(await range.innerText(), '51–51 of 51');
    assert.equal(await next.isDisabled(), true);
    await select(52, 'axle').selectOption('rear');
    await select(52, 'key').selectOption('uca_front');
    await previous.click();
    assert.equal(await select(2, 'key').inputValue(), 'uca_front');
    assert.equal(await select(2, 'axle').inputValue(), 'front');
    await next.click();
    assert.equal(await select(52, 'key').inputValue(), 'uca_front');
    assert.equal(await select(52, 'axle').inputValue(), 'rear');
    assert.equal(await page.locator('#hardpoint-import-rows tr').count(), 2);
    await page.locator('#cancel-hardpoint-import').click();
    assert.equal(await page.locator('#hardpoint-import').isVisible(), false);
    assert.equal(await input.inputValue(), before);
    await page.locator('#open-hardpoint-import').click();
    assert.equal(await page.locator('#hardpoint-import-rows tr').count(), 0);
    assert.equal(await page.locator('#apply-hardpoint-import').isDisabled(), true);
  });
};
