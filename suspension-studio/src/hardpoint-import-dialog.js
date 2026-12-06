import {hardpointTemplateCsv, inspectHardpointTable, parseHardpointCsv, prepareHardpointImport} from './hardpoint-import.js?v=0.4.1';

const byId = id => document.getElementById(id);
const axleName = axle => axle === 'front' ? 'Front' : 'Rear';
const formatMm = value => Number.isFinite(value) ? String(value) : '—';

function showList(element, messages) {
  element.replaceChildren(...messages.map(message => {
    const item = document.createElement('li');
    item.textContent = message;
    return item;
  }));
  element.hidden = !messages.length;
}

export function attachHardpointImport({getDesign, getAxle, pendingIssue, apply}) {
  const dialog = byId('hardpoint-import');
  const fileInput = byId('hardpoint-spreadsheet');
  const sheet = byId('hardpoint-sheet');
  const frame = byId('hardpoint-source-frame');
  const target = byId('hardpoint-target');
  const mappingFields = byId('hardpoint-mapping');
  const status = byId('hardpoint-import-status');
  const applyButton = byId('apply-hardpoint-import');
  let generation = 0, workbook = null, rows = null, mapping = Object.create(null);

  function clearSheet() {
    rows = null;
    mapping = Object.create(null);
    frame.value = '';
    target.value = getAxle();
    byId('hardpoint-source-frame-field').hidden = true;
    byId('hardpoint-target-field').hidden = true;
    byId('hardpoint-import-preview').hidden = true;
    byId('hardpoint-import-rows').replaceChildren();
    mappingFields.replaceChildren();
    showList(byId('hardpoint-import-notes'), []);
    showList(byId('hardpoint-import-errors'), []);
    status.textContent = '';
    applyButton.disabled = true;
  }

  function setMappingFields(mappings) {
    // Keep focus when a choice updates the preview.
    const previous = document.activeElement?.dataset.mapping;
    mappingFields.replaceChildren();
    for (const entry of mappings) {
      const label = document.createElement('label');
      label.className = 'field';
      label.append(`${axleName(entry.axle)} · ${entry.source}`);
      const select = document.createElement('select');
      select.dataset.mapping = entry.id;
      select.add(new Option('Choose destination', ''));
      for (const option of entry.options) select.add(new Option(option.label, option.value));
      select.value = mapping[entry.id] || '';
      label.append(select);
      mappingFields.append(label);
      if (entry.id === previous) select.focus({preventScroll:true});
    }
  }

  function prepare() {
    return prepareHardpointImport(getDesign(), rows, {axle:target.value, frame:frame.value, mapping});
  }

  function renderPreview() {
    if (!rows) return;
    const metadata = inspectHardpointTable(rows);
    byId('hardpoint-target-field').hidden = metadata.hasAxle || metadata.errors.length > 0;
    const needsOrigin = !metadata.hasFrame && !metadata.dualX && !metadata.errors.length;
    byId('hardpoint-source-frame-field').hidden = !needsOrigin;
    if (needsOrigin && !frame.value) {
      applyButton.disabled = true;
      mappingFields.replaceChildren();
      showList(byId('hardpoint-import-notes'), []);
      showList(byId('hardpoint-import-errors'), []);
      byId('hardpoint-import-preview').hidden = true;
      status.textContent = 'Choose the file’s coordinate origin to preview the points.';
      return;
    }
    const preview = prepare();
    const issue = pendingIssue();
    const errors = issue ? [...preview.errors, issue] : preview.errors;
    setMappingFields(preview.mappings);
    showList(byId('hardpoint-import-errors'), errors);
    const changes = preview.dimensions.map(d => `${axleName(d.axle)} ${d.label} · ${formatMm(d.before)} → ${formatMm(d.after)} mm`);
    showList(byId('hardpoint-import-notes'), [...preview.notices, ...changes]);
    const body = byId('hardpoint-import-rows');
    body.replaceChildren();
    for (const point of preview.points) {
      const row = body.insertRow();
      for (const text of [axleName(point.axle), point.label, ...point.front.map(formatMm)]) {
        row.insertCell().textContent = text;
      }
    }
    byId('hardpoint-import-preview').hidden = !preview.points.length;
    const count = preview.points.length;
    status.textContent = count ? `${count} hardpoint${count === 1 ? '' : 's'} in preview.` : '';
    applyButton.disabled = !preview.design || !count || errors.length > 0;
  }

  function showError(error) {
    clearSheet();
    showList(byId('hardpoint-import-errors'), [error.message || String(error)]);
  }

  async function readSheet() {
    const revision = ++generation;
    clearSheet();
    if (!sheet.value) return;
    status.textContent = 'Reading worksheet…';
    try {
      const selected = await workbook.readSheet(sheet.value);
      if (generation !== revision) return;
      rows = selected;
      renderPreview();
    } catch (error) {
      if (generation === revision) showError(error);
    }
  }

  async function readFile() {
    const revision = ++generation;
    clearSheet();
    workbook = null;
    sheet.replaceChildren();
    byId('hardpoint-sheet-field').hidden = true;
    const file = fileInput.files[0];
    if (!file) return;
    status.textContent = 'Reading spreadsheet…';
    try {
      if (/\.xlsx$/i.test(file.name)) {
        const {openHardpointWorkbook} = await import('./hardpoint-workbook.js?v=0.4.1');
        const opened = await openHardpointWorkbook(file);
        if (generation !== revision) return;
        workbook = opened;
        const names = workbook.sheetNames;
        if (!names.length) throw new Error('This workbook contains no available worksheets.');
        if (names.length > 1) sheet.add(new Option('Select worksheet', ''));
        for (const name of names) sheet.add(new Option(name, name));
        byId('hardpoint-sheet-field').hidden = names.length === 1;
        if (names.length === 1) await readSheet();
        else status.textContent = 'Select the worksheet containing your hardpoints.';
      } else if (/\.csv$/i.test(file.name)) {
        if (file.size > 2 * 1024 * 1024) throw new Error('Choose a CSV under 2 MiB.');
        const content = await file.text();
        if (generation !== revision) return;
        rows = parseHardpointCsv(content);
        renderPreview();
      } else {
        throw new Error('Choose an Excel workbook (.xlsx) or a comma-separated file (.csv).');
      }
    } catch (error) {
      if (generation === revision) showError(error);
    }
  }

  byId('open-hardpoint-import').addEventListener('click', () => {
    generation++;
    workbook = null;
    fileInput.value = '';
    sheet.replaceChildren();
    byId('hardpoint-sheet-field').hidden = true;
    clearSheet();
    dialog.showModal();
  });
  byId('close-hardpoint-import').addEventListener('click', () => dialog.close());
  byId('cancel-hardpoint-import').addEventListener('click', () => dialog.close());
  dialog.addEventListener('close', () => { generation++; });
  fileInput.addEventListener('change', readFile);
  sheet.addEventListener('change', readSheet);
  frame.addEventListener('change', renderPreview);
  target.addEventListener('change', renderPreview);
  mappingFields.addEventListener('change', event => {
    const id = event.target.dataset.mapping;
    if (!id) return;
    mapping[id] = event.target.value;
    renderPreview();
  });
  applyButton.addEventListener('click', () => {
    if (!rows || applyButton.disabled) return;
    const preview = prepare();
    if (!preview.design || preview.errors.length || pendingIssue()) { renderPreview(); return; }
    apply(preview);
    dialog.close();
  });
  byId('hardpoint-template').addEventListener('click', () => {
    const axle = getAxle();
    const blob = new Blob([hardpointTemplateCsv(getDesign(), axle)], {type:'text/csv;charset=utf-8'});
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = `${axle}-hardpoints.csv`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
}
