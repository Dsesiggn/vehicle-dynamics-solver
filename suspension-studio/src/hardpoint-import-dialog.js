import {hardpointTemplateCsv, inspectHardpointTable, parseHardpointCsv, prepareHardpointImport} from './hardpoint-import.js?v=0.4.2';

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
  const sourceSide = byId('hardpoint-source-side');
  const target = byId('hardpoint-target');
  const mappingFields = byId('hardpoint-mapping');
  const status = byId('hardpoint-import-status');
  const applyButton = byId('apply-hardpoint-import');
  let generation = 0, workbook = null, rows = null;
  let rowAssignments = Object.create(null), page = 0;
  const pageSize = 50;

  function clearSheet() {
    rows = null;
    rowAssignments = Object.create(null);
    page = 0;
    frame.value = '';
    sourceSide.value = '';
    target.value = getAxle();
    byId('hardpoint-source-frame-field').hidden = true;
    byId('hardpoint-target-field').hidden = true;
    byId('hardpoint-source-side-field').hidden = true;
    byId('hardpoint-assignments').hidden = true;
    byId('hardpoint-excluded').hidden = true;
    byId('hardpoint-excluded').open = false;
    byId('hardpoint-import-preview').hidden = true;
    byId('hardpoint-import-rows').replaceChildren();
    mappingFields.replaceChildren();
    showList(byId('hardpoint-import-notes'), []);
    showList(byId('hardpoint-import-errors'), []);
    status.textContent = '';
    applyButton.disabled = true;
  }

  function rowSelect(cell, entry, field, label) {
    const select = document.createElement('select');
    select.dataset.row = String(entry.row);
    select.dataset.field = field;
    select.setAttribute('aria-label', `Row ${entry.row}, ${entry.source}, ${label}`);
    cell.append(select);
    return select;
  }

  function setMappingFields(assignments) {
    const included = assignments.filter(entry => !entry.excluded);
    const occupied = new Map();
    for (const entry of included) {
      if (!entry.axle || !entry.key || entry.key === '__skip__') continue;
      const dest = entry.axle + ':' + entry.key;
      if (!occupied.has(dest)) occupied.set(dest, []);
      occupied.get(dest).push(entry.row);
    }
    const previous = document.activeElement?.dataset;
    const fragment = document.createDocumentFragment();
    let restoreFocus;
    page = Math.max(0, Math.min(page, Math.ceil(included.length / pageSize) - 1));
    const start = page * pageSize;
    const end = Math.min(start + pageSize, included.length);
    for (const entry of included.slice(start, end)) {
      const tr = document.createElement('tr');
      tr.insertCell().textContent = entry.row;
      tr.insertCell().textContent = entry.source;
      const axle = rowSelect(tr.insertCell(), entry, 'axle', 'target axle');
      axle.add(new Option('Choose axle', ''));
      axle.add(new Option('Front', 'front'));
      axle.add(new Option('Rear', 'rear'));
      axle.value = entry.axle || '';
      const key = rowSelect(tr.insertCell(), entry, 'key', 'Studio hardpoint');
      key.add(new Option('Choose hardpoint', ''));
      for (const option of entry.options) {
        const other = occupied.get(entry.axle + ':' + option.value)?.filter(row => row !== entry.row);
        const hint = other?.length ? ` · also row ${other.slice(0, 2).join(', ')}${other.length > 2 ? '…' : ''}` : '';
        key.add(new Option(option.label + hint, option.value));
      }
      if (!entry.options.some(option => option.value === '__skip__')) key.add(new Option('Skip this row', '__skip__'));
      key.value = entry.key || '';
      if (entry.key && !key.value) {
        key.add(new Option(`${entry.key} · unavailable on this axle`, entry.key));
        key.value = entry.key;
      }
      if (entry.conflict || entry.errors?.length) {
        key.setAttribute('aria-invalid', 'true');
        key.title = entry.conflict || entry.errors.join(' ');
      }
      if (previous?.row === String(entry.row)) restoreFocus = previous.field === 'axle' ? axle : key;
      fragment.append(tr);
    }
    mappingFields.replaceChildren(fragment);
    restoreFocus?.focus({preventScroll:true});
    byId('hardpoint-assignments').hidden = included.length === 0;
    byId('hardpoint-assignment-pages').hidden = included.length <= pageSize;
    byId('hardpoint-assignment-range').textContent = `${start + 1}–${end} of ${included.length}`;
    byId('hardpoint-assignment-previous').disabled = start === 0;
    byId('hardpoint-assignment-next').disabled = end >= included.length;
    const excluded = assignments.filter(entry => entry.excluded);
    const detail = byId('hardpoint-excluded');
    detail.hidden = excluded.length === 0;
    detail.querySelector('summary').textContent = `Excluded source rows (${excluded.length})`;
    showList(detail.querySelector('ul'), excluded.map(entry => `Row ${entry.row} · ${entry.source} · ${entry.side}`));
  }

  function prepare() {
    return prepareHardpointImport(getDesign(), rows, {axle:target.value, frame:frame.value, sourceSide:sourceSide.value, rowAssignments});
  }

  function renderPreview() {
    if (!rows) return;
    const metadata = inspectHardpointTable(rows);
    byId('hardpoint-target-field').hidden = metadata.hasAxle || metadata.errors.length > 0;
    const needsOrigin = !metadata.hasFrame && !metadata.dualX && !metadata.errors.length;
    byId('hardpoint-source-frame-field').hidden = !needsOrigin;
    if (needsOrigin && !frame.value) {
      applyButton.disabled = true;
      setMappingFields([]);
      byId('hardpoint-source-side-field').hidden = true;
      showList(byId('hardpoint-import-notes'), []);
      showList(byId('hardpoint-import-errors'), []);
      byId('hardpoint-import-preview').hidden = true;
      status.textContent = 'Choose the file’s coordinate origin to preview the points.';
      return;
    }
    const preview = prepare();
    const side = preview.sideSelection;
    byId('hardpoint-source-side-field').hidden = !side?.required;
    if (side?.required) {
      for (const option of sourceSide.options) {
        if (!option.value) continue;
        const count = side[option.value];
        option.textContent = `${option.value === 'left' ? 'Use left' : 'Use right · mirror Y'} (${count} rows)`;
        option.disabled = count === 0;
      }
    }
    const issue = pendingIssue();
    const errors = issue ? [...preview.errors, issue] : preview.errors;
    setMappingFields(side?.required && !sourceSide.value ? [] : preview.assignments);
    showList(byId('hardpoint-import-errors'), errors);
    const changes = preview.dimensions.map(d => `${axleName(d.axle)} ${d.label} · ${Number(d.before.toFixed(4))} → ${Number(d.after.toFixed(4))} mm`);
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
  sourceSide.addEventListener('change', () => { page = 0; renderPreview(); });
  frame.addEventListener('change', renderPreview);
  target.addEventListener('change', renderPreview);
  mappingFields.addEventListener('change', event => {
    const {row, field} = event.target.dataset;
    if (!row || !['axle','key'].includes(field)) return;
    rowAssignments[row] ??= {};
    rowAssignments[row][field] = event.target.value;
    renderPreview();
  });
  byId('hardpoint-assignment-previous').addEventListener('click', () => { page--; renderPreview(); });
  byId('hardpoint-assignment-next').addEventListener('click', () => { page++; renderPreview(); });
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
