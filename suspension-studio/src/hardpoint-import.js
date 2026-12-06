// Spreadsheet positions use SAE J670 Z-down and millimeters. Convert positions once
// at the editor boundary. Resolve names against the selected axle's actual geometry.
import {clone, hardpointLabel, validateDesign} from './model.js?v=0.4.0';
import {ARB_POINTS, newAntiRollBar} from './arb.js?v=0.2.7';
import {axlePointToFront, frontPointToAxle} from './coordinate-frames.js?v=0.2.11';
import {completeKinematicsSettings} from './kinematics-settings.js?v=0.4.0';

const MAX_ROWS = 5000;
const MAX_COLUMNS = 256;
const empty = value => value == null || typeof value === 'string' && value.trim() === '';
const identifier = value => typeof value === 'string'
  ? value.trim().toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_+|_+$/g, '') : '';
const arbName = key => 'arb.' + key;
const AXIS_POINT = 'rocker_axis_pt';

export function parseHardpointCsv(text) {
  if (typeof text !== 'string' || text.length > 2 * 1024 * 1024)
    throw new Error('Choose a CSV file up to 2 MiB.');
  text = text.replace(/^\uFEFF/, '');
  const rows = [];
  let row = [], field = '', quoted = false, closed = false;
  function endField() {
    if (row.length >= MAX_COLUMNS) throw new Error('A hardpoint table can have at most 256 columns.');
    row.push(field);
    field = '';
    closed = false;
  }
  function endRow() {
    endField();
    if (rows.length >= MAX_ROWS) throw new Error('A hardpoint table can have at most 5,000 rows.');
    rows.push(row);
    row = [];
  }
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if (quoted) {
      if (c !== '"') field += c;
      else if (text[i + 1] === '"') { field += '"'; i++; }
      else { quoted = false; closed = true; }
    } else if (c === ',') endField();
    else if (c === '\r' || c === '\n') {
      if (c === '\r' && text[i + 1] === '\n') i++;
      endRow();
    } else if (c === '"' && !field && !closed) quoted = true;
    else if (closed || c === '"') throw new Error(`Row ${rows.length + 1} contains invalid CSV quoting.`);
    else field += c;
  }
  if (quoted) throw new Error('The CSV ends inside a quoted field.');
  if (field || row.length || closed) endRow();
  return rows;
}

const HEADERS = new Map(Object.entries({
  hardpoint:'point', point:'point', name:'point', key:'point', description:'point', hardpoint_name:'point',
  axle:'axle', side:'side', frame:'frame', hardpoint_frame:'frame', coordinate_frame:'frame',
  coordinate_system:'system', coordinatesystem:'system', units:'units', unit:'units', length_unit:'units',
  x:'x', x_mm:'x', x_vehicle_mm:'frontX', x_axle_local_mm:'localX', y:'y', y_mm:'y', z:'z', z_mm:'z'
}));

export function inspectHardpointTable(rows) {
  const errors = [], columns = {};
  const headerIndex = Array.isArray(rows) ? rows.findIndex(row => Array.isArray(row) && row.some(v => !empty(v))) : -1;
  if (headerIndex < 0) errors.push('The selected table is empty.');
  else if (rows.length > MAX_ROWS || rows.some(row => !Array.isArray(row) || row.length > MAX_COLUMNS))
    errors.push('Use a table with at most 5,000 rows and 256 columns.');
  else {
    rows[headerIndex].forEach((heading, index) => {
      const key = HEADERS.get(identifier(heading));
      if (!key) return;
      if (Object.hasOwn(columns, key)) errors.push(`The header includes multiple ${key} columns.`);
      columns[key] = index;
    });
    for (const key of ['point','y','z']) if (!Object.hasOwn(columns, key))
      errors.push(`Missing ${key === 'point' ? 'Hardpoint' : key.toUpperCase()} column.`);
    if ([columns.x, columns.frontX, columns.localX].every(v => v === undefined))
      errors.push('Missing X column. Use X_mm, X_vehicle_mm or X_axle_local_mm.');
    if (columns.x !== undefined && (columns.frontX !== undefined || columns.localX !== undefined))
      errors.push('Use X_mm or named frame columns in the same table. The file declares both.');
  }
  return {headerIndex, columns, hasAxle:columns.axle !== undefined,
    hasFrame:[columns.frame, columns.frontX, columns.localX].some(i => i !== undefined),
    dualX:columns.frontX !== undefined && columns.localX !== undefined, errors};
}

const FRAMES = new Map([['axle_local','AXLE_LOCAL'], ['front_axle','FRONT_AXLE'],
  ['vehicle_front_axle_ground','FRONT_AXLE']]);
const NUMBER = /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?$/i;
function coordinate(value, axis) {
  if (typeof value === 'string' && NUMBER.test(value.trim())) value = Number(value.trim());
  if (!Number.isFinite(value))
    throw new Error(`${axis} must be a finite numeric value in mm.${value?.error ? ' ' + value.error : ''}`);
  return value;
}

function rowPosition(row, c, fallbackFrame, axle, wheelbase) {
  const fixedFrame = c.localX !== undefined ? 'AXLE_LOCAL' : c.frontX !== undefined ? 'FRONT_AXLE' : '';
  const declared = c.frame === undefined ? '' : FRAMES.get(identifier(row[c.frame]));
  if (c.frame !== undefined && !declared) throw new Error('Frame must identify the axle-local or front-axle ground origin.');
  if (fixedFrame && declared && !(c.frontX !== undefined && c.localX !== undefined) && fixedFrame !== declared)
    throw new Error('The X column and Frame column declare different origins.');
  const frame = fixedFrame || declared || fallbackFrame;
  if (!['AXLE_LOCAL','FRONT_AXLE'].includes(frame)) throw new Error('Choose the coordinate origin used in this file.');
  const p = [coordinate(row[c.localX ?? c.frontX ?? c.x], 'X'), coordinate(row[c.y], 'Y'), coordinate(row[c.z], 'Z')];
  const local = frame === 'AXLE_LOCAL' ? p : frontPointToAxle(p, axle, wheelbase);
  const front = axlePointToFront(local, axle, wheelbase);
  if (c.frontX !== undefined && c.localX !== undefined && Math.abs(coordinate(row[c.frontX], 'Vehicle X') - front[0]) > 1e-6)
    throw new Error(`Vehicle and axle-local X disagree with the design wheelbase of ${wheelbase} mm.`);
  if (local.some(x => Math.abs(x) > 10000)) throw new Error('Axle-local coordinates exceed the Studio limit of ±10,000 mm.');
  return {local, front};
}

function destinations(axle) {
  const options = Object.keys(axle.hardpoints).map(value => ({value, label:hardpointLabel(value)}));
  if (Object.hasOwn(axle.hardpoints, 'rocker_pivot')) options.push({value:AXIS_POINT, label:'Rocker axis · second point'});
  for (const {key, label} of ARB_POINTS) options.push({value:arbName(key), label:'ARB · ' + label});
  const known = new Map();
  for (const {value, label} of options) {
    known.set(identifier(value), value);
    known.set(identifier(label), value);
  }
  for (const {key,label} of ARB_POINTS) {
    known.set(identifier(label), arbName(key));
    known.set(key, arbName(key));
  }
  // Match physical rod ends only when the axle uses that type of rod.
  if (['pushrod','pullrod'].includes(axle.actuation)) {
    known.set(axle.actuation + '_outer', 'actuation_outer');
    known.set(axle.actuation + '_inner', 'rocker_rod');
  }
  known.set('arb_drop_top', arbName('link_pickup'));
  known.set('arb_arm_end', arbName('arm_tip'));
  // A pivot may denote a bend or bearing. A spring eye need not be a damper eye.
  // These labels, and any unrecognized labels, require explicit user mapping.
  return {options, known};
}

export function prepareHardpointImport(design, rows, {axle:targetAxle='', frame='', mapping={}}={}) {
  const table = inspectHardpointTable(rows);
  const result = {design:null, errors:[...table.errors], points:[], dimensions:[], notices:[], mappings:[]};
  if (result.errors.length) return result;
  const candidate = clone(design);
  const c = table.columns, targets = new Map(), mapped = new Set(), pendingAxes = new Map();
  const rawLabels = new Set();
  for (const name of ['front','rear']) targets.set(name, destinations(candidate.axles[name]));
  let skipped = 0;
  for (let i = table.headerIndex + 1; i < rows.length; i++) {
    const row = rows[i];
    if (row.every(empty)) continue;
    try {
      const axle = c.axle === undefined ? targetAxle : identifier(row[c.axle]);
      if (!targets.has(axle)) throw new Error('Choose a front or rear axle or supply it in the Axle column.');
      if (c.side !== undefined && identifier(row[c.side]) !== 'left') throw new Error('Studio stores left-side geometry. Supply left-side rows.');
      if (c.system !== undefined && identifier(row[c.system]) !== 'sae_j670_z_down') throw new Error('Expected SAE_J670_Z_DOWN coordinates.');
      if (c.units !== undefined && identifier(row[c.units]) !== 'mm') throw new Error('Expected coordinates in mm.');
      const source = row[c.point], name = identifier(source);
      if (!name) throw new Error('Enter a hardpoint name.');
      const id = axle + ':' + name;
      if (rawLabels.has(id)) throw new Error(`Duplicate source hardpoint “${source}” on the ${axle} axle.`);
      rawLabels.add(id);
      const {options,known} = targets.get(axle);
      let key = known.get(name);
      if (!key) {
        result.mappings.push({id, source, axle, options:[...options, {value:'__skip__', label:'Skip this source point'}]});
        key = Object.hasOwn(mapping,id) ? mapping[id] : '';
        if (key === '__skip__') { skipped++; continue; }
        if (!options.some(o => o.value === key)) throw new Error(`Choose a destination for “${source}” on the ${axle} axle, or explicitly skip it.`);
      }
      const dest = axle + ':' + key;
      if (mapped.has(dest)) throw new Error(`Two rows map to ${axle} ${key}. Each destination must be unique.`);
      const {local,front} = rowPosition(row,c,frame,axle,candidate.wheelbase);
      const label = options.find(o => o.value === key).label;
      const a = candidate.axles[axle];
      if (key === AXIS_POINT) pendingAxes.set(axle,local);
      else if (key.startsWith('arb.')) {
        a.antiRollBar ??= newAntiRollBar();
        if (!a.antiRollBar.enabled) result.notices.push(`The ${axle} U-bar will be enabled for the imported ARB points.`);
        a.antiRollBar.enabled = true;
        a.antiRollBar.points[key.slice(4)] = local;
      } else {
        a.hardpoints[key] = local;
        if (key === 'wheel_center') a.track = -2 * local[1];
        if (key === 'tie_rod_inner') a.rackLength = -2 * local[1];
      }
      mapped.add(dest);
      result.points.push({row:i + 1, axle, key, label, source, front});
    } catch (error) {
      result.errors.push(`Row ${i + 1}: ${error.message}`);
    }
  }
  if (skipped) result.notices.push(`${skipped} source row(s) explicitly skipped.`);
  for (const [name,end] of pendingAxes) {
    if (!mapped.has(name + ':rocker_pivot')) {
      result.errors.push(`Include the measured ${name} rocker pivot in the same sheet as its axis point.`);
      continue;
    }
    const pivot = candidate.axles[name].hardpoints.rocker_pivot;
    const direction = end.map((value,i) => value - pivot[i]);
    if (direction.every(x => x === 0)) { result.errors.push(`The ${name} rocker axis point coincides with its pivot.`); continue; }
    candidate.kinematics = completeKinematicsSettings(candidate.kinematics);
    candidate.kinematics.axles[name].rockerAxis = direction;
    result.notices.push(`${name} rocker axis direction = axis point − pivot = [${direction.map(x=>Number(x.toPrecision(8))).join(', ')}].`);
  }
  for (const name of ['front','rear']) for (const [key,label] of [['track','Track width'],['rackLength','Rack length']]) {
    const before = design.axles[name][key], after = candidate.axles[name][key];
    if (before !== after) result.dimensions.push({axle:name,label,before,after});
  }
  if (result.points.some(point => point.axle === 'rear')) {
    result.notices.push(`Rear coordinates are shown with the current design wheelbase of ${design.wheelbase} mm.`);
  }
  if (!result.points.length && !result.errors.length) result.errors.push('The sheet has no hardpoints to import.');
  if (!result.errors.length) result.errors.push(...validateDesign(candidate));
  if (!result.errors.length) result.design = candidate;
  return result;
}

export function hardpointTemplateCsv(design, axle) {
  const a = design.axles[axle], lines = [['Axle','Side','Hardpoint','X_mm','Y_mm','Z_mm','Coordinate_system','Frame']];
  function add(key, local) {
    lines.push([axle,'left',key,...axlePointToFront(local,axle,design.wheelbase),'SAE_J670_Z_DOWN','FRONT_AXLE']);
  }
  for (const [key, p] of Object.entries(a.hardpoints)) add(hardpointLabel(key),p);
  for (const {key} of ARB_POINTS) {
    const p = a.antiRollBar?.points?.[key];
    if (a.antiRollBar?.enabled && p?.every(Number.isFinite)) add(arbName(key),p);
  }
  return lines.map(row => row.join(',')).join('\r\n') + '\r\n';
}
