// Spreadsheet positions use SAE J670 Z-down and millimeters. Convert positions once
// at the editor boundary. Resolve names against the selected axle's actual geometry.
import {clone, hardpointLabel, validateDesign} from './model.js?v=0.4.0';
import {mirrorPoint} from './coordinates.js';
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
  review_note:'review', coordinate_system:'system', coordinatesystem:'system', units:'units', unit:'units', length_unit:'units',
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

// Accept an explicit corner prefix in either order. Fore/aft attachment names
// outside the corner prefix say nothing about the axle or the side of the car.
function surveyLabel(source) {
  const normalized = typeof source === 'string' ? source.trim().toLowerCase().replace(/[^a-z0-9]+/g,' ').trim() : '';
  const match = /^(?:(front|rear) (left|right)|(left|right) (front|rear)) (.+)$/.exec(normalized);
  const body = match?.[5] ?? normalized;
  const arm = /^(uca|lca) (?:inner (front|fore|rear|aft)|(outer))$/.exec(body);
  let key;
  if (arm) {
    const end = arm[2];
    key = arm[1] + '_' + (arm[3] || (end === 'aft' || end === 'rear' ? 'rear' : 'front'));
  }
  const tie = /^(inner|outer) (?:steering|toe)(?: point)?$/.exec(body);
  if (tie) key = 'tie_rod_' + tie[1];
  return {axle:match?.[1] ?? match?.[4], side:match?.[2] ?? match?.[3], body, key};
}

const SKIP = '__skip__';

function allocateRows(design, rows, table, {axle:defaultAxle='', sourceSide='', rowAssignments={}, mapping={}}, result) {
  const targets = new Map(['front','rear'].map(axle => [axle, destinations(design.axles[axle])]));
  const c = table.columns;
  const legacyCounts = new Map();
  for (let i = table.headerIndex + 1; i < rows.length; i++) {
    const cells = rows[i];
    if (cells.every(empty)) continue;
    const row = i + 1;
    const source = typeof cells[c.point] === 'string' ? cells[c.point].trim() : '';
    const survey = surveyLabel(source);
    const edit = Object.hasOwn(rowAssignments,row) ? rowAssignments[row] : {};
    const declaredAxle = c.axle === undefined ? '' : identifier(cells[c.axle]);
    const axle = edit.axle ?? (declaredAxle || survey.axle || (c.axle === undefined ? defaultAxle : ''));
    const side = c.side === undefined ? (survey.side ?? 'left') : identifier(cells[c.side]);
    const target = targets.get(axle);
    const name = identifier(source);
    const autoKey = target?.known.get(name) || target?.known.get(identifier(survey.body))
      || (target?.known.has(survey.key) ? survey.key : '');
    const options = target?.options ?? [];
    const entry = {row, axle, declaredAxle, source, side, key:edit.key ?? autoKey, options, errors:[], excluded:false};
    if (!name) entry.errors.push('Enter a hardpoint name.');
    if (!target) entry.errors.push('Choose a front or rear axle.');
    if (declaredAxle && survey.axle && declaredAxle !== survey.axle && !edit.axle)
      entry.errors.push('The description and Axle column disagree. Choose the target axle for this row.');
    entry.sideIssue = !['left','right'].includes(side) || Boolean(survey.side && survey.side !== side);
    if (entry.sideIssue)
      entry.errors.push('Check the source side in the worksheet or skip this row.');
    else result.sideSelection[side]++;
    // Keep the original unambiguous name-based API for old import callers.
    // New interactive edits are addressed only by their actual worksheet row.
    entry.legacyId = axle + ':' + name;
    legacyCounts.set(entry.legacyId,(legacyCounts.get(entry.legacyId) ?? 0) + 1);
    result.assignments.push(entry);
  }
  const sides = result.sideSelection;
  sides.required = sides.right > 0;
  sides.selected = sides.required ? sourceSide : 'left';
  if (sides.required && !['left','right'].includes(sides.selected)) {
    result.errors.push('Choose the measured side to use for the symmetric suspension.');
    return;
  }

  const claims = new Map();
  let excluded = 0;
  for (const entry of result.assignments) {
    // A mismatched side tag still needs review even if the tag would exclude it.
    if (!entry.sideIssue && entry.side !== sides.selected) {
      entry.excluded = true;
      excluded++;
      continue;
    }
    if (!entry.key && legacyCounts.get(entry.legacyId) === 1 && Object.hasOwn(mapping,entry.legacyId))
      entry.key = mapping[entry.legacyId];
    if (!entry.key || Object.hasOwn(mapping,entry.legacyId))
      result.mappings.push({id:entry.legacyId, source:entry.source, axle:entry.axle,
        options:[...entry.options,{value:SKIP,label:'Skip this source point'}]});
    if (entry.key === SKIP) {entry.errors = []; continue;}
    if (!entry.options.some(o => o.value === entry.key)) {
      entry.errors.push('Choose a hardpoint on this axle or skip this row.');
      continue;
    }
    const id = entry.axle + ':' + entry.key;
    if (!claims.has(id)) claims.set(id,[]);
    claims.get(id).push(entry);
  }
  if (excluded) result.notices.push(`${excluded} ${sides.selected === 'left' ? 'right' : 'left'}-side rows excluded by your source-side choice.`);
  if (sides.selected === 'right') result.notices.push('Right-side positions are reflected into the stored left corner by reversing Y.');
  for (const entries of claims.values()) {
    if (entries.length === 1) continue;
    const {axle,key} = entries[0], label = entries[0].options.find(o=>o.value===key).label;
    const message = `Rows ${entries.map(e=>e.row).join(', ')} use the same destination: ${axle} ${label}. Change an assignment or skip a row.`;
    result.errors.push(message);
    for (const e of entries) e.conflict = message;
  }
}

export function prepareHardpointImport(design, rows, settings={}) {
  const table = inspectHardpointTable(rows);
  const result = {design:null,errors:[...table.errors],points:[],dimensions:[],notices:[],mappings:[],assignments:[],
    sideSelection:{required:false,selected:'',left:0,right:0}};
  if (result.errors.length) return result;
  allocateRows(design,rows,table,settings,result);
  if (result.sideSelection.required && !['left','right'].includes(result.sideSelection.selected)) return result;
  const candidate = clone(design), c = table.columns, mapped = new Set(), pendingAxes = new Map();
  let skipped = 0;
  for (const entry of result.assignments) {
    const {row, source, axle, side, key} = entry;
    if (entry.excluded) continue;
    if (key === SKIP) {skipped++; continue;}
    const cells = rows[row - 1];
    if (c.review !== undefined && typeof cells[c.review] === 'string' && cells[c.review].trim())
      result.notices.push(`Row ${row} (${source}): ${cells[c.review].trim()}`);
    if (entry.errors.length) {
      result.errors.push(...entry.errors.map(e => `Row ${row} (${source}): ${e}`));
      continue;
    }
    if (entry.conflict) continue;
    try {
      if (c.system !== undefined && identifier(cells[c.system]) !== 'sae_j670_z_down') throw new Error('Expected SAE_J670_Z_DOWN coordinates.');
      if (c.units !== undefined && identifier(cells[c.units]) !== 'mm') throw new Error('Expected coordinates in mm.');
      const position = rowPosition(cells,c,settings.frame,axle,candidate.wheelbase);
      const local = side === 'right' ? mirrorPoint(position.local) : position.local;
      const front = side === 'right' ? mirrorPoint(position.front) : position.front;
      const label = entry.options.find(o => o.value === key).label;
      const a = candidate.axles[axle];
      if (key === AXIS_POINT) pendingAxes.set(axle,local);
      else if (key.startsWith('arb.')) {
        if (local[1] > 0) throw new Error(`${source} gives Y = ${local[1]} mm for the stored left U-bar. Check the measured side and Y coordinate or skip this row.`);
        a.antiRollBar ??= newAntiRollBar();
        if (!a.antiRollBar.enabled) result.notices.push(`The ${axle} U-bar will be enabled for the imported ARB points.`);
        a.antiRollBar.enabled = true;
        a.antiRollBar.points[key.slice(4)] = local;
      } else {
        a.hardpoints[key] = local;
        if (key === 'wheel_center') a.track = -2 * local[1];
        if (key === 'tie_rod_inner') a.rackLength = -2 * local[1];
      }
      mapped.add(axle + ':' + key);
      result.points.push({row, axle, key, label, source, front});
    } catch (error) {
      entry.errors.push(error.message);
      result.errors.push(`Row ${row}: ${error.message}`);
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
