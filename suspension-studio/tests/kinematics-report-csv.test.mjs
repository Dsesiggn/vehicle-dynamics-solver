import test from 'node:test';
import assert from 'node:assert/strict';
import {parseHardpointCsv} from '../src/hardpoint-import.js';
import {exportKinematicsReportCsv} from '../src/kinematics-report-csv.js';

test('the comparison CSV round-trips numbers, blanks, diagnostics, scope and sample identity', () => {
  const cell = (value, reason, source) => ({value, reason, source});
  const report = {mode: 'roll', index: 1, input: -1.5, inputUnit: 'deg', side: 'right', groups: [
    {title: 'Wheel orientation', rows: [{label: 'Toe, chassis', unit: 'deg', basis: 'Selected position',
      front: cell(-0.0000034567891011, '', 'front.right.toe'), rear: cell(null, 'Missing "rear" input', 'rear.right.toe')}]},
    {title: 'Vehicle', rows: [{label: 'Roll axis', unit: 'deg', basis: 'Selected position',
      vehicle: cell(0, '', 'vehicle.rollAxis')}]},
  ]};
  const csv = exportKinematicsReportCsv(report, {Design: '  =test,"LF"\nnext'});
  assert.ok(csv.startsWith('\uFEFFGroup,'));
  const [header, first, second] = parseHardpointCsv(csv);
  assert.equal(header.length, new Set(header).size);
  assert.equal(first.length, header.length);
  assert.equal(second.length, header.length);
  const at = (row, key) => row[header.indexOf(key)];
  assert.equal(Number(at(first, 'Front Axle')), report.groups[0].rows[0].front.value);
  assert.equal(at(first, 'Rear Axle'), '');
  assert.equal(at(first, 'Rear reason'), 'Missing "rear" input');
  assert.equal(at(first, 'Front source'), 'front.right.toe');
  assert.equal(at(first, 'Vehicle'), '');
  assert.equal(at(second, 'Vehicle'), '0');
  assert.equal(at(second, 'Front Axle'), '');
  assert.equal(at(second, 'Mode'), 'roll');
  assert.equal(at(second, 'Sample'), '2');
  assert.equal(at(second, 'Selected input'), '-1.5');
  assert.equal(at(second, 'Side'), 'right');
  assert.equal(at(second, 'Design'), '\'  =test,"LF"\nnext');
  assert.ok(csv.endsWith('\r\n'));
});
