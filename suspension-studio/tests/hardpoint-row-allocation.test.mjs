import test from 'node:test';
import assert from 'node:assert/strict';
import {newDesign} from '../src/model.js';
import {prepareHardpointImport} from '../src/hardpoint-import.js';

const header = ['Axle','Side','Description','X_mm','Y_mm','Z_mm','Frame'];
const row = (axle, side, description, x, y, z) => [axle,side,description,x,y,z,'FRONT_AXLE'];

function surveyedDesign() {
  const design = newDesign();
  design.wheelbase = 1925.7;
  return design;
}

function preview(design, rows, options = {}) {
  const before = structuredClone(design);
  const result = prepareHardpointImport(design, rows, options);
  assert.deepEqual(design, before, 'Preview must preserve the open design, even on a failed assignment.');
  return result;
}

function xyzNear(actual, expected) {
  expected.forEach((value,index) => assert.ok(Math.abs(actual[index]-value) < 1e-9, `${actual} != ${expected}`));
}

test('four-corner survey chooses one measured side and keeps both axles independent', () => {
  const design = surveyedDesign();
  const rows = [header,
    row('front','left','Front Left LCA Inner Rear',-165,-250,-216),
    row('front','right','Front Right LCA Inner Rear',-166,251,-217),
    row('rear','left','Rear Left LCA Inner Rear',-2010,-219,-271),
    row('rear','right','Right Rear LCA Inner Rear',-2011,221,-273)];
  const pending = preview(design,rows);
  assert.equal(pending.sideSelection.required,true);
  assert.equal(pending.design,null);
  for (const [side,front,rear] of [
    ['left',[-165,-250,-216],[-84.3,-219,-271]],
    ['right',[-166,-251,-217],[-85.3,-221,-273]],
  ]) {
    const result = preview(design,rows,{sourceSide:side});
    assert.deepEqual(result.errors,[]);
    assert.equal(result.assignments.filter(a => a.excluded).length,2);
    xyzNear(result.design.axles.front.hardpoints.lca_rear, front);
    xyzNear(result.design.axles.rear.hardpoints.lca_rear, rear);
  }
});

test('right-only survey needs an explicit choice and reflects ARB and rocker positions consistently', () => {
  const design = surveyedDesign();
  const rows = [header,
    row('rear','right','Rocker pivot',-1900,220,-350),
    row('rear','right','rocker_axis_pt',-1925,222,-349),
    row('rear','right','arb.bend',-1940,212,-280)];
  assert.equal(preview(design,rows).design,null);
  const result = preview(design,rows,{sourceSide:'right'});
  assert.deepEqual(result.errors,[]);
  xyzNear(result.design.axles.rear.hardpoints.rocker_pivot,[25.7,-220,-350]);
  xyzNear(result.design.axles.rear.antiRollBar.points.bend,[-14.3,-212,-280]);
  xyzNear(result.design.kinematics.axles.rear.rockerAxis,[-25,-2,1]);
});

test('duplicate source labels bind to physical worksheet rows, including a blank row and an omitted Axle column', () => {
  const design = surveyedDesign();
  const rows = [['Description','X_mm','Y_mm','Z_mm','Frame'],
    ['terminal A',98,-240,-125,'FRONT_AXLE'], [],
    ['terminal A',-1840,-246,-141,'FRONT_AXLE'],
    ['terminal A',-2020,-214,-143,'FRONT_AXLE']];
  const rowAssignments = {
    2:{axle:'front',key:'lca_front'},4:{axle:'rear',key:'lca_front'},5:{axle:'rear',key:'lca_rear'},
  };
  const result = preview(design,rows,{rowAssignments});
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(result.assignments.map(a=>a.row),[2,4,5]);
  xyzNear(result.design.axles.front.hardpoints.lca_front,[98,-240,-125]);
  xyzNear(result.design.axles.rear.hardpoints.lca_front,[85.7,-246,-141]);
  xyzNear(result.design.axles.rear.hardpoints.lca_rear,[-94.3,-214,-143]);
});

test('collision diagnostics identify both actual rows while retaining their destinations, until correction or skip', () => {
  const design = surveyedDesign();
  const rows = [header,
    row('front','left','UCA fore',51,-300,-397),
    row('rear','left','Rear Left UCA Inner Front',-1749,-274,-427),
    row('rear','left','Left Rear UCA Inner Rear',-2086,-274,-415)];
  const collided = preview(design,rows,{rowAssignments:{4:{key:'uca_front'}}});
  assert.equal(collided.design,null);
  assert.equal(collided.assignments.find(a=>a.row===3).key,'uca_front');
  assert.equal(collided.assignments.find(a=>a.row===4).key,'uca_front');
  const collision = collided.errors.join(' ');
  assert.match(collision,/\b3\b/);
  assert.match(collision,/\b4\b/);
  for (const key of ['uca_rear','__skip__']) {
    const resolved = preview(design,rows,{rowAssignments:{4:{key}}});
    assert.deepEqual(resolved.errors,[]);
    xyzNear(resolved.design.axles.front.hardpoints.uca_front,[51,-300,-397]);
    xyzNear(resolved.design.axles.rear.hardpoints.uca_front,[176.7,-274,-427]);
    xyzNear(resolved.design.axles.rear.hardpoints.uca_rear,
      key==='uca_rear'?[-160.3,-274,-415]:design.axles.rear.hardpoints.uca_rear);
  }
});

test('manual axle override translates from the front datum exactly once and updates that axle’s rack width', () => {
  const design = surveyedDesign();
  const rows = [header,
    row('front','left','tie_rod_inner',-2040,-218.65,-270.5),
    row('front','left','tie_rod_inner',-57,-228.24,-244)];
  const result = preview(design,rows,{rowAssignments:{2:{axle:'rear',key:'tie_rod_inner'}}});
  assert.deepEqual(result.errors,[]);
  xyzNear(result.design.axles.rear.hardpoints.tie_rod_inner,[-114.3,-218.65,-270.5]);
  assert.equal(result.design.axles.front.rackLength,456.48);
  assert.equal(result.design.axles.rear.rackLength,437.3);
});

test('a right-side survey note is retained and a reflected ARB point on the wrong side blocks the batch', () => {
  const design = surveyedDesign();
  const note = 'Check this photographed right-side pickup against the survey.';
  const rows = [[...header,'Review_note'],
    [...row('front','right','arb.link_pickup',60,-485,-180),note],
    [...row('rear','right','tie_rod_outer',-2013,560,-219),'']];
  const result = preview(design,rows,{sourceSide:'right'});
  assert.equal(result.design,null);
  assert.ok(result.notices.some(message => message.includes(note)));
  assert.match(result.errors.join(' '),/Row 2.*Y.*485/);
  const reduced = preview(design,rows,{sourceSide:'right',rowAssignments:{2:{key:'__skip__'}}});
  assert.deepEqual(reduced.errors,[]);
  xyzNear(reduced.design.axles.rear.hardpoints.tie_rod_outer,[-87.3,-560,-219]);
});

test('contradictory source-side metadata on an excluded corner requires correction or an explicit skip', () => {
  const design = surveyedDesign();
  const rows = [header,
    row('front','left','Front Left UCA Outer',-22,-520,-398),
    row('rear','right','Rear Left UCA Inner Rear',-2086,274,-415),
    row('rear','right','Rear Right UCA Outer',-1903,522,-392)];
  const blocked = preview(design,rows,{sourceSide:'left'});
  assert.equal(blocked.design,null);
  assert.match(blocked.errors.join(' '),/Row 3.*side/i);
  assert.equal(blocked.assignments.find(entry=>entry.row===3).excluded,false);
  const result = preview(design,rows,{sourceSide:'left',rowAssignments:{3:{key:'__skip__'}}});
  assert.deepEqual(result.errors,[]);
  xyzNear(result.design.axles.front.hardpoints.uca_outer,[-22,-520,-398]);
  assert.deepEqual(result.design.axles.rear,design.axles.rear);
});
