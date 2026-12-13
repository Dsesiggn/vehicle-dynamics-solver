import test from 'node:test';
import assert from 'node:assert/strict';
import {newDesign, preset, validateDesign} from '../src/model.js';
import {
  parseHardpointCsv, inspectHardpointTable, prepareHardpointImport, hardpointTemplateCsv,
} from '../src/hardpoint-import.js';

const headers = ['Axle','Side','Hardpoint','X_mm','Y_mm','Z_mm','Coordinate_system','Frame'];
const sae = 'SAE_J670_Z_DOWN';

function localRow(axle, name, point) {
  return [axle, 'left', name, ...point, sae, 'AXLE_LOCAL'];
}

// Exercise the complete 36-row CR26 export vocabulary with synthetic measurements.
// Original vehicle coordinates and survey files are not needed for this test.
const sourceNames = {
  uca_front:'uca_fore', uca_rear:'uca_aft', lca_front:'lca_fore', lca_rear:'lca_aft',
  actuation_outer:'pushrod_outer', rocker_rod:'pushrod_inner',
  rocker_damper:'rocker_spring_pt', damper_top:'spring_chassis_pt',
};
function twoAxleFixture() {
  const design = newDesign();
  design.wheelbase = 1530;
  const rows = [headers];
  for (const [name, axle] of Object.entries(design.axles)) {
    const points = structuredClone(axle.hardpoints);
    points.wheel_center[1] = name==='front' ? -625 : -610;
    points.tie_rod_inner[1] = name==='front' ? -215 : -208;
    for (const [key, coords] of Object.entries(points)) {
      rows.push(localRow(name, sourceNames[key] ?? key, coords));
    }
    const [x,y,z] = points.rocker_pivot;
    rows.push(localRow(name,'rocker_axis_pt',[x-25,y+2,z]));
    rows.push(localRow(name,'arb_pivot',[30,-212,-400]));
    rows.push(localRow(name,'arb_arm_end',[0,-212,-400]));
    rows.push(localRow(name,'arb_drop_top',[0,-212,-455]));
  }
  assert.equal(rows.length,37);
  return {design,rows};
}

function rejected(original, rows, options = {}) {
  const before = structuredClone(original);
  const result = prepareHardpointImport(original,rows,options);
  assert.ok(result.errors.length || result.mappings.length,'an invalid import must explain why it was rejected');
  assert.ok(!result.design,'a rejected import must not expose a committable replacement');
  assert.deepEqual(original,before);
  return result;
}

test('a tagged mixed-axle spreadsheet translates rear front-origin points exactly once', () => {
  const design = newDesign();
  design.wheelbase = 1530;
  const rows = [
    headers,
    ['front','left','UCA fore',127,-260,-264,sae,'FRONT_AXLE'],
    ['rear','left','UCA fore',-1450,-279,-270,sae,'FRONT_AXLE'],
    ['rear','left','wheel_center',-1530,-608,-203,sae,'FRONT_AXLE'],
  ];
  const before = structuredClone(design);
  const result = prepareHardpointImport(design, rows, {axle:'front',frame:'FRONT_AXLE'});
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(result.design.axles.front.hardpoints.uca_front,[127,-260,-264]);
  assert.deepEqual(result.design.axles.rear.hardpoints.uca_front,[80,-279,-270]);
  assert.deepEqual(result.design.axles.rear.hardpoints.wheel_center,[0,-608,-203]);
  assert.equal(result.design.axles.rear.track,1216);
  assert.deepEqual(result.design.axles.front.hardpoints.lca_outer,before.axles.front.hardpoints.lca_outer);
  assert.deepEqual(design,before);
});

test('a point-only table is applied to the explicitly selected axle and frame', () => {
  const design = newDesign();
  const rows = [['Hardpoint','X','Y','Z'],['uca_aft',-1650,-225,-271]];
  rejected(design,rows,{axle:'rear',frame:''});
  const result = prepareHardpointImport(design,rows,{axle:'rear',frame:'FRONT_AXLE'});
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(result.design.axles.rear.hardpoints.uca_rear,[-50,-225,-271]);
  assert.deepEqual(result.design.axles.front,design.axles.front);
});

test('the dual-X conversion table cross-checks the wheelbase before accepting a rear point', () => {
  const design = newDesign();
  design.wheelbase = 1530;
  const header = ['axle','point','source_name','X_vehicle_mm','X_axle_local_mm','Y_mm','Z_mm'];
  const row = ['rear','lca_fore','lca_front',-1451,79,-280,-144];
  const result = prepareHardpointImport(design,[header,row],{axle:'front',frame:'AXLE_LOCAL'});
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(result.design.axles.rear.hardpoints.lca_front,[79,-280,-144]);
  const conflicting=[...row];
  conflicting[3] = -1431;
  rejected(design,[header, row, conflicting]);
  rejected(design,[header, conflicting]);
});

test('right-side, incompatible-topology, duplicate, and invalid rows cannot partially change either axle', () => {
  const design = newDesign();
  const good = localRow('front','wheel_center',[0,-613,-220]);
  const right = localRow('rear','lca_rear',[-125,225,-120]);
  right[1] = 'right';
  const badFrame = localRow('front','tie_rod_outer',[30,-421,-210]);
  badFrame[7] = 'VEHICLE_FRONT_AXLE_WHEEL_CENTER_HEIGHT';
  const badSystem = [...badFrame];
  badSystem[7] = 'AXLE_LOCAL';
  badSystem[6] = 'SAE_Z_UP';
  for (const bad of [
    right, badFrame, badSystem,
    localRow('front','wheel_center',[0,-601,-220]),
    localRow('rear','strut_bottom',[0,-500,-220]),
    localRow('front','lca_fore',[null,-201,-125]),
    localRow('front','lca_fore',[22,'=123+2',-125]),
    localRow('front','lca_fore',['0x12',-201,-125]),
    localRow('rear','wheel_center',[0,-120,-220]),
  ]) rejected(design,[headers,good,bad],{axle:'front',frame:'AXLE_LOCAL'});
});

test('reserved JavaScript property names cannot identify hardpoints or axle objects', () => {
  const design = newDesign();
  for (const name of ['__proto__','constructor','toString']) {
    rejected(design,[headers,localRow('front',name,[2,3,4])],{axle:'front',frame:'AXLE_LOCAL'});
    rejected(design,[headers,localRow(name,'lca_front',[2,3,4])],{axle:'front',frame:'AXLE_LOCAL'});
  }
});

test('a rocker-axis survey point requires its imported pivot and a nonzero direction', () => {
  const design=newDesign();
  const end=localRow('front','rocker_axis_pt',[4,-232,-323]);
  rejected(design,[headers,end],{axle:'front',frame:'AXLE_LOCAL'});
  rejected(design,[headers,end,localRow('front','rocker_pivot',[4,-232,-323])],{axle:'front',frame:'AXLE_LOCAL'});
});

test('CR26-format rows populate both axles, preserve measured rocker direction, and leave unknown bearing coordinates blank', () => {
  const {design,rows}=twoAxleFixture();
  const before=structuredClone(design);
  const settings={axle:'front',frame:'AXLE_LOCAL'};
  const first=prepareHardpointImport(design,rows,settings);
  assert.equal(first.design,null);
  const targets={
    arb_pivot:'arb.bend', rocker_spring_pt:'rocker_damper', spring_chassis_pt:'damper_top',
    arb_drop_top:'arb.link_pickup', arb_arm_end:'arb.arm_tip',
    pushrod_outer:'actuation_outer',pushrod_inner:'rocker_rod',
  };
  const mapping={};
  for(const unresolved of first.mappings) {
    assert.equal(unresolved.id,unresolved.axle+':'+unresolved.source);
    const target=targets[unresolved.source];
    assert.ok(unresolved.options.some(option=>option.value===target),unresolved.id);
    mapping[unresolved.id]=target;
  }
  for (const name of ['front','rear']) {
    assert.equal(mapping[name+':arb_pivot'],'arb.bend');
  }
  // Survey row order has no mechanical significance. Each measured axis point
  // now precedes the pivot needed to recover its direction.
  const result=prepareHardpointImport(design,[headers,...rows.slice(1).reverse()],{...settings,mapping});
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(validateDesign(result.design),[]);
  assert.deepEqual(design,before);
  for (const [name,expectedTrack,expectedRack] of [['front',1250,430],['rear',1220,416]]) {
    const axle=result.design.axles[name];
    assert.equal(axle.track,expectedTrack);
    assert.equal(axle.rackLength,expectedRack);
    assert.deepEqual(result.design.kinematics.axles[name].rockerAxis,[-25,2,0]);
    assert.deepEqual(axle.antiRollBar.points.bend,[30,-212,-400]);
    assert.deepEqual(axle.antiRollBar.points.arm_tip,[0,-212,-400]);
    assert.deepEqual(axle.antiRollBar.points.link_pickup,[0,-212,-455]);
    assert.deepEqual(axle.antiRollBar.points.bearing,[null,null,null]);
    assert.equal(axle.actuationAttachment,design.axles[name].actuationAttachment);
    assert.equal(result.design.kinematics.axles[name].arbAttachment,null);
  }
});

test('CSV header detection accepts a UTF-8 BOM, unescapes quoted metadata, and rejects unfinished quoted rows', () => {
  const input='\uFEFFAxle,Hardpoint,X_mm,Y_mm,Z_mm,Note\r\nfront,"UCA fore",125,-230,-330,"CAD, rev ""B"""\r\n';
  const rows=parseHardpointCsv(input);
  assert.deepEqual(rows[1],['front','UCA fore','125','-230','-330','CAD, rev "B"']);
  const info=inspectHardpointTable(rows);
  assert.deepEqual(info.errors,[]);
  assert.ok(info.hasAxle);
  assert.ok(!info.hasFrame);
  assert.ok(!info.dualX);
  assert.throws(()=>parseHardpointCsv('Point,X,Y,Z\n"uca_fore,2,3,4'));
});

test('missing or duplicate required headers produce diagnostics', () => {
  assert.ok(inspectHardpointTable([['Point','X','Y'],['lca_aft',12,-210]]).errors.length);
  assert.ok(inspectHardpointTable([['Point','X','Y','Z','Y'],['lca_aft',12,-210,-20,-111]]).errors.length);
});

test('Excel formula, error and boolean cells in a coordinate column are rejected before application', () => {
  const design = newDesign();
  for (const cell of [{error:'formula coordinate'},{error:'Excel error value'},true]) {
    rejected(design,[headers,localRow('front','uca_fore',[100,cell,-250])],{axle:'front',frame:'AXLE_LOCAL'});
  }
});

test('an explicit skip may omit a row but cannot produce an empty import', () => {
  const design=newDesign();
  const unknown=localRow('front','unmeasured_fixture_point',[120,-232,-321]);
  const settings={axle:'front',frame:'AXLE_LOCAL',mapping:{'front:unmeasured_fixture_point':'__skip__'}};
  rejected(design,[headers,unknown],settings);
  const result=prepareHardpointImport(design,[headers,unknown,localRow('front','uca_fore',[128,-260,-264])],settings);
  assert.deepEqual(result.errors,[]);
  assert.deepEqual(result.design.axles.front.hardpoints.uca_front,[128,-260,-264]);
});

test('a downloaded template round-trips rear MacPherson and multi-link point sets through the editor frame', () => {
  const designs=[preset('road'),preset('road')];
  designs[0].axles.rear=structuredClone(designs[0].axles.front);
  for(const design of designs) {
    const table=parseHardpointCsv(hardpointTemplateCsv(design,'rear'));
    const info=inspectHardpointTable(table);
    assert.deepEqual(info.errors,[]);
    assert.ok(info.hasAxle && info.hasFrame);
    assert.ok(table.some(row=>row.includes('FRONT_AXLE')));
    const result=prepareHardpointImport(design,table,{axle:'front',frame:'AXLE_LOCAL'});
    assert.deepEqual(result.errors,[]);
    assert.deepEqual(result.design.axles.rear.hardpoints,design.axles.rear.hardpoints);
    assert.deepEqual(result.design.axles.front,design.axles.front);
  }
});
