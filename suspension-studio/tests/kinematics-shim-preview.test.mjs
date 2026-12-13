import test from 'node:test';
import assert from 'node:assert/strict';
import {newDesign} from '../src/model.js';
import {mirrorPoint} from '../src/coordinates.js';
import {completeKinematicsSettings, newKinematicsSettings, validateKinematicsSettings} from '../src/kinematics-settings.js';
import {suspensionPreviewGeometry} from '../src/viewer.js';

test('earlier designs acquire independent per-axle shim inputs without changing the saved design', () => {
  const legacy = newKinematicsSettings();
  for (const axle of Object.values(legacy.axles)) delete axle.camberShim;
  const completed = completeKinematicsSettings(legacy);
  Object.assign(completed.axles.front.camberShim, {enabled:true, referenceThicknessMm:0, fittedThicknessMm:2});
  completed.axles.front.camberShim.faceNormal[1] = -1;
  assert.deepEqual(completed.axles.rear.camberShim, {
    enabled:false, referenceThicknessMm:null, fittedThicknessMm:null, faceNormal:[null,null,null],
  });
  assert.equal(legacy.axles.front.camberShim, undefined);
});

test('fitting a shim requires both measured stacks, a complete nonzero normal and double wishbones', () => {
  const settings = newKinematicsSettings();
  const {axles} = newDesign();
  const check = () => validateKinematicsSettings(settings, axles);
  const shim = settings.axles.front.camberShim;
  shim.enabled = true;
  assert.ok(check().some(x => x.includes('reference shim thickness')));
  assert.ok(check().some(x => x.includes('fitted shim thickness')));
  assert.ok(check().some(x => x.includes('face normal')));
  Object.assign(shim, {referenceThicknessMm:0, fittedThicknessMm:2, faceNormal:[0,null,-1]});
  assert.equal(check().length, 1);
  shim.faceNormal = [0,0,0];
  assert.equal(check().length, 1);
  shim.faceNormal = [0,-1,0];
  assert.deepEqual(check(), []);
  axles.front.topology = 'macpherson';
  assert.ok(check().some(x => x.includes('double wishbone')));
});

test('failed Python corners never redraw static wheels or a reference U-bar at the selected sample', () => {
  const design = newDesign();
  const axle = design.axles.front;
  axle.antiRollBar = {type:'u-bar', enabled:true, points:{bearing:[null,null,null],
    bend:[80,-200,-400], arm_tip:[0,-200,-400], link_pickup:[0,-200,-280]}};
  const context = {activeAxle:'front', wheelbase:design.wheelbase, pythonPose:true};
  const failed = {ok:false, reason:'Measured damper stop'};
  const rightPoints = Object.fromEntries(Object.entries(axle.hardpoints).map(([key,p]) => [key, mirrorPoint(p)]));
  rightPoints.wheel_center[2] -= 5;
  const right = {ok:true, points:rightPoints, spindle:[0,1,0]};
  const partial = suspensionPreviewGeometry(axle, design.wheelDiameter, {ok:false, left:failed, right}, context);
  assert.deepEqual(partial.corners.map(c => c.side), [1]);
  assert.deepEqual(partial.corners[0].points.wheel_center, rightPoints.wheel_center);
  assert.deepEqual(partial.arb.segments, []);
  const blocked = suspensionPreviewGeometry(axle, design.wheelDiameter, {ok:false, left:failed, right:failed}, context);
  assert.deepEqual(blocked.corners, []);
  assert.deepEqual(blocked.arb.points, []);
});
