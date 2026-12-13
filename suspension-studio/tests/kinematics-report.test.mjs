import test from 'node:test';
import assert from 'node:assert/strict';
import {buildKinematicsReport} from '../src/kinematics-report.js';

const close = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-10, actual + ' differs from ' + expected);
const find = (report, id) => report.groups.flatMap(group => group.rows).find(row => row.id === id);
const options = {side: 'left', index: 1};
const metrics = [
  ['toe','deg','Alignment'], ['camber','deg','Alignment'], ['camberFrontView','deg','Alignment'],
  ['caster','deg','Steering'], ['wheelX','mm','Dimensions'], ['wheelY','mm','Dimensions'], ['wheelZ','mm','Dimensions'],
  ['contactY','mm','Dimensions'], ['contactZ','mm','Dimensions'], ['compression','mm','Actuation'],
  ['motionRatio','mm/mm','Actuation'],
];
function example() {
  const data = {mode:'heave',input_unit:'mm',channels:[],rows:[-10,0,10].map(input => ({input,values:{}, unavailable:{}}))};
  function series(id, plot, entity, unit, group, values) {
    data.channels.push({id, plot, entity, unit, group, title:plot, description:'Definition of ' + plot});
    for (const [i, row] of data.rows.entries()) row.values[id] = values[i];
  }
  for (const axle of ['front','rear']) {
    for (const [metric, unit, group] of metrics) {
      for (const side of ['left','right']) {
        const entity = axle + '.' + side, offset = axle === 'front' ? 0 : -1600;
        const sign = side === 'left' ? -1 : 1;
        const values = data.rows.map(({input}) => {
          const surface = -200 - input;
          switch (metric) {
            case 'toe': return (axle === 'front' ? 0.05 : -0.2) * input + 0.01 * input * input;
            case 'camber': return -input / 10;
            case 'camberFrontView': return -input / 5;
            case 'caster': return 5 + input / 50;
            case 'wheelX': return offset + input / 20;
            case 'wheelY': return sign * (600 + input / 4);
            case 'wheelZ': return surface;
            case 'contactY': return sign * (620 + input / 4);
            case 'contactZ': return 2 - 0.98 * input;
            case 'compression': return 0.7 * input;
            case 'motionRatio': return 0.7 + 0.01 * input;
          }
        });
        series(entity+'.'+metric,metric,entity,unit,group,values);
      }
    }
    series(axle + '.rcHeight', 'rcHeight', axle, 'mm','Centers',[51,50,49]);
  }
  series('front.insideDeg','insideDeg','front','deg','Steering',[5,0,5]);
  series('vehicle.rollAxis','rollAxis','vehicle','deg','Centers',[1,2,3]);
  series('right.wheelbase','wheelbase','vehicle.right','mm','Dimensions',[1590,1600,1610]);
  series('left.wheelbase','wheelbase','vehicle.left','mm','Dimensions',[1599,1602,1605]);
  return data;
}

test('equal-heave interval uses the two exact end samples in chassis signs and specified units', () => {
  const data = example();
  const report = buildKinematicsReport(data, options);
  close(find(report,'heaveInterval.toe').front.value,50);
  close(find(report,'heaveInterval.toe').rear.value,-200);
  close(find(report,'heaveInterval.camber').front.value,-100);
  close(find(report,'heaveInterval.camberFrontView').front.value,-200);
  close(find(report,'heaveInterval.caster').rear.value,20);
  close(find(report,'heaveInterval.wheelX').rear.value,-0.05);
  close(find(report,'heaveInterval.rcHeight').front.value,-0.1);
  close(find(report,'heaveInterval.compression').rear.value,0.7);
  close(find(report,'heaveInterval.contactZ').front.value,0.98);
  close(find(report,'heaveInterval.wheelY').rear.value,-0.25);
  assert.equal(find(report,'heaveInterval.caster').unit,'deg/m');
  const other = buildKinematicsReport(data,{index:2,side:'right'});
  close(find(other,'heaveInterval.wheelY').front.value,-0.25);
  close(find(other,'motionRatio').front.value,0.8);
  close(find(other,'heaveInterval.compression').front.value,0.7);
  close(find(other,'supportTrack').front.value,1245);
  assert.equal(find(other,'wheelbase').vehicle.value,1610);
  assert.equal(find(other,'wheelbase').front,undefined);
  assert.equal(find(report,'wheelbase').vehicle.value,1602);
  assert.equal(find(report,'rollAxis').vehicle.value,2);
  assert.equal(find(report,'insideDeg').front.value,0);
  assert.equal(find(report,'insideDeg').rear.value,null);
  assert.match(find(report,'insideDeg').rear.reason,/no corresponding channel/);
});

test('a missing channel, singular contact or interrupted interval remains unavailable for its own scope', () => {
  const data=example();
  const sample=data.rows[1];
  sample.values['front.left.toe']=null;
  sample.unavailable['front.left.toe']='Toe needs the entered static reference.';
  sample.values['rear.right.contactY']=null;
  sample.unavailable['rear.right.contactY']='Support undefined.';
  for (const row of data.rows) row.values['rear.left.wheelZ']=-500;
  data.rows[0].values['front.left.caster']=-179;
  data.rows[1].values['front.left.caster']=179;
  const report=buildKinematicsReport(data,options);
  assert.deepEqual(find(report,'toe').front,{value:null,reason:'Toe needs the entered static reference.',source:'front.left.toe'});
  assert.ok(find(report,'heaveInterval.toe').front.reason.includes('0 mm: Toe needs'));
  assert.equal(find(report,'heaveInterval.toe').front.value,null);
  close(find(report,'heaveInterval.toe').rear.value,-200);
  assert.equal(find(report,'heaveInterval.caster').front.value,null);
  assert.match(find(report,'heaveInterval.caster').front.reason,/180°/);
  assert.match(find(report,'heaveInterval.contactZ').rear.reason,/zero denominator/);
  assert.equal(find(report,'supportTrack').front.value,1240);
  assert.equal(find(report,'supportTrack').rear.value,null);
  assert.equal(find(report,'supportTrack').rear.reason,'Support undefined.');
  assert.match(find(report,'Braking forces').front.reason,/load case/);
});

test('intervals require the declared heave motion and both endpoints; valid samples still display', () => {
  const data=example();
  data.rows[0].input=-9.999;
  let report=buildKinematicsReport(data,options);
  assert.equal(find(report,'heaveInterval.camber').front.value,null);
  assert.match(find(report,'heaveInterval.camber').front.reason,/−10 to \+10/);
  close(find(report,'camber').front.value,0);
  assert.equal(report.groups[0].title,'Steering axis geometry');
  data.mode='roll';data.input_unit='deg';
  report=buildKinematicsReport(data,options);
  assert.equal(find(report,'heaveInterval.camber'),undefined);
  assert.equal(report.inputUnit,'deg');
  assert.equal(report.mode,'roll');
  assert.equal(report.index,1);
  assert.equal(report.input,0);
  assert.throws(()=>buildKinematicsReport(data,{side:'all',index:1}),RangeError);
  assert.throws(()=>buildKinematicsReport(data,{side:'left',index:-1}),RangeError);
});

test('static inputs distinguish measured entry, unknown values and a run-only nominal assumption', () => {
  const data=example();
  const settings={axles:{front:{staticCamberDeg:-1,staticToeInDeg:0},rear:{staticCamberDeg:null,staticToeInDeg:0}}};
  const report=buildKinematicsReport(data,{...options,settings,assumedAlignment:[{axle:'front',field:'staticToeInDeg'}]});
  assert.equal(find(report,'staticCamberDeg').front.value,-1);
  assert.equal(find(report,'staticCamberDeg').rear.value,null);
  assert.match(find(report,'staticCamberDeg').rear.reason,/No static alignment/);
  assert.match(find(report,'staticToeInDeg').front.source,/assumed 0° for this run/);
  assert.match(find(report,'staticToeInDeg').rear.source,/entered/);
});

function steeringExample() {
  const data = example();
  data.mode = 'steering';
  for (const axle of ['front', 'rear']) {
    for (const side of ['left', 'right']) {
      const entity = axle + '.' + side;
      for (const [key, unit, values] of [
        ['steer', 'deg', axle === 'front' ? [-4,-1,5] : [4,2,-3]],
        ['trail', 'mm', [20,14,2]],
      ]) {
        const id = entity + '.' + key;
        data.channels.push({id, plot:key, entity, unit, group:'Steering', title:key, description:key});
        for (const [i,row] of data.rows.entries()) row.values[id] = values[i];
      }
    }
  }
  return data;
}

test('roadwheel sensitivities divide by the signed solved heading on each axle and use one-sided bounds at ends', () => {
  const data = steeringExample();
  const middle = buildKinematicsReport(data,options);
  assert.equal(middle.groups[0].title,'Roadwheel steering response');
  const trail = find(middle,'steeringInterval.trail');
  assert.equal(trail.unit,'mm/deg');
  close(trail.front.value,-18/9);
  close(trail.rear.value,-18/-7);
  close(find(middle,'steeringInterval.caster').front.value,0.4/9);
  close(find(middle,'steeringInterval.camber').front.value,-2/9);
  assert.match(trail.front.source,/front\.left\.trail.*front\.left\.steer.*−?[-]?10 to 10 mm rack/);
  const first = find(buildKinematicsReport(data,{index:0,side:'right'}),'steeringInterval.trail');
  const last = find(buildKinematicsReport(data,{index:2,side:'right'}),'steeringInterval.trail');
  close(first.rear.value,-6/-2);
  close(last.rear.value,-12/-5);
  assert.match(first.basis,/-10 to 0 mm rack/);
  assert.match(last.basis,/0 to 10 mm rack/);
  data.mode='combined';
  assert.equal(find(buildKinematicsReport(data,options),'steeringInterval.trail'),undefined);
});

test('roadwheel intervals reject tiny or reversing heading, angular wraps, and failed or undefined poses', () => {
  const data = steeringExample(), [low, middle, high] = data.rows;
  middle.values['front.left.steer']=low.values['front.left.steer'] + 1e-9;
  let report = buildKinematicsReport(data, options);
  assert.match(find(report,'steeringInterval.trail').front.reason,/1e−8°/);
  close(find(report,'steeringInterval.trail').rear.value,-18/-7);
  middle.values['front.left.steer']=12;
  assert.match(find(buildKinematicsReport(data,options),'steeringInterval.caster').front.reason,/reverses/);
  middle.values['front.left.steer']=179;
  assert.match(find(buildKinematicsReport(data,options),'steeringInterval.trail').front.reason,/180°/);
  middle.values['front.left.steer']=-1;
  high.values['front.left.caster']=-179;
  report=buildKinematicsReport(data,options);
  assert.match(find(report,'steeringInterval.caster').front.reason,/180°/);
  close(find(report,'steeringInterval.trail').front.value,-2);
  middle.values['front.left.trail']=null;
  middle.unavailable['front.left.trail']='Undefined support-point construction.';
  assert.match(find(buildKinematicsReport(data,options),'steeringInterval.trail').front.reason,/0 mm rack: Undefined support-point/);
  middle.poses = {front:{right:{ok:false,reason:'Lost closure.'}}};
  report=buildKinematicsReport(data,{side:'right',index:1});
  assert.match(find(report,'steeringInterval.trail').front.reason,/0 mm rack: Lost closure/);
  assert.equal(find(report,'steeringInterval.trail').front.value,null);
  close(find(report,'steeringInterval.trail').rear.value,-18/-7);
});
