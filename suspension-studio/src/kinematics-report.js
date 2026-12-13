// Tabulate the validated sweep response. The solver supplies every pose and channel value.
const AXLES = ['front', 'rear'];
const AXIS_PLOTS = new Set(['caster', 'trail', 'kpi', 'scrub', 'groundSeparation']);
const notApplicable = 'The solver defines no corresponding channel for this axle and configuration.';
const endpointHint = 'Run a heave sweep that samples both −10 and +10 mm, for example from −10 to +10 mm.';
const selectedGroups = [
  'Steering axis geometry', 'Alignment', 'Actuation', 'Centers', 'Dimensions', 'Steering',
  'Anti-effects', 'Anti-roll bar', 'Vehicle setup', 'Vehicle', 'Diagnostics', 'Hardpoints',
];

function cell(value, reason, source) {
  return {value: Number.isFinite(value) ? value : null, reason: Number.isFinite(value) ? '' : reason, source};
}

function channelCell(sample, id) {
  return cell(sample.values[id], sample.unavailable[id] || notApplicable, id);
}

function paired(id, label, unit, basis, read) {
  return {id, label, unit, basis, front: read('front'), rear: read('rear')};
}

// Compare endpoint differences only across a continuously available sampled channel.
// Wheel bump is an independent command in pure heave. Each endpoint is expressed in mm.
function intervalRows(samples, side) {
  const specs = [
    ['toe', 'Bump steer · toe-in change', 'deg/m', 1000, 'Positive gains toe-in.'],
    ['camber', 'Camber change · spindle elevation', 'deg/m', 1000, 'Positive gains top-outward camber.'],
    ['camberFrontView', 'Camber change · chassis front view', 'deg/m', 1000, 'Uses the spindle projection in the chassis YZ plane.'],
    ['caster', 'Caster change', 'deg/m', 1000, 'Positive caster places the upper steering-axis point rearward.'],
    ['wheelY', 'Lateral wheel-center displacement', 'mm/mm', side === 'left' ? 1 : -1, 'Positive is inboard on the selected side.'],
    ['wheelX', 'Longitudinal wheel-center displacement', 'mm/mm', -1, 'Positive is rearward.'],
    ['rcHeight', 'Kinematic roll-center height migration', 'mm/mm', 1, 'Height is measured upward from the mean ideal tire support height.'],
    ['compression', 'Damper compression / wheel bump', 'mm/mm', 1, 'Positive is damper shortening.'],
    ['contactZ', 'Ideal tire support Z / wheel-center Z travel', 'mm/mm', 1, 'Ratio of changes in solved chassis Z at the tire support and wheel center.'],
  ];
  const rows = [];
  for (const [key, label, unit, scale, definition] of specs) {
    const basis = key === 'contactZ' ? definition : 'Endpoint change per prescribed upward wheel bump. ' + definition;
    rows.push(paired('heaveInterval.' + key, label, unit, basis, axle => {
      const entity = key === 'rcHeight' ? axle : axle + '.' + side;
      const id = entity + '.' + key;
      const denominatorId = key === 'contactZ' ? entity + '.wheelZ' : null;
      const source = denominatorId ? id + ' / ' + denominatorId + ' (endpoint differences)' : id + ' (−10 to +10 mm heave)';
      if (!samples.length) return cell(null, endpointHint, source);
      for (const [i, sample] of samples.entries()) {
        for (const required of denominatorId ? [id, denominatorId] : [id]) {
          const entry = channelCell(sample, required);
          if (entry.value === null) return cell(null, sample.input + ' mm: ' + entry.reason, source);
        }
        // A wrapped angle cannot establish a continuous signed endpoint difference.
        if (unit === 'deg/m' && i && Math.abs(sample.values[id] - samples[i - 1].values[id]) >= 180) {
          return cell(null, 'The sampled angle crosses a wrap or 180° ambiguity inside this interval.', source);
        }
      }
      const first = samples[0], last = samples[samples.length - 1];
      const span = denominatorId ? last.values[denominatorId] - first.values[denominatorId] : last.input - first.input;
      if (span === 0) return cell(null, 'The interval has zero denominator travel.', source);
      return cell((last.values[id] - first.values[id]) / span * scale, 'The interval ratio is nonfinite.', source);
    }));
  }
  return rows;
}

// A reporting resolution in degrees, used only when dividing by a sampled heading change.
const MIN_HEADING_STEP = 1e-8;

function steeringRows(data, index, side) {
  const samples = data.rows.slice(Math.max(0, index - 1), index + 2);
  const first = samples[0], last = samples[samples.length - 1];
  const bounds = first.input + ' to ' + last.input + ' mm rack';
  const rows = [];
  for (const [key, label, unit] of [
    ['camber', 'Camber change per roadwheel steer · spindle elevation', 'deg/deg'],
    ['trail', 'Mechanical trail change per roadwheel steer', 'mm/deg'],
    ['caster', 'Caster change per roadwheel steer', 'deg/deg'],
  ]) {
    const basis = 'Endpoint change divided by the signed change in wheel heading (positive right), at fixed wheel-center height. Rack interval: ' + bounds + '.';
    rows.push(paired('steeringInterval.' + key, label, unit, basis, axle => {
      const entity = axle + '.' + side, id = entity + '.' + key, heading = entity + '.steer';
      const source = 'Δ' + id + ' / Δ' + heading + ' (' + bounds + ')';
      let direction = 0;
      for (const [i, sample] of samples.entries()) {
        const pose = sample.poses?.[axle]?.[side];
        if (pose?.ok === false) return cell(null, sample.input + ' mm rack: ' + pose.reason, source);
        for (const required of [id, heading]) {
          const entry = channelCell(sample, required);
          if (entry.value === null) return cell(null, sample.input + ' mm rack: ' + entry.reason, source);
        }
        if (i === 0) continue;
        const previous = samples[i - 1].values;
        const step = sample.values[heading] - previous[heading];
        if (Math.abs(step) >= 180 || (unit === 'deg/deg' && Math.abs(sample.values[id] - previous[id]) >= 180)) {
          return cell(null, 'A sampled angle crosses a wrap or 180° ambiguity in the rack interval.', source);
        }
        if (Math.abs(step) <= MIN_HEADING_STEP) {
          return cell(null, 'Roadwheel heading changes by at most 1e−8° on a sampled rack step.', source);
        }
        if (i > 1 && Math.sign(step) !== direction) {
          return cell(null, 'Roadwheel heading reverses direction inside the rack interval.', source);
        }
        direction = Math.sign(step);
      }
      // Each accepted heading step exceeds the resolution and has the same sign.
      const change = (last.values[id] - first.values[id]) / (last.values[heading] - first.values[heading]);
      return cell(change, 'The roadwheel response ratio is nonfinite.', source);
    }));
  }
  return rows;
}

function supportTrack(sample) {
  return paired('supportTrack', 'Track at ideal tire support points', 'mm',
    'Right support Y minus left support Y in the chassis frame.', axle => {
      const left = channelCell(sample, axle + '.left.contactY');
      const right = channelCell(sample, axle + '.right.contactY');
      const source = right.source + ' − ' + left.source;
      if (left.value === null || right.value === null) return cell(null, left.reason || right.reason, source);
      return cell(right.value - left.value, 'The support track is nonfinite.', source);
    });
}

function setupRows(settings, assumedAlignment) {
  const rows = [];
  for (const [key, label] of [['staticCamberDeg', 'Static camber input'], ['staticToeInDeg', 'Static toe-in input']]) {
    rows.push(paired(key, label, 'deg', 'Run input before any camber-shim adjustment. Positive camber is top-outward and positive toe is inward.', axle => {
      const assumed = assumedAlignment.some(item => item.axle === axle && item.field === key);
      const value = settings?.axles?.[axle]?.[key];
      const source = 'kinematics.axles.' + axle + '.' + key + (assumed ? ' (assumed 0° for this run)' : Number.isFinite(value) ? ' (entered)' : '');
      return cell(value, 'No static alignment value was supplied for this field.', source);
    }));
  }
  return rows;
}

// These reference-report families require a distinct test, datum or load model.
// Keep the requested distinctions visible without manufacturing per-axle coefficients.
const limits = [
  ['Hub offsets and steering-arm length', 'The solver does not report these distances. A hub-plane convention and a steering-arm reference are needed.'],
  ['Front- and side-view swing-arm lengths and angles', 'The solver reports instant-center coordinates. The screenshot does not specify signed projected length and angle definitions.'],
  ['Kinematic anti-dive, anti-lift and anti-squat angles', 'The geometric anti-effect channels report percentages. An angle requires its own specified construction.'],
  ['Aligning moment · out of phase', 'Steer compliance per applied moment requires a compliant suspension and a defined moment load case.'],
  ['Lateral force · out of phase', 'Tire support and wheel-center compliance, lateral stiffness, camber and steer compliance, and force-based roll-center height require a lateral load case.'],
  ['Braking forces', 'Force-based anti-dive/lift, brake steer, caster compliance, longitudinal displacement per force and stiffness require a braking load case and compliance model.'],
  ['Traction forces', 'Force-based anti-lift/squat, traction steer, longitudinal displacement per force and stiffness require a traction load case and compliance model.'],
  ['Wheel rate, spring rate, tire stiffness and static tire load', 'Spring and tire rates and static contact loads are outside the rigid kinematic sweep.'],
];

export function buildKinematicsReport(data, {index, side, settings, assumedAlignment = []}) {
  const sample = data.rows[index];
  if (!sample || !['left', 'right'].includes(side)) throw new RangeError('Select a calculated sample and a left or right side.');
  const byGroup = new Map(selectedGroups.map(title => [title, []]));
  const rowsByPlot = new Map();
  for (const channel of data.channels) {
    const [scope, channelSide] = channel.entity.split('.');
    if (channelSide && channelSide !== side) continue;
    const vehicle = scope === 'vehicle';
    const group = vehicle ? 'Vehicle' : AXIS_PLOTS.has(channel.plot) ? 'Steering axis geometry' : channel.group;
    const key = group + '/' + channel.plot;
    let row = rowsByPlot.get(key);
    if (!row) {
      row = {id: channel.plot, label: channel.title, unit: channel.unit, basis: channel.description};
      if (!vehicle) {
        for (const axle of AXLES) row[axle] = cell(null, notApplicable, '');
      }
      rowsByPlot.set(key, row);
      byGroup.get(group).push(row);
    }
    row[scope] = channelCell(sample, channel.id);
  }
  byGroup.get('Dimensions').unshift(supportTrack(sample));
  byGroup.get('Vehicle setup').push(...setupRows(settings, assumedAlignment));
  const groups = [];
  for (const [title, rows] of byGroup) {
    if (rows.length) groups.push({title, rows});
  }
  if (data.mode === 'heave') {
    const low = data.rows.findIndex(row => Math.abs(row.input + 10) <= 1e-9);
    const high = data.rows.findIndex(row => Math.abs(row.input - 10) <= 1e-9);
    const samples = low >= 0 && high > low ? data.rows.slice(low, high + 1) : [];
    groups.splice(samples.length ? 0 : 1, 0, {
      title: 'Parallel wheel travel (−10 to +10 mm)', rows: intervalRows(samples, side),
    });
  }
  if (data.mode === 'steering') groups.unshift({title: 'Roadwheel steering response', rows: steeringRows(data, index, side)});
  groups.push({title: 'Additional K&C test requirements', rows: limits.map(([label, reason]) =>
    paired(label, label, '', reason, () => cell(null, reason, 'Outside the reported channels')))});
  return {groups, side, index, input: sample.input, inputUnit: data.input_unit, mode: data.mode};
}
