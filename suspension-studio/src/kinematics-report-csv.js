import {csvCell} from './kinematics-charts.js?v=0.4.0';

/** One spreadsheet row per displayed attribute, with a numeric column per scope. */
export function exportKinematicsReportCsv(report, metadata = {}) {
  const header = ['Group', 'Attribute', 'Unit', 'Basis', 'Front Axle', 'Rear Axle', 'Vehicle',
    'Front reason', 'Rear reason', 'Vehicle reason', 'Front source', 'Rear source', 'Vehicle source',
    'Mode', 'Sample', 'Selected input', 'Input unit', 'Side', ...Object.keys(metadata)];
  const records = [header];
  for (const group of report.groups) {
    for (const row of group.rows) {
      records.push([group.title, row.label, row.unit, row.basis,
        row.front?.value, row.rear?.value, row.vehicle?.value,
        row.front?.reason, row.rear?.reason, row.vehicle?.reason,
        row.front?.source, row.rear?.source, row.vehicle?.source,
        report.mode, report.index + 1, report.input, report.inputUnit, report.side, ...Object.values(metadata)]);
    }
  }
  // A UTF-8 signature lets spreadsheet apps recognize degree signs and non-ASCII design names.
  return '\uFEFF' + records.map(record => record.map(csvCell).join(',')).join('\r\n') + '\r\n';
}
