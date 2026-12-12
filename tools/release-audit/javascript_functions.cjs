// Inventory explicit JS functions in the shipped source, then match precise V8 entry ranges.
const fs = require('node:fs');
const path = require('node:path');
const {createHash} = require('node:crypto');
const {fileURLToPath} = require('node:url');
const acorn = require('acorn');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const scripts = new Map(), files = new Map(), rows = [], errors = [];
const functionKinds = new Set(['FunctionDeclaration', 'FunctionExpression', 'ArrowFunctionExpression']);
const observed = {node: 0, browser: 0};

function inventory(source) {
  const {file, inline, text, line} = source;
  const label = inline === null ? file : file + '#inline-' + inline;
  let program;
  const options = {ecmaVersion: 'latest', locations: true, allowHashBang: true};
  try { program = acorn.parse(text, {...options, sourceType:'script'}); }
  catch { program = acorn.parse(text, {...options, sourceType:'module'}); }
  const script = {text, ranges: new Map(), label};
  scripts.set(label, script);
  if (!files.has(file)) files.set(file, []);
  files.get(file).push(script);
  function add(node, kind, name, starts) {
    const row = {file, kind, name, line: line + node.loc.start.line - 1, endLine: line + node.loc.end.line - 1,
      column: node.loc.start.column + 1 + (node.loc.start.line === 1 ? source.column : 0), evidence: []};
    if (inline !== null) row.inline = inline;
    rows.push(row);
    for (const start of starts) script.ranges.set(start + ':' + node.end, row);
    return row;
  }
  script.entry = add(program, 'module', '<script>', []);
  function visit(node, parent) {
    if (functionKinds.has(node.type)) {
      const name = node.id?.name ?? parent?.id?.name ?? parent?.key?.name ?? parent?.key?.value ?? '<anonymous>';
      const starts = [node.start];
      if (parent?.method || parent?.type === 'MethodDefinition' || ['get','set'].includes(parent?.kind)) {
        starts.push(parent.start, parent.key.start);
      }
      const row = add(node, 'function', String(name), starts);
      const definition = text.slice(Math.min(...starts), node.end);
      row.contentId = createHash('sha256').update([file, row.name, definition].join('\0')).digest('hex');
    }
    for (const child of Object.values(node)) {
      if (Array.isArray(child)) {
        for (const entry of child) if (entry?.type) visit(entry, node);
      } else if (child?.type) visit(child, node);
    }
  }
  visit(program, null);
}

function candidates(entry, kind) {
  let file, hash = '';
  if (kind === 'browser') {
    if (!/^https?:/.test(entry.url)) return [];
    let pathname = decodeURIComponent(new URL(entry.url).pathname);
    if (pathname.endsWith('/')) pathname += 'index.html';
    file = pathname.slice(1);
  } else if (entry.url.startsWith('file:')) {
    const url = new URL(entry.url);
    hash = url.hash;
    file = path.relative(input.root, fileURLToPath(url)).split(path.sep).join('/');
  } else return [];
  if (/^#inline-\d+$/.test(hash)) return [scripts.get(file + hash)].filter(Boolean);
  return files.get(file) ?? [];
}

function observe(kind, entry) {
  if (typeof entry?.url !== 'string' || !Array.isArray(entry.functions)) throw Error('Missing V8 script URL or function ranges');
  let matches = candidates(entry, kind);
  if (!matches.length) return;
  if (kind === 'browser' && typeof entry.source !== 'string') throw Error('Browser evidence lacks source for ' + entry.url);
  if (typeof entry.source === 'string') {
    matches = matches.filter(script => script.text === entry.source);
    if (!matches.length) throw Error('Browser source differs from audited source for ' + entry.url);
  }
  if (matches.length !== 1) throw Error('Ambiguous inline script: ' + entry.url);
  const script = matches[0];
  for (const [index, fn] of entry.functions.entries()) {
    const r = fn.ranges?.[0];
    if (!r || !Number.isSafeInteger(r.count) || r.count < 0 || !Number.isSafeInteger(r.startOffset)
      || !Number.isSafeInteger(r.endOffset) || r.startOffset < 0 || r.endOffset < r.startOffset
      || r.endOffset > script.text.length) throw Error('Invalid V8 offsets/count for ' + script.label);
    if (!r.count) continue;
    const row = index === 0 && r.startOffset === 0 && r.endOffset === script.text.length
      ? script.entry : script.ranges.get(r.startOffset + ':' + r.endOffset);
    if (row && !row.evidence.includes(kind)) {
      row.evidence.push(kind);
      if (row.kind === 'function') observed[kind]++;
    }
  }
}

for (const source of input.sources) {
  try { inventory(source); } catch (e) { errors.push(source.file + ': ' + e.message); }
}
for (const [kind, directory] of Object.entries(input.evidence)) {
  try {
    const entries = fs.readdirSync(directory).filter(file => file.endsWith('.json'));
    if (!entries.length) throw Error('No coverage files');
    for (const name of entries.sort()) {
      try {
        const {result} = JSON.parse(fs.readFileSync(path.join(directory, name), 'utf8'));
        if (!Array.isArray(result) || !result.length) throw Error('Missing script records');
        for (const script of result) observe(kind, script);
      } catch (e) { errors.push(kind + '/' + name + ': ' + e.message); }
    }
  } catch (e) { errors.push(kind + ': ' + e.message); }
  if (!observed[kind]) errors.push(kind + ': no production JavaScript function entries matched');
}
process.stdout.write(JSON.stringify({rows, errors, parser: 'acorn ' + acorn.version, observed}));
