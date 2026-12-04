const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const ts = require('typescript');

// Shared module identity matters for LocalizedError and React context.
const cache = new Map();
const sourceDir = path.join(__dirname, '../src');
const sourceFiles = new Set(fs.readdirSync(sourceDir));
function loadSource(name, extra = '') {
  if (name.endsWith('.css')) return {};
  const filename = ['.ts', '.tsx'].map(ext => name + ext).find(candidate => sourceFiles.has(candidate));
  if (!filename) return require(name);
  const file = path.join(sourceDir, filename);
  if (cache.has(file)) return cache.get(file);
  const exports = {};
  cache.set(file, exports);
  const source = fs.readFileSync(file, 'utf8') + extra;
  vm.runInNewContext(ts.transpileModule(source, {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020, jsx: ts.JsxEmit.ReactJSX },
  }).outputText, {
    exports, crypto: require("node:crypto").webcrypto, performance, ArrayBuffer, DataView, Error, encodeURIComponent, setTimeout, clearTimeout, AbortController,
    require: name => name.endsWith('.css') ? {} : name.startsWith('./') ? loadSource(name.slice(2)) : require(name),
  }, { filename: file });
  return exports;
}
module.exports = loadSource;
