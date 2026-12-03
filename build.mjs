// Builds the deployable site into dist/: minifies and obfuscates the inline script, strips comments, copies the icons.
// The readable source stays in index.html (private repo); only dist/ is served.
import { readFileSync, writeFileSync, mkdirSync, rmSync, copyFileSync } from 'node:fs';
import { minify } from 'terser';
import JavaScriptObfuscator from 'javascript-obfuscator';

const OUT = 'dist';
rmSync(OUT, { recursive: true, force: true });
mkdirSync(OUT);

let html = readFileSync('index.html', 'utf8');

// 1. script: terser (mangle + compress), then a light obfuscation pass
//    (no control-flow flattening, dead code or string arrays: they slow down the physics hot loops)
const m = html.match(/<script>([\s\S]*?)<\/script>/);
if (!m) throw new Error('inline <script> not found');
const min = await minify(m[1], {
  ecma: 2020,
  toplevel: true,
  compress: { passes: 2 },
  mangle: { toplevel: true },
  format: { comments: false },
});
const obf = JavaScriptObfuscator.obfuscate(min.code, {
  compact: true,
  target: 'browser',
  identifierNamesGenerator: 'hexadecimal',
  renameGlobals: true,
  stringArray: false,   // string-array lookups cost ~25% physics speed; identifiers are still fully scrambled
  splitStrings: false,
  controlFlowFlattening: false,
  deadCodeInjection: false,
  selfDefending: false,
  numbersToExpressions: false,
  simplify: true,
  unicodeEscapeSequence: false,
}).getObfuscatedCode();
html = html.replace(m[0], () => `<script>${obf}</script>`);

// 2. styles and markup: drop comments, collapse whitespace
html = html
  .replace(/<style>([\s\S]*?)<\/style>/, (_, css) => '<style>' + css
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .replace(/\s+/g, ' ')
    .replace(/\s*([{}:;,>])\s*/g, '$1')
    .replace(/;}/g, '}')
    .trim() + '</style>')
  .replace(/<!--[\s\S]*?-->/g, '')
  .replace(/>\s*\n\s*</g, '><');

writeFileSync(`${OUT}/index.html`, html);
for (const f of ['favicon.svg', 'apple-touch-icon.png']) copyFileSync(f, `${OUT}/${f}`);
console.log(`dist/index.html  ${(html.length / 1024).toFixed(0)} KB`);
