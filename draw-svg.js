#!/usr/bin/env node
'use strict';

const fs = require('fs');
const { XMLParser } = require('fast-xml-parser');
const { parseSVG, makeAbsolute } = require('svg-path-parser');
const osc = require('node-osc');

// --- Config ---
const OSC_HOST = '127.0.0.1';
const OSC_PORT = 9000;
const CURVE_STEPS = 20;      // line segments per bezier curve
const MSG_DELAY_MS = 5;      // minimum delay between UDP messages
const PEN_DELAY_MS = 300;    // pen up/down servo settle time (Node side)
// <1.0: Node.js sends next command before current finishes → Python queues it
// → EBB FIFO receives next LM before current completes → velocity-continuous motion
const DEFAULT_TIMING_BUFFER = 0.9;
const DEFAULT_SPEED = 50.0;  // mm/s

// --- Math helpers ---
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function cubicBezier(p0, p1, p2, p3, t) {
  const mt = 1 - t;
  return {
    x: mt * mt * mt * p0.x + 3 * mt * mt * t * p1.x + 3 * mt * t * t * p2.x + t * t * t * p3.x,
    y: mt * mt * mt * p0.y + 3 * mt * mt * t * p1.y + 3 * mt * t * t * p2.y + t * t * t * p3.y,
  };
}

function quadBezier(p0, p1, p2, t) {
  const mt = 1 - t;
  return {
    x: mt * mt * p0.x + 2 * mt * t * p1.x + t * t * p2.x,
    y: mt * mt * p0.y + 2 * mt * t * p1.y + t * t * p2.y,
  };
}

// --- SVG transform matrix ---
// Affine matrix: [a, b, c, d, e, f]
// | a c e |   | x |
// | b d f | × | y |
// | 0 0 1 |   | 1 |

const IDENTITY_MAT = [1, 0, 0, 1, 0, 0];

function multiplyMat(a, b) {
  return [
    a[0]*b[0] + a[2]*b[1],
    a[1]*b[0] + a[3]*b[1],
    a[0]*b[2] + a[2]*b[3],
    a[1]*b[2] + a[3]*b[3],
    a[0]*b[4] + a[2]*b[5] + a[4],
    a[1]*b[4] + a[3]*b[5] + a[5],
  ];
}

function applyMat(m, x, y) {
  return { x: m[0]*x + m[2]*y + m[4], y: m[1]*x + m[3]*y + m[5] };
}

function parseSvgTransform(str) {
  if (!str || typeof str !== 'string') return IDENTITY_MAT;
  let mat = IDENTITY_MAT;
  const re = /(translate|scale|rotate|matrix|skewX|skewY)\s*\(([^)]+)\)/g;
  let m;
  while ((m = re.exec(str)) !== null) {
    const fn = m[1];
    const args = m[2].trim().split(/[\s,]+/).map(Number);
    let t;
    switch (fn) {
      case 'translate': {
        const tx = args[0] || 0, ty = args[1] || 0;
        t = [1, 0, 0, 1, tx, ty];
        break;
      }
      case 'scale': {
        const sx = args[0] || 1, sy = args[1] !== undefined ? args[1] : (args[0] || 1);
        t = [sx, 0, 0, sy, 0, 0];
        break;
      }
      case 'rotate': {
        const deg = args[0] || 0;
        const rad = deg * Math.PI / 180;
        const cos = Math.cos(rad), sin = Math.sin(rad);
        if (args.length >= 3) {
          const cx = args[1], cy = args[2];
          // rotate(deg, cx, cy) = translate(cx,cy) rotate(deg) translate(-cx,-cy)
          t = [cos, sin, -sin, cos, cx - cos*cx + sin*cy, cy - sin*cx - cos*cy];
        } else {
          t = [cos, sin, -sin, cos, 0, 0];
        }
        break;
      }
      case 'matrix':
        t = args.slice(0, 6);
        break;
      default:
        continue;
    }
    mat = multiplyMat(mat, t);
  }
  return mat;
}

// --- SVG rect → path d string (rounded corners via cubic bezier) ---
const KAPPA = 0.5523; // circle approximation constant

function rectToPathD(r) {
  const x = parseFloat(r.x || 0);
  const y = parseFloat(r.y || 0);
  const w = parseFloat(r.width || 0);
  const h = parseFloat(r.height || 0);
  if (w <= 0 || h <= 0) return null;

  let rx = r.rx !== undefined ? parseFloat(r.rx) : (r.ry !== undefined ? parseFloat(r.ry) : 0);
  let ry = r.ry !== undefined ? parseFloat(r.ry) : rx;
  if (isNaN(rx) || rx < 0) rx = 0;
  if (isNaN(ry) || ry < 0) ry = 0;
  rx = Math.min(rx, w / 2);
  ry = Math.min(ry, h / 2);

  if (rx === 0 && ry === 0) {
    return `M${x},${y} L${x+w},${y} L${x+w},${y+h} L${x},${y+h} Z`;
  }

  const k = KAPPA;
  return [
    `M${x+rx},${y}`,
    `L${x+w-rx},${y}`,
    `C${x+w-rx+k*rx},${y} ${x+w},${y+ry-k*ry} ${x+w},${y+ry}`,
    `L${x+w},${y+h-ry}`,
    `C${x+w},${y+h-ry+k*ry} ${x+w-rx+k*rx},${y+h} ${x+w-rx},${y+h}`,
    `L${x+rx},${y+h}`,
    `C${x+rx-k*rx},${y+h} ${x},${y+h-ry+k*ry} ${x},${y+h-ry}`,
    `L${x},${y+ry}`,
    `C${x},${y+ry-k*ry} ${x+rx-k*rx},${y} ${x+rx},${y}`,
    `Z`,
  ].join(' ');
}

// --- SVG parsing ---

function parseUnits(val) {
  if (typeof val === 'number') return val;
  if (typeof val === 'string') {
    const n = parseFloat(val);
    if (val.endsWith('mm')) return n;
    if (val.endsWith('cm')) return n * 10;
    if (val.endsWith('in')) return n * 25.4;
    if (val.endsWith('pt')) return n * 0.352778;
    return n;
  }
  return NaN;
}

// Paper sizes in mm (landscape W x H)
const PAPER_SIZES = {
  a3: { w: 420, h: 297 },
  a4: { w: 297, h: 210 },
  b4: { w: 364, h: 257 },
  b5: { w: 257, h: 182 },
};

function parsePaper(name) {
  const s = PAPER_SIZES[name.toLowerCase()];
  if (!s) throw new Error(`Unknown paper: ${name}. Choose from: ${Object.keys(PAPER_SIZES).join(', ')}`);
  return s;
}

const DEFAULT_PAPER = PAPER_SIZES.a3;
const MIN_DIST_MM = 0.3;

// opts: { targetW, targetH, mt, mr, mb, ml, minDist, warnings }
// warnings: optional array; unsupported commands/transforms are pushed as
//   { kind: 'path', code: 'A' } or { kind: 'transform', value: 'skewX' }
function parseSvgPaths(svgContent, opts = {}) {
  const { targetW = null, targetH = null, mt = 0, mr = 0, mb = 0, ml = 0, minDist = MIN_DIST_MM } = opts;

  // Deduplicated warning collector
  const _warnSeen = new Set();
  const warn = (key, obj) => {
    if (opts.warnings && !_warnSeen.has(key)) {
      _warnSeen.add(key);
      opts.warnings.push(obj);
    }
  };

  const parser = new XMLParser({
    ignoreAttributes: false,
    attributeNamePrefix: '',
    isArray: (name) => ['path', 'g', 'line', 'polyline', 'polygon', 'rect', 'circle'].includes(name),
  });
  const doc = parser.parse(svgContent);
  const svg = doc.svg;

  // Determine scale: SVG units → mm
  let scaleX = 1, scaleY = 1;
  const [, , vw, vh] = svg.viewBox
    ? svg.viewBox.split(/[\s,]+/).map(Number)
    : [0, 0, parseUnits(svg.width) || DEFAULT_PAPER.w, parseUnits(svg.height) || DEFAULT_PAPER.h];

  const wMm = parseUnits(svg.width);
  const hMm = parseUnits(svg.height);
  const contentW = targetW ? targetW - ml - mr : null;
  const contentH = targetH ? targetH - mt - mb : null;

  if (contentW || contentH) {
    const tw = contentW || (contentH * vw / vh);
    const th = contentH || (contentW * vh / vw);
    scaleX = tw / vw;
    scaleY = th / vh;
  } else if (wMm && String(svg.width).match(/mm|cm|in|pt/)) {
    scaleX = (wMm - ml - mr) / vw;
    scaleY = ((hMm || wMm * vh / vw) - mt - mb) / vh;
  } else {
    const scale = Math.min(
      (DEFAULT_PAPER.w - ml - mr) / vw,
      (DEFAULT_PAPER.h - mt - mb) / vh,
    );
    scaleX = scale;
    scaleY = scale;
  }

  console.log(`SVG viewBox: ${vw}x${vh}  →  ${(vw*scaleX).toFixed(1)}x${(vh*scaleY).toFixed(1)} mm  offset: (${ml}, ${mt})`);

  // Collect { d, mat } pairs recursively, accumulating SVG transforms
  const pathItems = [];

  // Scan for unsupported transform functions (skewX/skewY) and warn
  const warnTransform = (str) => {
    if (!str) return;
    for (const m of String(str).matchAll(/(skewX|skewY)\s*\(/g)) {
      warn(`transform:${m[1]}`, { kind: 'transform', value: m[1] });
    }
  };

  function collect(node, mat) {
    if (!node || typeof node !== 'object') return;
    mat = mat || IDENTITY_MAT;
    warnTransform(node.transform);
    const nodeMat = node.transform
      ? multiplyMat(mat, parseSvgTransform(String(node.transform)))
      : mat;

    if (Array.isArray(node.path)) {
      for (const p of node.path) {
        if (p.d) {
          warnTransform(p.transform);
          const pMat = p.transform ? multiplyMat(nodeMat, parseSvgTransform(String(p.transform))) : nodeMat;
          pathItems.push({ d: p.d, mat: pMat });
        }
      }
    }

    if (Array.isArray(node.rect)) {
      for (const r of node.rect) {
        const d = rectToPathD(r);
        if (d) {
          warnTransform(r.transform);
          const rMat = r.transform ? multiplyMat(nodeMat, parseSvgTransform(String(r.transform))) : nodeMat;
          pathItems.push({ d, mat: rMat });
        }
      }
    }

    if (Array.isArray(node.g)) {
      for (const g of node.g) collect(g, nodeMat);
    }
  }
  collect(svg);

  // Convert each path to strokes (arrays of {x,y} in mm)
  const strokes = [];
  for (const { d, mat } of pathItems) {
    const commands = makeAbsolute(parseSVG(d));
    let current = [];
    let cx = 0, cy = 0;
    let subpathStart = { x: 0, y: 0 };
    let lastCtrl = null;
    let lastCode = null;

    const push = (x, y) => {
      const tp = applyMat(mat, x, y);
      const pt = { x: tp.x * scaleX + ml, y: tp.y * scaleY + mt };
      const prev = current[current.length - 1];
      if (!prev || minDist <= 0 || Math.hypot(pt.x - prev.x, pt.y - prev.y) >= minDist) {
        current.push(pt);
      }
    };

    for (const cmd of commands) {
      switch (cmd.code) {
        case 'M':
          if (current.length > 0) { strokes.push(current); current = []; }
          cx = cmd.x; cy = cmd.y;
          subpathStart = { x: cx, y: cy };
          push(cx, cy);
          lastCtrl = null;
          break;

        case 'L':
          cx = cmd.x; cy = cmd.y;
          push(cx, cy);
          lastCtrl = null;
          break;

        case 'H':
          cx = cmd.x;
          push(cx, cy);
          lastCtrl = null;
          break;

        case 'V':
          cy = cmd.y;
          push(cx, cy);
          lastCtrl = null;
          break;

        case 'C': {
          const p0 = { x: cx, y: cy };
          const p1 = { x: cmd.x1, y: cmd.y1 };
          const p2 = { x: cmd.x2, y: cmd.y2 };
          const p3 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) push(...objToXY(cubicBezier(p0, p1, p2, p3, i / CURVE_STEPS)));
          lastCtrl = p2;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'S': {
          const p0 = { x: cx, y: cy };
          const p1 = (lastCode === 'C' || lastCode === 'S') && lastCtrl
            ? { x: 2 * cx - lastCtrl.x, y: 2 * cy - lastCtrl.y }
            : { x: cx, y: cy };
          const p2 = { x: cmd.x2, y: cmd.y2 };
          const p3 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) push(...objToXY(cubicBezier(p0, p1, p2, p3, i / CURVE_STEPS)));
          lastCtrl = p2;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'Q': {
          const p0 = { x: cx, y: cy };
          const p1 = { x: cmd.x1, y: cmd.y1 };
          const p2 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) push(...objToXY(quadBezier(p0, p1, p2, i / CURVE_STEPS)));
          lastCtrl = p1;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'T': {
          const p0 = { x: cx, y: cy };
          const p1 = (lastCode === 'Q' || lastCode === 'T') && lastCtrl
            ? { x: 2 * cx - lastCtrl.x, y: 2 * cy - lastCtrl.y }
            : { x: cx, y: cy };
          const p2 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) push(...objToXY(quadBezier(p0, p1, p2, i / CURVE_STEPS)));
          lastCtrl = p1;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'Z':
          push(subpathStart.x, subpathStart.y);
          cx = subpathStart.x; cy = subpathStart.y;
          lastCtrl = null;
          break;

        default:
          warn(`cmd:${cmd.code}`, { kind: 'path', code: cmd.code });
          break;
      }
      lastCode = cmd.code;
    }
    if (current.length > 0) strokes.push(current);
  }

  return strokes;
}

function objToXY(p) { return [p.x, p.y]; }

function computeBbox(strokes) {
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const pts of strokes) {
    for (const p of pts) {
      if (p.x < minX) minX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.x > maxX) maxX = p.x;
      if (p.y > maxY) maxY = p.y;
    }
  }
  if (!isFinite(minX)) return null;
  return { minX, minY, maxX, maxY, width: maxX - minX, height: maxY - minY };
}

// --- Path order optimization + cache + progress ---

const PROGRESS_SAVE_INTERVAL = 100;

function cacheKey(opts) {
  const { paper, width, height, margin, marginX, marginY } = opts;
  return JSON.stringify({ paper, width, height, margin, marginX, marginY });
}

function cachePath(file)    { return file + '.order.json'; }
function progressPath(file) { return file + '.progress'; }

function computeOrder(strokes) {
  process.stdout.write('Optimizing stroke order...');
  const t0 = Date.now();

  const n = strokes.length;
  const sx = new Float32Array(n), sy = new Float32Array(n);
  const ex = new Float32Array(n), ey = new Float32Array(n);
  for (let i = 0; i < n; i++) {
    const s = strokes[i];
    sx[i] = s[0].x;          sy[i] = s[0].y;
    ex[i] = s[s.length-1].x; ey[i] = s[s.length-1].y;
  }

  const used = new Uint8Array(n);
  const order = new Int32Array(n);
  const reversed = new Uint8Array(n);
  let cx = 0, cy = 0;
  let totalBefore = 0, totalAfter = 0;

  for (let step = 0; step < n; step++) {
    let bestIdx = -1, bestDist = Infinity, bestRev = 0;
    for (let i = 0; i < n; i++) {
      if (used[i]) continue;
      const ds = (sx[i]-cx)*(sx[i]-cx) + (sy[i]-cy)*(sy[i]-cy);
      const de = (ex[i]-cx)*(ex[i]-cx) + (ey[i]-cy)*(ey[i]-cy);
      if (ds < bestDist) { bestDist = ds; bestIdx = i; bestRev = 0; }
      if (de < bestDist) { bestDist = de; bestIdx = i; bestRev = 1; }
    }
    totalBefore += Math.hypot(sx[step % n] - cx, sy[step % n] - cy);
    totalAfter  += Math.sqrt(bestDist);
    used[bestIdx] = 1;
    order[step]    = bestIdx;
    reversed[step] = bestRev;
    cx = bestRev ? sx[bestIdx] : ex[bestIdx];
    cy = bestRev ? sy[bestIdx] : ey[bestIdx];
  }

  const elapsed = ((Date.now() - t0) / 1000).toFixed(1);
  console.log(` done (${elapsed}s)  pen-up travel: ${totalBefore.toFixed(0)} → ${totalAfter.toFixed(0)} mm`);
  return { order: Array.from(order), reversed: Array.from(reversed) };
}

function applyOrder(strokes, order, reversed) {
  return order.map((idx, i) => {
    const s = strokes[idx];
    return reversed[i] ? s.slice().reverse() : s;
  });
}

function loadOrComputeOrder(strokes, file, opts) {
  const cp = cachePath(file);
  const key = cacheKey(opts);
  try {
    const cache = JSON.parse(fs.readFileSync(cp, 'utf8'));
    if (cache.key === key && cache.order.length === strokes.length) {
      console.log(`Loaded stroke order from cache: ${cp}`);
      return { order: cache.order, reversed: cache.reversed };
    }
  } catch (_) {}

  const result = computeOrder(strokes);
  try {
    fs.writeFileSync(cp, JSON.stringify({ key, ...result }));
    console.log(`Saved stroke order cache: ${cp}`);
  } catch (e) {
    console.warn(`Could not save cache: ${e.message}`);
  }
  return result;
}

function loadProgress(file) {
  try {
    const n = parseInt(fs.readFileSync(progressPath(file), 'utf8').trim(), 10);
    return isNaN(n) ? 0 : n;
  } catch (_) { return 0; }
}

function saveProgress(file, strokeIdx) {
  try { fs.writeFileSync(progressPath(file), String(strokeIdx)); } catch (_) {}
}

function clearProgress(file) {
  try { fs.unlinkSync(progressPath(file)); } catch (_) {}
}

// --- OSC drawing ---

async function sendMove(client, x, y, fromX, fromY, speed, timingBuffer) {
  client.send('/move', x, y);
  const dist = Math.hypot(x - fromX, y - fromY);
  const durationMs = Math.max(MSG_DELAY_MS, (dist / speed) * 1000 * timingBuffer);
  await sleep(durationMs);
}

// opts: { onProgress, isCancelled, penDelayMs }
async function draw(client, strokes, speed, timingBuffer, dryRun, file = null, startFrom = 0, opts = {}) {
  const { onProgress = null, isCancelled = null, penDelayMs = PEN_DELAY_MS } = opts;
  const total = strokes.reduce((n, s) => n + s.length, 0);
  console.log(`Strokes: ${strokes.length}  Points: ${total}  Speed: ${speed} mm/s`);
  if (startFrom > 0) console.log(`Resuming from stroke ${startFrom + 1}`);

  let cx = 0, cy = 0;

  for (let i = startFrom; i < strokes.length; i++) {
    if (isCancelled && isCancelled()) {
      console.log('\nCancelled.');
      break;
    }

    const pts = strokes[i];
    if (pts.length === 0) continue;

    if (onProgress) onProgress(i, strokes.length);
    else process.stdout.write(`\rStroke ${i + 1}/${strokes.length} (${pts.length} pts)  `);

    if (!dryRun) {
      client.send('/pen', 0);
      await sleep(penDelayMs);
      await sendMove(client, pts[0].x, pts[0].y, cx, cy, speed, timingBuffer);
      cx = pts[0].x; cy = pts[0].y;

      client.send('/pen', 1);
      await sleep(penDelayMs);
      for (const pt of pts.slice(1)) {
        if (isCancelled && isCancelled()) break;
        await sendMove(client, pt.x, pt.y, cx, cy, speed, timingBuffer);
        cx = pt.x; cy = pt.y;
      }
    } else {
      const p0 = pts[0], pn = pts[pts.length - 1];
      console.log(`  (${p0.x.toFixed(1)}, ${p0.y.toFixed(1)}) -> (${pn.x.toFixed(1)}, ${pn.y.toFixed(1)})`);
    }

    if (file && !dryRun && (i + 1) % PROGRESS_SAVE_INTERVAL === 0) {
      saveProgress(file, i + 1);
    }
  }

  if (!dryRun && !(isCancelled && isCancelled())) {
    client.send('/pen', 0);
    await sleep(penDelayMs);
    const homeDist = Math.hypot(cx, cy);
    client.send('/home');
    await sleep(Math.max(MSG_DELAY_MS, (homeDist / speed) * 1000 * timingBuffer));
    if (file) clearProgress(file);
  }

  if (!onProgress) console.log('\nDone.');
}

// --- CLI ---

const USAGE = `
Usage: node draw-svg.js <file.svg> [options]

Options:
  --paper <name>       Paper size: a3 (default), a4, b4, b5
  --width <mm>         Override paper width
  --height <mm>        Override paper height
  --margin <mm>        Uniform margin on all sides
  --margin-x <mm>      Left+right margin (overrides --margin)
  --margin-y <mm>      Top+bottom margin (overrides --margin)
  --speed <mm/s>       Drawing speed (default: ${DEFAULT_SPEED})
  --timing-buffer <n>  Timing buffer factor (default: ${DEFAULT_TIMING_BUFFER})
  --pen-delay <ms>     Pen settle time ms (default: ${PEN_DELAY_MS})
  --no-optimize        Skip stroke order optimization
  --no-min-dist        Disable point deduplication
  --resume             Resume from saved progress
  --bbox               Print bounding box and exit
  --dry-run            Print stroke info without sending OSC
`.trim();

function parseArgs(argv) {
  const args = argv.slice(2);
  const opts = {
    file: null, paper: null,
    width: null, height: null,
    margin: 0, marginX: null, marginY: null,
    speed: null, timingBuffer: null, penDelay: null,
    noOptimize: false, noMinDist: false, resume: false, bbox: false, dryRun: false,
  };
  for (let i = 0; i < args.length; i++) {
    const a = args[i];
    if      (a === '--dry-run')              opts.dryRun      = true;
    else if (a === '--no-optimize')          opts.noOptimize  = true;
    else if (a === '--no-min-dist')          opts.noMinDist   = true;
    else if (a === '--resume')               opts.resume      = true;
    else if (a === '--bbox')                 opts.bbox        = true;
    else if (a === '--speed'         && args[i+1]) opts.speed        = parseFloat(args[++i]);
    else if (a === '--timing-buffer' && args[i+1]) opts.timingBuffer = parseFloat(args[++i]);
    else if (a === '--pen-delay'     && args[i+1]) opts.penDelay     = parseFloat(args[++i]);
    else if (a === '--width'         && args[i+1]) opts.width        = parseFloat(args[++i]);
    else if (a === '--height'        && args[i+1]) opts.height       = parseFloat(args[++i]);
    else if (a === '--paper'         && args[i+1]) opts.paper        = args[++i];
    else if (a === '--margin'        && args[i+1]) opts.margin       = parseFloat(args[++i]);
    else if (a === '--margin-x'      && args[i+1]) opts.marginX      = parseFloat(args[++i]);
    else if (a === '--margin-y'      && args[i+1]) opts.marginY      = parseFloat(args[++i]);
    else if (!a.startsWith('--'))                  opts.file         = a;
  }
  return opts;
}

async function main() {
  const opts = parseArgs(process.argv);
  if (!opts.file) { console.error(USAGE); process.exit(1); }

  let paperW, paperH;
  if (opts.width && opts.height) {
    paperW = opts.width; paperH = opts.height;
  } else if (opts.paper) {
    const p = parsePaper(opts.paper);
    paperW = p.w; paperH = p.h;
  } else {
    paperW = DEFAULT_PAPER.w; paperH = DEFAULT_PAPER.h;
  }

  const mx = opts.marginX ?? opts.margin;
  const my = opts.marginY ?? opts.margin;
  const ml = mx, mr = mx, mt = my, mb = my;

  const svgContent = fs.readFileSync(opts.file, 'utf8');
  const warnings = [];
  const strokes = parseSvgPaths(svgContent, {
    targetW: paperW, targetH: paperH, mt, mr, mb, ml,
    minDist: opts.noMinDist ? 0 : MIN_DIST_MM,
    warnings,
  });

  if (warnings.length > 0) {
    const labels = warnings.map(w => w.kind === 'path' ? `path:${w.code}` : `transform:${w.value}`);
    console.warn(`Warning: unsupported SVG features skipped: ${labels.join(', ')}`);
  }
  if (strokes.length === 0) { console.error('No drawable elements found in SVG.'); process.exit(1); }

  if (opts.bbox) {
    const b = computeBbox(strokes);
    console.log(`Bounding box:`);
    console.log(`  Top-left:     (${b.minX.toFixed(2)}, ${b.minY.toFixed(2)}) mm`);
    console.log(`  Bottom-right: (${b.maxX.toFixed(2)}, ${b.maxY.toFixed(2)}) mm`);
    console.log(`  Size:         ${b.width.toFixed(2)} x ${b.height.toFixed(2)} mm`);
    if (paperW && paperH) console.log(`  Paper:        ${paperW} x ${paperH} mm  margin: ${ml}/${mt}/${mr}/${mb}`);
    return;
  }

  let orderedStrokes;
  if (opts.noOptimize) {
    orderedStrokes = strokes;
  } else {
    const { order, reversed } = loadOrComputeOrder(strokes, opts.file, opts);
    orderedStrokes = applyOrder(strokes, order, reversed);
  }

  const startFrom = opts.resume ? loadProgress(opts.file) : 0;
  if (opts.resume && startFrom > 0) {
    console.log(`Resuming from stroke ${startFrom + 1}/${orderedStrokes.length}`);
  }

  const client = new osc.Client(OSC_HOST, OSC_PORT);
  const speed = opts.speed ?? DEFAULT_SPEED;
  const timingBuffer = opts.timingBuffer ?? DEFAULT_TIMING_BUFFER;
  const penDelayMs = opts.penDelay ?? PEN_DELAY_MS;

  if (!opts.dryRun) {
    client.send('/speed', speed);
    await sleep(MSG_DELAY_MS);
  }

  const startTime = new Date();
  console.log(`Start: ${startTime.toLocaleTimeString()}`);
  await draw(client, orderedStrokes, speed, timingBuffer, opts.dryRun, opts.file, startFrom, { penDelayMs });
  const endTime = new Date();
  console.log(`End: ${endTime.toLocaleTimeString()} (${((endTime - startTime) / 60000).toFixed(1)} min)`);

  client.close();
}

// --- Exports (for web-server.js) ---
if (require.main === module) {
  main().catch((err) => { console.error(err); process.exit(1); });
} else {
  module.exports = {
    parseSvgPaths, computeBbox,
    computeOrder, applyOrder, loadOrComputeOrder,
    loadProgress, saveProgress, clearProgress,
    draw, sleep,
    PAPER_SIZES, DEFAULT_PAPER, DEFAULT_SPEED, DEFAULT_TIMING_BUFFER, MIN_DIST_MM, PEN_DELAY_MS,
  };
}
