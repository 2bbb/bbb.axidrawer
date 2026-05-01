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
const PEN_DELAY_MS = 300;    // pen up/down servo settle time
// <1.0: Node.js sends next command before current finishes → Python queues it
// → EBB FIFO receives next LM before current completes → velocity-continuous motion
const DEFAULT_TIMING_BUFFER = 0.9;
const DEFAULT_SPEED = 50.0;  // mm/s, must match Python default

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

// --- SVG parsing ---

function parseUnits(val) {
  if (typeof val === 'number') return val;
  if (typeof val === 'string') {
    const n = parseFloat(val);
    if (val.endsWith('mm')) return n;
    if (val.endsWith('cm')) return n * 10;
    if (val.endsWith('in')) return n * 25.4;
    if (val.endsWith('pt')) return n * 0.352778;
    return n; // px or unitless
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

const MIN_DIST_MM = 0.3; // skip points closer than this (plotter resolution ~0.1mm)

// opts: { targetW, targetH, mt, mr, mb, ml, minDist }
// targetW/H: content area in mm (paper minus margins already applied by caller)
// mt/mr/mb/ml: margins in mm (offset applied after scaling)
// minDist: minimum distance between consecutive points (0 = no filtering)
function parseSvgPaths(svgContent, opts = {}) {
  const { targetW = null, targetH = null, mt = 0, mr = 0, mb = 0, ml = 0, minDist = MIN_DIST_MM } = opts;

  const parser = new XMLParser({
    ignoreAttributes: false,
    attributeNamePrefix: '',
    isArray: (name) => ['path', 'g', 'line', 'polyline', 'polygon', 'rect', 'circle'].includes(name),
  });
  const doc = parser.parse(svgContent);
  const svg = doc.svg;

  // Determine scale: SVG units -> mm
  let scaleX = 1;
  let scaleY = 1;
  const [, , vw, vh] = svg.viewBox
    ? svg.viewBox.split(/[\s,]+/).map(Number)
    : [0, 0, parseUnits(svg.width) || DEFAULT_PAPER.w, parseUnits(svg.height) || DEFAULT_PAPER.h];

  const wMm = parseUnits(svg.width);
  const hMm = parseUnits(svg.height);

  // Content area = target minus margins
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
    // Fit to default paper preserving aspect ratio
    const scale = Math.min(
      (DEFAULT_PAPER.w - ml - mr) / vw,
      (DEFAULT_PAPER.h - mt - mb) / vh,
    );
    scaleX = scale;
    scaleY = scale;
  }

  const drawW = (vw * scaleX).toFixed(1);
  const drawH = (vh * scaleY).toFixed(1);
  console.log(`SVG viewBox: ${vw}x${vh}  →  ${drawW}x${drawH} mm  offset: (${ml}, ${mt})`);

  // Collect all path `d` strings recursively
  const pathDs = [];
  function collect(node) {
    if (!node || typeof node !== 'object') return;
    if (Array.isArray(node.path)) {
      for (const p of node.path) {
        if (p.d) pathDs.push(p.d);
      }
    }
    // Recurse into groups
    if (Array.isArray(node.g)) {
      for (const g of node.g) collect(g);
    }
  }
  collect(svg);

  // Convert each path to an array of strokes (each stroke = array of {x,y} in mm)
  const strokes = [];
  for (const d of pathDs) {
    const commands = makeAbsolute(parseSVG(d));
    let current = [];
    let cx = 0, cy = 0;
    let subpathStart = { x: 0, y: 0 };
    // For S/T: track the last control point to compute its reflection
    let lastCtrl = null;
    let lastCode = null;

    const push = (x, y) => {
      const pt = { x: x * scaleX + ml, y: y * scaleY + mt };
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
          for (let i = 1; i <= CURVE_STEPS; i++) {
            const pt = cubicBezier(p0, p1, p2, p3, i / CURVE_STEPS);
            push(pt.x, pt.y);
          }
          lastCtrl = p2;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'S': {
          // First control point = reflection of previous cubic's last control point
          const p0 = { x: cx, y: cy };
          const p1 = (lastCode === 'C' || lastCode === 'S') && lastCtrl
            ? { x: 2 * cx - lastCtrl.x, y: 2 * cy - lastCtrl.y }
            : { x: cx, y: cy };
          const p2 = { x: cmd.x2, y: cmd.y2 };
          const p3 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) {
            const pt = cubicBezier(p0, p1, p2, p3, i / CURVE_STEPS);
            push(pt.x, pt.y);
          }
          lastCtrl = p2;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'Q': {
          const p0 = { x: cx, y: cy };
          const p1 = { x: cmd.x1, y: cmd.y1 };
          const p2 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) {
            const pt = quadBezier(p0, p1, p2, i / CURVE_STEPS);
            push(pt.x, pt.y);
          }
          lastCtrl = p1;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'T': {
          // Smooth quadratic: control point = reflection of previous Q's control point
          const p0 = { x: cx, y: cy };
          const p1 = (lastCode === 'Q' || lastCode === 'T') && lastCtrl
            ? { x: 2 * cx - lastCtrl.x, y: 2 * cy - lastCtrl.y }
            : { x: cx, y: cy };
          const p2 = { x: cmd.x, y: cmd.y };
          for (let i = 1; i <= CURVE_STEPS; i++) {
            const pt = quadBezier(p0, p1, p2, i / CURVE_STEPS);
            push(pt.x, pt.y);
          }
          lastCtrl = p1;
          cx = cmd.x; cy = cmd.y;
          break;
        }

        case 'Z':
          push(subpathStart.x, subpathStart.y);
          cx = subpathStart.x;
          cy = subpathStart.y;
          lastCtrl = null;
          break;

        // A (arc) not supported — skipped
      }
      lastCode = cmd.code;
    }
    if (current.length > 0) strokes.push(current);
  }

  return strokes;
}

// --- Path order optimization + cache + progress ---

const PROGRESS_SAVE_INTERVAL = 100; // save progress every N strokes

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
  const sx = new Float32Array(n);
  const sy = new Float32Array(n);
  const ex = new Float32Array(n);
  const ey = new Float32Array(n);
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
    order[step]   = bestIdx;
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

// Send a move and wait for the plotter to physically complete it.
// This keeps the Python queue depth at ~1 and prevents overflow.
async function sendMove(client, x, y, fromX, fromY, speed, timingBuffer) {
  client.send('/move', x, y);
  const dist = Math.hypot(x - fromX, y - fromY);
  const durationMs = Math.max(MSG_DELAY_MS, (dist / speed) * 1000 * timingBuffer);
  await sleep(durationMs);
}

async function draw(client, strokes, speed, timingBuffer, dryRun, file = null, startFrom = 0) {
  const total = strokes.reduce((n, s) => n + s.length, 0);
  console.log(`Strokes: ${strokes.length}  Points: ${total}  Speed: ${speed} mm/s`);
  if (startFrom > 0) console.log(`Resuming from stroke ${startFrom + 1}`);

  let cx = 0, cy = 0;

  for (let i = startFrom; i < strokes.length; i++) {
    const pts = strokes[i];
    if (pts.length === 0) continue;

    process.stdout.write(`\rStroke ${i + 1}/${strokes.length} (${pts.length} pts)  `);

    if (!dryRun) {
      // Pen up, travel to stroke start
      client.send('/pen', 0);
      await sleep(PEN_DELAY_MS);
      await sendMove(client, pts[0].x, pts[0].y, cx, cy, speed, timingBuffer);
      cx = pts[0].x; cy = pts[0].y;

      // Pen down, trace stroke
      client.send('/pen', 1);
      await sleep(PEN_DELAY_MS);
      for (const pt of pts.slice(1)) {
        await sendMove(client, pt.x, pt.y, cx, cy, speed, timingBuffer);
        cx = pt.x; cy = pt.y;
      }
    } else {
      const p0 = pts[0];
      const pn = pts[pts.length - 1];
      console.log(`  (${p0.x.toFixed(1)}, ${p0.y.toFixed(1)}) -> (${pn.x.toFixed(1)}, ${pn.y.toFixed(1)})`);
    }

    // Save progress periodically
    if (file && !dryRun && (i + 1) % PROGRESS_SAVE_INTERVAL === 0) {
      saveProgress(file, i + 1);
    }
  }

  if (!dryRun) {
    client.send('/pen', 0);
    await sleep(PEN_DELAY_MS);
    const homeDist = Math.hypot(cx, cy);
    client.send('/home');
    await sleep(Math.max(MSG_DELAY_MS, (homeDist / speed) * 1000 * timingBuffer));
    if (file) clearProgress(file);
  }

  console.log('\nDone.');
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
  --no-optimize        Skip stroke order optimization
  --no-min-dist        Disable point deduplication (keep all interpolated points)
  --resume             Resume from saved progress
  --bbox               Print bounding box of the drawing and exit
  --dry-run            Print stroke info without sending OSC
`.trim();

function parseArgs(argv) {
  const args = argv.slice(2);
  const opts = {
    file: null, paper: null,
    width: null, height: null,
    margin: 0, marginX: null, marginY: null,
    speed: null, timingBuffer: null, noOptimize: false, noMinDist: false, resume: false, bbox: false, dryRun: false,
  };
  for (let i = 0; i < args.length; i++) {
    const a = args[i];
    if      (a === '--dry-run')              opts.dryRun     = true;
    else if (a === '--no-optimize')          opts.noOptimize = true;
    else if (a === '--no-min-dist')          opts.noMinDist  = true;
    else if (a === '--resume')               opts.resume     = true;
    else if (a === '--bbox')                 opts.bbox       = true;
    else if (a === '--speed'          && args[i+1]) opts.speed         = parseFloat(args[++i]);
    else if (a === '--timing-buffer'  && args[i+1]) opts.timingBuffer  = parseFloat(args[++i]);
    else if (a === '--width'    && args[i+1]) opts.width     = parseFloat(args[++i]);
    else if (a === '--height'   && args[i+1]) opts.height    = parseFloat(args[++i]);
    else if (a === '--paper'    && args[i+1]) opts.paper     = args[++i];
    else if (a === '--margin'   && args[i+1]) opts.margin    = parseFloat(args[++i]);
    else if (a === '--margin-x' && args[i+1]) opts.marginX   = parseFloat(args[++i]);
    else if (a === '--margin-y' && args[i+1]) opts.marginY   = parseFloat(args[++i]);
    else if (!a.startsWith('--'))             opts.file      = a;
  }
  return opts;
}

async function main() {
  const opts = parseArgs(process.argv);
  if (!opts.file) { console.error(USAGE); process.exit(1); }

  // Resolve paper size
  let paperW, paperH;
  if (opts.width && opts.height) {
    paperW = opts.width; paperH = opts.height;
  } else if (opts.paper) {
    const p = parsePaper(opts.paper);
    paperW = p.w; paperH = p.h;
  } else if (opts.width || opts.height) {
    paperW = opts.width; paperH = opts.height; // partial override, other axis from SVG
  } else {
    paperW = DEFAULT_PAPER.w; paperH = DEFAULT_PAPER.h;
  }

  // Resolve margins
  const mx = opts.marginX ?? opts.margin;
  const my = opts.marginY ?? opts.margin;
  const ml = mx, mr = mx, mt = my, mb = my;

  const svgContent = fs.readFileSync(opts.file, 'utf8');
  const strokes = parseSvgPaths(svgContent, { targetW: paperW, targetH: paperH, mt, mr, mb, ml, minDist: opts.noMinDist ? 0 : MIN_DIST_MM });

  if (strokes.length === 0) {
    console.error('No <path> elements found in SVG.');
    process.exit(1);
  }

  // Optimize stroke order (unless skipped or just doing bbox)
  let orderedStrokes;
  if (opts.noOptimize || opts.bbox) {
    orderedStrokes = strokes;
  } else {
    const { order, reversed } = loadOrComputeOrder(strokes, opts.file, opts);
    orderedStrokes = applyOrder(strokes, order, reversed);
  }

  // --bbox: print bounding box and exit
  if (opts.bbox) {
    let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    for (const pts of strokes) {
      for (const p of pts) {
        if (p.x < minX) minX = p.x;
        if (p.y < minY) minY = p.y;
        if (p.x > maxX) maxX = p.x;
        if (p.y > maxY) maxY = p.y;
      }
    }
    console.log(`Bounding box:`);
    console.log(`  Top-left:     (${minX.toFixed(2)}, ${minY.toFixed(2)}) mm`);
    console.log(`  Bottom-right: (${maxX.toFixed(2)}, ${maxY.toFixed(2)}) mm`);
    console.log(`  Size:         ${(maxX - minX).toFixed(2)} x ${(maxY - minY).toFixed(2)} mm`);
    if (paperW && paperH) {
      console.log(`  Paper:        ${paperW} x ${paperH} mm`);
      console.log(`  Margin used:  left=${ml} right=${mr} top=${mt} bottom=${mb} mm`);
    }
    return;
  }

  const startFrom = opts.resume ? loadProgress(opts.file) : 0;
  if (opts.resume && startFrom > 0) {
    console.log(`Progress file found: resuming from stroke ${startFrom + 1}/${orderedStrokes.length}`);
  } else if (opts.resume) {
    console.log('No progress file found, starting from the beginning.');
  }

  const client = new osc.Client(OSC_HOST, OSC_PORT);
  const speed = opts.speed ?? DEFAULT_SPEED;
  const timingBuffer = opts.timingBuffer ?? DEFAULT_TIMING_BUFFER;

  if (!opts.dryRun) {
    client.send('/speed', speed);
    await sleep(MSG_DELAY_MS);
  }

  const startTime = new Date();
  console.log(`Start: ${startTime.toLocaleTimeString()}`);

  await draw(client, orderedStrokes, speed, timingBuffer, opts.dryRun, opts.file, startFrom);

  const endTime = new Date();
  const elapsedMin = ((endTime - startTime) / 60000).toFixed(1);
  console.log(`End:   ${endTime.toLocaleTimeString()} (${elapsedMin} min)`);

  client.close();
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
