'use strict';

const express = require('express');
const http = require('http');
const WebSocket = require('ws');
const multer = require('multer');
const path = require('path');
const fs = require('fs');
const os = require('os');
const { spawn } = require('child_process');
const osc = require('node-osc');

const {
  parseSvgPaths, computeBbox,
  loadOrComputeOrder, applyOrder, loadProgress,
  draw, sleep,
  PAPER_SIZES, DEFAULT_SPEED, DEFAULT_TIMING_BUFFER, MIN_DIST_MM, PEN_DELAY_MS,
} = require('./draw-svg');

const WEB_PORT  = process.env.WEB_PORT  || 3000;
const OSC_HOST  = process.env.OSC_HOST  || '127.0.0.1';
const OSC_PORT  = parseInt(process.env.OSC_PORT  || '9000', 10);

// ─── Express / WS setup ──────────────────────────────────────────────────────
const app    = express();
const server = http.createServer(app);
const wss    = new WebSocket.Server({ server });
const upload = multer({ storage: multer.memoryStorage(), limits: { fileSize: 50 * 1024 * 1024 } });

app.use(express.json());
app.use(express.static(path.join(__dirname, 'public')));

// ─── State ───────────────────────────────────────────────────────────────────
let currentSvg     = null;  // string
let currentSvgPath = null;  // temp file path (for cache + progress)
let pythonProc     = null;
let pythonStatus   = 'stopped';
let drawActive     = false;
let drawCancel     = false;
let oscClient      = new osc.Client(OSC_HOST, OSC_PORT);

// ─── WebSocket broadcast ──────────────────────────────────────────────────────
function broadcast(type, data = {}) {
  const msg = JSON.stringify({ type, ...data });
  for (const client of wss.clients) {
    if (client.readyState === WebSocket.OPEN) client.send(msg);
  }
}

// ─── Python process management ───────────────────────────────────────────────
function startPython() {
  if (pythonProc) { broadcast('log', { src: 'sys', line: 'Python already running.' }); return; }
  pythonStatus = 'starting';
  broadcast('python', { status: pythonStatus });

  pythonProc = spawn('python3', ['main.py'], { cwd: __dirname });

  const pipe = (src) => (data) => {
    for (const line of data.toString().split('\n').filter(Boolean)) {
      broadcast('log', { src, line });
      if (line.includes('OSC server listening') || line.includes('Ready.')) {
        pythonStatus = 'running';
        broadcast('python', { status: pythonStatus });
      }
    }
  };
  pythonProc.stdout.on('data', pipe('python'));
  pythonProc.stderr.on('data', pipe('python'));

  pythonProc.on('exit', (code) => {
    broadcast('log', { src: 'sys', line: `[Python exited: code ${code}]` });
    pythonProc   = null;
    pythonStatus = 'stopped';
    broadcast('python', { status: pythonStatus });
  });
}

function stopPython() {
  if (!pythonProc) return;
  pythonProc.kill('SIGTERM');
}

function restartPython() {
  drawCancel = true;
  if (pythonProc) {
    pythonProc.once('exit', () => setTimeout(startPython, 300));
    stopPython();
  } else {
    startPython();
  }
}

// ─── Helpers ─────────────────────────────────────────────────────────────────
function resolveParseOpts(body = {}) {
  const paper  = body.paper ? PAPER_SIZES[body.paper.toLowerCase()] : null;
  const targetW = body.width  ? parseFloat(body.width)  : (paper ? paper.w : null);
  const targetH = body.height ? parseFloat(body.height) : (paper ? paper.h : null);
  const margin  = parseFloat(body.margin  || 0);
  const mx = parseFloat(body.marginX != null ? body.marginX : margin);
  const my = parseFloat(body.marginY != null ? body.marginY : margin);
  return {
    targetW, targetH,
    ml: mx, mr: mx, mt: my, mb: my,
    minDist: body.noMinDist ? 0 : MIN_DIST_MM,
  };
}

// ─── Routes ──────────────────────────────────────────────────────────────────

// Upload SVG
app.post('/api/upload', upload.single('svg'), (req, res) => {
  if (!req.file) return res.status(400).json({ error: 'No file uploaded' });
  currentSvg     = req.file.buffer.toString('utf8');
  currentSvgPath = path.join(os.tmpdir(), 'axidrawer-upload.svg');
  fs.writeFileSync(currentSvgPath, currentSvg);
  res.json({ ok: true, name: req.file.originalname, size: currentSvg.length });
});

// Compute bbox
app.post('/api/bbox', (req, res) => {
  if (!currentSvg) return res.status(400).json({ error: 'No SVG loaded' });
  try {
    const warnings = [];
    const strokes  = parseSvgPaths(currentSvg, { ...resolveParseOpts(req.body), warnings });
    if (!strokes.length) return res.status(400).json({ error: 'No drawable elements found' });
    const bbox = computeBbox(strokes);
    res.json({ ok: true, bbox, strokeCount: strokes.length, warnings });
  } catch (e) {
    res.status(500).json({ error: e.message });
  }
});

// Preview (coarse resolution for fast rendering)
app.post('/api/preview', (req, res) => {
  if (!currentSvg) return res.status(400).json({ error: 'No SVG loaded' });
  try {
    const parseOpts = { ...resolveParseOpts(req.body), minDist: 2.0 };
    const strokes   = parseSvgPaths(currentSvg, parseOpts);
    const paper     = req.body.paper
      ? (PAPER_SIZES[req.body.paper.toLowerCase()] || PAPER_SIZES.a3)
      : PAPER_SIZES.a3;

    // Compact format: array of flat [x,y,x,y,...] with 1-decimal precision
    const compact = strokes.map(s => {
      const a = new Array(s.length * 2);
      for (let i = 0; i < s.length; i++) {
        a[i * 2]     = Math.round(s[i].x * 10) / 10;
        a[i * 2 + 1] = Math.round(s[i].y * 10) / 10;
      }
      return a;
    });

    res.json({ ok: true, paper, strokes: compact, strokeCount: strokes.length });
  } catch (e) {
    res.status(500).json({ error: e.message });
  }
});

// Start drawing
app.post('/api/draw', async (req, res) => {
  if (!currentSvg) return res.status(400).json({ error: 'No SVG loaded' });
  if (drawActive)  return res.status(409).json({ error: 'Already drawing' });

  try {
    const body        = req.body || {};
    const parseOpts   = resolveParseOpts(body);
    const strokes     = parseSvgPaths(currentSvg, parseOpts);
    if (!strokes.length) return res.status(400).json({ error: 'No drawable elements found' });

    let ordered;
    if (body.noOptimize) {
      ordered = strokes;
    } else {
      broadcast('log', { src: 'draw', line: 'Optimizing stroke order...' });
      const { order, reversed } = loadOrComputeOrder(strokes, currentSvgPath, body);
      ordered = applyOrder(strokes, order, reversed);
    }

    const speed        = parseFloat(body.speed        || DEFAULT_SPEED);
    const timingBuffer = parseFloat(body.timingBuffer || DEFAULT_TIMING_BUFFER);
    const penDelayMs   = parseFloat(body.penDelayMs   || PEN_DELAY_MS);
    const startFrom    = body.resume ? loadProgress(currentSvgPath) : 0;

    drawActive = true;
    drawCancel = false;
    res.json({ ok: true, strokeCount: ordered.length, startFrom });

    oscClient.send('/speed', speed);
    await sleep(10);

    broadcast('draw', { active: true, total: ordered.length, current: startFrom });

    draw(oscClient, ordered, speed, timingBuffer, false, currentSvgPath, startFrom, {
      penDelayMs,
      isCancelled: () => drawCancel,
      onProgress:  (i, total) => broadcast('draw', { active: true, current: i + 1, total }),
    })
      .then(() => broadcast('log', { src: 'draw', line: drawCancel ? 'Cancelled.' : 'Drawing complete.' }))
      .catch((e) => broadcast('log', { src: 'draw', line: `Error: ${e.message}` }))
      .finally(() => {
        drawActive = false;
        drawCancel = false;
        broadcast('draw', { active: false });
      });

  } catch (e) {
    drawActive = false;
    res.status(500).json({ error: e.message });
  }
});

// Cancel drawing
app.post('/api/draw/stop', (req, res) => {
  drawCancel = true;
  oscClient.send('/pen', 0);
  res.json({ ok: true });
});

// Move to position (pen stays up)
app.post('/api/move', (req, res) => {
  const { x, y } = req.body || {};
  if (x == null || y == null) return res.status(400).json({ error: 'x and y required' });
  oscClient.send('/pen', 0);
  setTimeout(() => oscClient.send('/move', parseFloat(x), parseFloat(y)), 50);
  res.json({ ok: true });
});

// Pen configuration
app.post('/api/pen', (req, res) => {
  const { height, delayBuffer, state } = req.body || {};
  if (height      != null) oscClient.send('/pen_height',      parseFloat(height));
  if (delayBuffer != null) oscClient.send('/pen_delay_buffer', parseInt(delayBuffer, 10));
  if (state       != null) oscClient.send('/pen', parseInt(state, 10));
  res.json({ ok: true });
});

// Python server controls
app.post('/api/python/start',   (req, res) => { startPython();   res.json({ ok: true, status: pythonStatus }); });
app.post('/api/python/stop',    (req, res) => { stopPython();    res.json({ ok: true }); });
app.post('/api/python/restart', (req, res) => { restartPython(); res.json({ ok: true }); });

// Status
app.get('/api/status', (req, res) => {
  res.json({ python: pythonStatus, drawing: drawActive, hasSvg: !!currentSvg });
});

// ─── Start ───────────────────────────────────────────────────────────────────
server.listen(WEB_PORT, '127.0.0.1', () => {
  console.log(`AxiDrawer Web UI → http://localhost:${WEB_PORT}`);
});

process.on('SIGINT', () => {
  stopPython();
  oscClient.close();
  process.exit(0);
});
