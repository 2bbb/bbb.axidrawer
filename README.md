# axidrawer

AxiDraw SE/A3 制御ツール。用途に応じて 2 つのモードを使い分ける。

| モード | 用途 | 起動 |
|---|---|---|
| **Web UI 版**（Python） | SVG ファイルを最適化して描画 | `npm run plot` |
| **リアルタイム OSC 版** | Max/MSP・oF からリアルタイム制御 | `python main.py` |

## Prerequisites

- macOS / Linux
- Python 3.10+
- AxiDraw SE/A3 (EBB ファームウェア v2.8+)
- USB 接続

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# SVG 描画 (OSC 版) を使う場合のみ
npm install
```

---

## Web UI 版（Python オールインワン）

SVG ファイルをブラウザからアップロードして描画する。OSC 不要、Node.js 不要。

```
Browser ←→ plot_server.py (FastAPI + WebSocket) → draw_engine.py → EBB
               ↑
           svg_parser.py / stroke_optimizer.py / motion_planner.py
```

### Run

```bash
npm run plot
# または
.venv/bin/uvicorn plot_server:app --host 127.0.0.1 --port 3000
```

ブラウザで `http://localhost:3000` を開く。EBB は起動時に自動接続。`Ctrl+C` で終了。

### 機能

- SVG ドラッグ&ドロップ / ファイル選択
- 用紙サイズ・マージン指定（A2〜A4, Letter, カスタム）
- ストロークのプレビュー表示（描画前確認）
- BBox 計算 + 端点移動（左上/右下コーナー確認）
- ペン高さ・バッファ調整
- ストローク最適化（最近傍順序 + ギャップマージ）
- 描画進捗リアルタイム表示 / 途中再開

### 最適化アルゴリズム

**ストローク順序**  
最近傍法でストローク順を並び替え、ペンアップ移動を最小化。

**ギャップマージ (Plan D)**  
隣接ストローク間のギャップが `merge_threshold`（デフォルト 1.5mm）以下の場合、ペンを下ろしたまま接続。
ペンアップ/ダウン 1 回あたり約 450ms のオーバーヘッドを削減。

**速度プロファイル (Plan C)**  
セグメント間の角度からジャンクション速度を計算:

```
v_junction = v_max × (cos(θ) + 1) / 2
```

直線継続: 速度維持、鋭角: 減速、U ターン: 停止。前向き/後ろ向きスイープで実現可能な速度を確定。

**FIFO 先送り (Plan B)**  
各 LM コマンドを移動時間の 90% で送信し、EBB FIFO に次のコマンドを先読み。
ストローク内は `clear=0` でアキュムレータを継続し速度の不連続を解消。

### REST API

| Method | Path | 説明 |
|---|---|---|
| POST | `/api/upload` | SVG アップロード |
| POST | `/api/bbox` | BBox 計算 + 警告取得 |
| POST | `/api/preview` | プレビュー用ストローク取得（2mm 解像度） |
| POST | `/api/draw` | 描画開始（バックグラウンド） |
| POST | `/api/draw/stop` | 描画キャンセル |
| POST | `/api/move` | 指定座標に移動（ペンアップ） |
| POST | `/api/pen` | ペン高さ / バッファ / 状態設定 |
| GET  | `/api/status` | 現在状態取得 |
| WS   | `/ws` | リアルタイムログ・進捗通知 |

---

## リアルタイム OSC 版（Node.js + main.py）

Max/MSP・openFrameworks 等から OSC でリアルタイム制御する構成。
コマンドを即時キューに積み、モーターを外部からダイレクト操作できる。

```
Max/MSP / oF ──OSC──> main.py (Python) → EBB
                         ↑
                 draw-svg.js (Node.js) で SVG 描画も可能
```

### Run

```bash
# Python OSC サーバー起動（先に起動する）
.venv/bin/python main.py

# SVG 描画（別ターミナル）
npm run draw -- drawing.svg --paper a3 --margin 20 --speed 50
```

起動後のフロー:

1. 手動でアームを原点（左下）に配置する
2. `/calibrate` を送信 → 現在位置が (0, 0) になる
3. 以降、OSC コマンドで操作

`Ctrl+C` で終了（ペンを上げてモーターを解放）。

### OSC Commands

受信ポート: `9000` (UDP)

| Address | Args | Description |
|---|---|---|
| `/move` | `x(float) y(float)` | 絶対座標に移動 (mm) |
| `/rmove` | `dx(float) dy(float)` | 相対移動 (mm) |
| `/pen` | `state(int)` | 0=UP, 1=DOWN |
| `/pen_height` | `value(float)` | ペンダウン高さ 0.0〜1.0 |
| `/pen_delay_buffer` | `value(int)` | 遅延バッファ (ms) |
| `/speed` | `value(float)` | 移動速度 (mm/s), 1〜380 |
| `/home` | — | ペンを上げて原点 (0,0) に戻る |
| `/motors` | `state(int)` | 0=モーター解放, 1=モーター有効 |
| `/calibrate` | — | 現在位置を (0,0) に設定 (EBB リセット) |
| `/status` | — | 現在状態を `127.0.0.1:9001` に返信 |

### Status Reply

`/status` に対する応答が `127.0.0.1:9001` (UDP) に送信される:

| Address | Args |
|---|---|
| `/status` | `x(float) y(float) pen_down(int) speed(float) pen_height(float) pen_delay_buffer_ms(int) pen_delay_ms(int)` |

### テスト送信

```python
from pythonosc import udp_client
c = udp_client.SimpleUDPClient("127.0.0.1", 9000)

c.send_message("/calibrate", [])
c.send_message("/speed", [100.0])
c.send_message("/move", [100.0, 50.0])
c.send_message("/pen", [1])
c.send_message("/move", [200.0, 100.0])
c.send_message("/pen", [0])
c.send_message("/home", [])
```

### SVG 描画 (draw-svg.js)

```bash
node draw-svg.js <file.svg> [options]
```

| オプション | 説明 |
|---|---|
| `--paper <name>` | 用紙サイズ: `a3`（デフォルト）, `a4`, `b4`, `b5` |
| `--width <mm>` | 用紙幅を直接指定 (mm) |
| `--height <mm>` | 用紙高さを直接指定 (mm) |
| `--margin <mm>` | 上下左右の均一マージン (mm) |
| `--margin-x <mm>` | 左右マージン (mm)（`--margin` を上書き） |
| `--margin-y <mm>` | 上下マージン (mm)（`--margin` を上書き） |
| `--speed <mm/s>` | 描画速度（デフォルト: 50） |
| `--timing-buffer <n>` | 移動完了待ち係数（デフォルト: 1.4）。大きいほど安全だが遅くなる |
| `--no-optimize` | ストローク順の最適化をスキップ |
| `--resume` | 前回の進捗ファイルから再開 |
| `--bbox` | バウンディングボックスを表示して終了（描画しない） |
| `--dry-run` | OSC を送信せずにストローク情報だけ表示 |

### Configuration

`config.py` を編集:

| Key | Default | Description |
|---|---|---|
| `SERIAL_PORT` | `/dev/tty.usbmodem1301` | EBB のシリアルポート（自動検出にフォールバック） |
| `OSC_PORT` | `9000` | OSC 受信ポート |
| `OSC_REPLY_HOST` | `127.0.0.1` | `/status` 応答先ホスト |
| `OSC_REPLY_PORT` | `9001` | `/status` 応答先ポート |
| `DEFAULT_SPEED` | `50.0` | 初期移動速度 (mm/s) |

---

## Project Structure

```
# Web UI 版（Python）
plot_server.py      FastAPI サーバー（Web UI + EBB 制御）
svg_parser.py       SVG → ストローク変換（svg.path ライブラリ）
stroke_optimizer.py ストローク順序最適化 + ギャップマージ（Plan C/D）
motion_planner.py   速度プロファイル計算（ジャンクションブレンド）
draw_engine.py      asyncio 描画エンジン（FIFO 先送り）
public/index.html   ブラウザ UI

# リアルタイム OSC 版
main.py             エントリポイント（OSC 版）
config.py           設定
osc_server.py       OSC 受信・ディスパッチ
draw-svg.js         SVG 描画スクリプト（Node.js）
package.json        Node.js 依存パッケージ

# 共用
ebb.py              EBB シリアル通信レイヤー
plotter.py          状態管理・座標変換 (CoreXY)
requirements.txt    Python 依存パッケージ
```

## Notes

- AxiDraw SE/A3 は CoreXY 機構 (Motor1+Motor2=横, Motor1-Motor2=縦)
- 移動範囲: X=430mm (横), Y=297mm (縦)
- 分解能: 80 steps/mm
- シリアルポートは `/dev/tty.usbmodem*` を自動検出（見つからない場合は `SERIAL_PORT` 環境変数または `config.py` を参照）
