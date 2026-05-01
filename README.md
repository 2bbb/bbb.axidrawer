# axidrawer

AxiDraw SE/A3 を OSC 経由でリアルタイム制御する Python ブリッジ。

EBB (EiBotBoard) のシリアルコマンドを OSC メッセージに変換し、Max/MSP や openFrameworks 等からプロッターを直接操作できる。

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
```

## Run

```bash
.venv/bin/python main.py
```

起動後のフロー:

1. 手動でアームを原点（左下）に配置する
2. `/calibrate` を送信 → 現在位置が (0, 0) になる
3. 以降、OSC コマンドで操作

`Ctrl+C` で終了（ペンを上げてモーターを解放）。

## OSC Commands

受信ポート: `9000` (UDP)

| Address | Args | Description |
|---|---|---|
| `/move` | `x(float) y(float)` | 絶対座標に移動 (mm) |
| `/rmove` | `dx(float) dy(float)` | 相対移動 (mm) |
| `/pen` | `state(int)` | 0=UP, 1=DOWN |
| `/pen_height` | `value(float)` | ペンダウン高さ 0.0〜1.0 |
| `/speed` | `value(float)` | 移動速度 (mm/s), 1〜380 |
| `/home` | — | ペンを上げて原点 (0,0) に戻る |
| `/motors` | `state(int)` | 0=モーター解放, 1=モーター有効 |
| `/calibrate` | — | 現在位置を (0,0) に設定 (EBB リセット) |
| `/status` | — | 現在状態を `127.0.0.1:9001` に返信 |

### Status Reply

`/status` に対する応答が `127.0.0.1:9001` (UDP) に送信される:

| Address | Args |
|---|---|
| `/status` | `x(float) y(float) pen_down(int) speed(float)` |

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

## Configuration

`config.py` を編集:

| Key | Default | Description |
|---|---|---|
| `SERIAL_PORT` | `/dev/tty.usbmodem1301` | EBB のシリアルポート |
| `OSC_PORT` | `9000` | OSC 受信ポート |
| `OSC_REPLY_HOST` | `127.0.0.1` | `/status` 応答先ホスト |
| `OSC_REPLY_PORT` | `9001` | `/status` 応答先ポート |
| `DEFAULT_SPEED` | `50.0` | 初期移動速度 (mm/s) |

## SVG 描画 (Node.js)

`draw-svg.js` — SVG ファイルをパースして OSC 経由でプロッターに描画させるスクリプト。

### Setup

```bash
npm install
```

### Usage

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

### Examples

```bash
# A3・マージン20mmで描画
node draw-svg.js drawing.svg --paper a3 --margin 20 --speed 30

# 描画前に座標範囲を確認
node draw-svg.js drawing.svg --paper a3 --margin 20 --bbox

# 中断後に再開
node draw-svg.js drawing.svg --paper a3 --margin 20 --speed 30 --resume

# timing-buffer を調整（モーターが脱調する場合は大きくする）
node draw-svg.js drawing.svg --paper a3 --margin 20 --speed 50 --timing-buffer 1.6
```

### Notes

- SVG の `<path>` 要素のみ対応（`<rect>`, `<circle>` 等は未対応）
- `viewBox` と用紙サイズからスケールを自動計算。アスペクト比を保持してフィット
- ベジェ曲線は 0.3mm 未満の点を間引いて送信ポイント数を削減
- ストローク順を最近傍法で自動最適化。ペンアップ中の移動距離を大幅削減（例: 1162m → 19m）
- ペンの上げ下げ・移動タイミングはスクリプトが自動制御。Pythonサーバー側のキューが溢れないよう、各移動の完了を待ってから次のコマンドを送信する

## Project Structure

```
main.py          エントリポイント
config.py        設定
ebb.py           EBB シリアル通信レイヤー
plotter.py       状態管理・座標変換 (CoreXY)
osc_server.py    OSC 受信・ディスパッチ
draw-svg.js      SVG 描画スクリプト (Node.js)
package.json     Node.js 依存パッケージ
```

## Notes

- AxiDraw SE/A3 は CoreXY 機構 (Motor1+Motor2=横, Motor1-Motor2=縦)
- 移動範囲: X=430mm (横), Y=297mm (縦)
- 分解能: 80 steps/mm
- EBB の `SM` コマンドは中断不可. 移動中の新コマンドはキューイングされる
