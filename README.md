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

## Project Structure

```
main.py          エントリポイント
config.py        設定
ebb.py           EBB シリアル通信レイヤー
plotter.py       状態管理・座標変換 (CoreXY)
osc_server.py    OSC 受信・ディスパッチ
```

## Notes

- AxiDraw SE/A3 は CoreXY 機構 (Motor1+Motor2=横, Motor1-Motor2=縦)
- 移動範囲: X=430mm (横), Y=297mm (縦)
- 分解能: 80 steps/mm
- EBB の `SM` コマンドは中断不可. 移動中の新コマンドはキューイングされる
