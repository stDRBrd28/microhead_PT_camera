# micro PTZ

指先サイズのパン・チルト監視カメラ（v6）。

| 場所 | 内容 |
|---|---|
| `cad/micro_ptz_v6.py` | ケース・機構の CAD（FreeCAD 0.18 で実行）。STEP/STL/ビューア/干渉チェックを出力 |
| `cad/hat/` | 制御 HAT（KiCad 10）。`hat_design.py` が元データ、`make_outputs.py` で生成・配線・検証・製造データまで。詳細は `cad/hat/README.md` |
| `cad/fpc_path.py` | カメラ FPC（幅 6 mm、長さ 90 mm 前後）のたわみ形状の計算。`fpc_path.json` を出力し、CAD が読む |
| `cad/electronics_v6.md`, `cad/software_v6.md` | 電気・ソフトの構成メモ |
| `software/firmware/` | RP2040 ファーム（Pico SDK） |
| `software/pi/` | Pi Zero 2 W 側のアプリ（配信・制御・Web UI） |
| `software/PROTOCOL.md` | Pi ↔ RP2040 のプロトコル |

`cad/old/v1` … `v5` は旧版の設計履歴です（スクリプト・ビューアのテンプレート・干渉チェックの記録。STEP/STL/ビューアは各スクリプトで再生成できます）。
