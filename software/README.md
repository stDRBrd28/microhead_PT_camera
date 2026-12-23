# micro PTZ v6 — 制御ソフト（試作 0.4）

```
software/
├─ PROTOCOL.md            Pi ⇔ RP2040 のシリアルプロトコル
├─ firmware/              RP2040-Zero ファーム（C / Pico SDK）
│   ├─ src/ptz_core.c,h   制御の中身（ハード非依存：角度の閉ループ、差動、速度プロファイル、プロトコル）
│   ├─ src/main.c         ハード部分（MT6701×2, DRV8833, UART/USB, フラッシュ保存, LED）
│   └─ test/host_test.c   PC 上で ptz_core をモータの模型相手に試験
└─ pi/                    Raspberry Pi 側 Web アプリ（Python / FastAPI）
    ├─ microptz/          サーバ本体 ＋ static/（画面）。tracker.py が被写体追従、recorder.py が録画、notify.py が通知、webrtc.py が H.264/WebRTC 配信
    ├─ tests/             test_limits.py（可動範囲・天井付け）、test_mount.py（取り付けの向き）、test_tracking.py（追従）、test_recording.py（録画・通知）、test_webrtc.py（WebRTC）— 模擬の部屋で試験
    ├─ config.example.toml
    └─ deploy/            systemd ユニット（ustreamer, microptz）
```

できること（試作 0.4）：ライブ表示（**H.264/WebRTC** または MJPEG）／押している間動く十字キー・矢印キー／映像クリックでその点を中央へ／位置マップのクリックで移動／プリセット（`home` はホームボタン）／巡回／プライバシーモード（チルトを −20° にして映像を止める）／スナップショット／天井逆さ吊り／パスワードログイン／スマホ表示／**被写体追従**／**イベント録画・手動録画**／**スマホへの通知**（下記）。

## 映像の送り方（WebRTC と MJPEG）

映像の下の選択で端末ごとに選べます（初期は「自動」）。

| 方式 | 中身 | 通信量（720p・15 コマ/秒） | 向いている場面 |
|---|---|---|---|
| WebRTC（H.264） | Pi のハードウェアエンコーダで H.264 に圧縮して送る | 0.8〜4 Mbps（設定 → 映像 で選ぶ。初期 1.5 Mbps） | Wi-Fi、スマホ、外出先（VPN 経由） |
| MJPEG | カメラの JPEG をそのまま送る | 約 10〜18 Mbps（見込み） | 同じ LAN で遅延をいちばん小さくしたいとき・WebRTC が使えないとき |

* 「自動」は WebRTC を試し、つながらなければ MJPEG に切り替えます。右上の表示（例：`H.264 1.4 Mbps · 15 fps`／`MJPEG`）で今の方式が分かります。
* 仕組み：追従・録画は今までどおり ustreamer の MJPEG を使います。WebRTC を見ている人がいる間だけ、MediaMTX（Web アプリが起動する中継サーバ）が ffmpeg を動かし、MJPEG → H.264 に変換します。最後の人が閉じて 15 秒たつと止まります。
* ログインとプライバシーモードは WebRTC にも効きます（プライバシーモードにすると見ている人の接続を切り、新しい接続も受けません）。映像そのものは UDP 8189 番で届きます（暗号化あり）。
* ページを裏に回して 30 秒たつと映像を止め、戻すとつなぎ直します（Pi とスマホの電池の節約）。
* MediaMTX が入っていなければ、画面は MJPEG だけで動きます。

## 取り付けの向き

「設定」の先頭にある2つのスイッチを、実際の取り付けに合わせます。

| スイッチ | 入れるとき | 変わるもの |
|---|---|---|
| 天井に逆さ吊り | 本体を天井に逆さに付けた | 操作の上下左右、チルトの範囲（−75〜+20°）、映像の回転 |
| カメラモジュールを上下逆に取り付け | モジュールをヘッドの中で上下逆に付けた。フレキを上から出す r6 の組み方がこれにあたる（初期値はオフ） | 映像の回転だけ |

* 両方入れると回転は打ち消し合い、カメラの映像がそのまま正立します。先に「天井に逆さ吊り」を合わせ、それでも映像が逆さまならモジュールの方を切り替えます。
* ライブ映像・再生・スナップショット・通知の写真は、どの組み合わせでも正立します。人物・顔の検出も、正立させた画像で行います。
* ダウンロードした録画（AVI）は、カメラの映像を圧縮し直さずに保存しているので回転しません。片方だけ入れているときは逆さまに再生されるので、再生ソフト側で 180° 回してください。
* 設定を変えると、過去の録画の表示も新しい向きで回転します。変えた時点で追従は止まります。

## 被写体追従

画面の「追従」カードでモードを選びます。追っている対象は映像に枠で表示されます。

| モード | 何を追うか | 備考 |
|---|---|---|
| 動体 | 動いたもの（人・ペットの区別なし） | カメラが止まっている間に動きを探し、見つけたらその見た目を追う |
| 人物 | 人の全身（OpenCV の HOG 検出） | 重い。Zero 2 W では 1 秒に 1 回程度の検出になる見込み（未計測） |
| 顔 | 顔（Haar、または YuNet モデルがあればそちら） | 正面向きの顔向け |
| 指定 | 映像をドラッグで囲んだもの | どのモードでも、映像をドラッグすればその対象に切り替わる。囲んだ中で動いているものがあれば、それに合わせて枠を直す |

* チルトを大きく傾けて真上・真下付近を追うと、対象が真上・真下を越えたときにパンが大きく回るので、見失いやすくなります。
* 静音のため、対象が画面中央の範囲（左右 ±10%、上下 ±12%）から出たときだけ動きます。小さな揺れでは動きません。動いている対象は 0.5 秒先を狙います。
* 追従中の速度（初期 20°/s）と、見失ってからホームに戻るまでの秒数（初期 8 秒、0 で戻らない）は追従カードで変えられます。ホームは `home` という名前のプリセット（無ければ追従を始めた位置）。
* 手動操作（十字キー・クリック・プリセット・ホーム・停止）、巡回の開始、プライバシーモードで追従はオフになります。プライバシーモード中は追従を始められません。
* 映像の解析は Pi の上で、縮小デコード（1/4）した画像で行います。PC での処理時間は 1 フレーム約 1 ms、画面に fps と処理時間が出ます。
* 追従には OpenCV 4.x が必要です（5.x は Haar・HOG 検出器が無くなったため不可）。入っていなければ追従だけが使えず、ほかは動きます。

**顔検出を YuNet にする**（任意・Haar より横顔や暗さに強い）：OpenCV の公式モデル集 opencv_zoo の `face_detection_yunet` の ONNX ファイルを `face_detection_yunet.onnx` という名前でデータフォルダ（Pi は `/var/lib/microptz/`、シミュレーションは `sim-data\`）に置きます。Pi の apt 版 OpenCV（4.6）では 2022mar 版のモデルを使ってください（2023mar 版は OpenCV 4.8 以降が必要とされています）。

## 録画

映像の下の「録画」カードで操作します。

* **イベント録画**（スイッチ）：動きがあると、その 3 秒前から、動きが止まって 5 秒後までを録画します。追従中は、追っている間ずっと録画を続けます。
* **● 録画**（映像の下のボタン）：手動録画です。押すと始まり、もう一度押すと止まります。
* **一覧と再生**：日付ごとにサムネイルが並び、押すと再生します（一時停止・シーク・2×／4×・前後の録画へ）。「保護」した録画は自動削除しません。ダウンロードは AVI（Motion-JPEG）で、VLC などで再生できます。
* **容量**：最大容量（初期 4 GB）か保存日数（初期 14 日）を超えると、古いものから消します。microSD の空きが 0.5 GB を切ったときも消します。
* 動きの感度・人物判定・前後の秒数・1 秒あたりのコマ数（初期 10）・容量と日数は「設定」で変えられます。
* プライバシーモード中は、検知も録画もしません（手動録画も止まります）。
* カメラが動いている間（手動操作・巡回の移動中）は、自分の動きを誤検知しないよう動き検知を休みます。

仕組み：カメラの JPEG をそのまま AVI に詰めるので、Pi で再エンコードしません（CPU をほとんど使わない代わりに、ファイルは 720p・10 コマ/秒で 1 分あたり約 50〜90 MB）。電源が落ちて途中で切れた録画は、次の起動時に、そこまでのコマで修復します。保存先は `config.toml` の `[recording] dir` で変えられます。

## 通知

「通知の設定」で送り先をオンにし、「保存してテスト送信」で確かめてから「通知」スイッチを入れます。動きを検知してから約 1 秒後に、そのときの写真を送ります。

| 送り先 | 用意するもの |
|---|---|
| ntfy | スマホに ntfy アプリを入れ、設定画面のトピックを購読する。公開サーバ ntfy.sh ではトピック名が合言葉代わりなので、自動で作られる長い名前のまま使う。写真は ntfy のサーバに数時間置かれる |
| Discord | チャンネルのウェブフック URL |
| Telegram | @BotFather で作ったボットのトークンと、送り先のチャット ID |
| Webhook | JSON（`text`, `kind`, `time`, `link`, `image_jpeg_base64`）を POST する先。Home Assistant や Slack の Incoming Webhook など |

* 次の通知まで最低何秒あけるか（初期 300 秒）、人を検知したときだけ、時間帯の限定（例：外出中の 9:00〜18:00、日をまたぐ指定も可）を選べます。
* 「このカメラのアドレス」に `http://microptz.local` などを入れると、通知にそのイベントを開くリンクが付きます（外から開くには Tailscale などの VPN が必要）。
* LINE は、写真付きで送れる LINE Notify が 2025 年 3 月に終了したため対応していません。
* トークンや Webhook URL は `/var/lib/microptz/notify.json`（所有者だけが読める）に保存され、画面には末尾 4 文字しか表示しません。

## PC で試す（シミュレーション）

本体がなくても、模擬の RP2040 とカメラ（部屋のパノラマを切り出した映像。部屋の中を人が行き来しています）で画面を確認できます。

```powershell
cd software\pi
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python -m microptz --sim
```

ブラウザで http://127.0.0.1:8000 を開きます。プリセットなどは `sim-data\` に保存されます。

追従の試験（模擬の部屋で、歩く人を「動体」と「指定」で追えるか。約 2 分）：

```powershell
.venv\Scripts\python tests\test_tracking.py
```

模擬映像の人は絵なので、「人物」「顔」の検出器は反応しないことがあります（試験ではエラーなく動くことだけ確認）。

可動範囲の試験（約 20 秒。正立と天井付けの両方で、チルト −20〜75° の端まで動くか）：

```powershell
.venv\Scripts\python tests\test_limits.py
```

取り付けの向きの試験（約 2 分。机と天井、モジュールの正と逆の 4 通りで、映像・クリック・追従の向きが合うか）：

```powershell
.venv\Scripts\python tests\test_mount.py
```

模擬の部屋では、人が本棚の前を通るときに「人物」の追従が外れやすくなります（取り付けの向きとは無関係）。この試験は本棚を避けた範囲で行います。

録画・通知の試験（約 1〜2 分。通知は PC の中の模擬サーバに送るので、外には何も送りません）：

```powershell
.venv\Scripts\python tests\test_recording.py
```

**シミュレーションで WebRTC を使う**：ffmpeg と、MediaMTX の Windows 版（[公式リリース](https://github.com/bluenviron/mediamtx/releases) の `mediamtx_v1.22.1_windows_amd64.zip`）が要ります。展開した場所を書いた設定ファイルを作り、それを付けて起動します。

```toml
# sim.toml
[webrtc]
mediamtx = "C:/tools/mediamtx/mediamtx.exe"
bind = "127.0.0.1"        # この PC の中だけで試す
```

```powershell
.venv\Scripts\python -m microptz --sim --config sim.toml --host 127.0.0.1 --port 8000 --data sim-data
```

WebRTC の試験（約 30 秒。MediaMTX が無ければその部分は飛ばします）：

```powershell
$env:MICROPTZ_MEDIAMTX = "C:/tools/mediamtx/mediamtx.exe"; .venv\Scripts\python tests\test_webrtc.py
```

## ファーム（RP2040-Zero）

ビルドには Pico SDK（1.5.1 以降）が要ります。いちばん簡単なのは VS Code の公式拡張「Raspberry Pi Pico」で `software/firmware` を開いてビルドする方法です。手動なら：

```
cd software/firmware
mkdir build && cd build
cmake -DPICO_SDK_PATH=/path/to/pico-sdk ..
make -j4            # -> microptz_fw.uf2
```

BOOT ボタンを押しながら側面の USB-C をつなぎ、出てきたドライブに `microptz_fw.uf2` をコピーします。以後は USB のシリアル（115200）に `REBOOT BOOT` と送れば書込みモードに入ります。

**初回の立ち上げ手順**（USB シリアル端末から。コマンドは手打ちでも通ります）

1. `STATE?` — 角度が読めているか（LED：黄＝センサ待ち、緑＝OK）。手で回して値が変わることを確認。
2. 向きの確認：まず `STATE?` を見ながら手でパンを**上から見て時計回り**に回し、pan の値が増えるか（減るなら `CFG sdir0 -1`）。次に `VEL 5 0` を数回送る。モータの向きが逆だと数度動いたところで安全停止（mode `F`, flags `02`）するので、`CFG mdir0 -1` → `CLEAR` でやり直し。内軸（チルト）も同様に `sdir1` / `mdir1`（`VEL 0 5`）。
3. 正面・水平に合わせて `CAL PAN0`、`CAL TILT0`、最後に `SAVE`。
4. `GOTO 90 0` → `GOTO 0 20` などで動きを確認。行き過ぎるなら `kp0` を下げる、止まりきらないなら `dmin0` を上げる。一定速で回したときの duty を `kv0` / `kv1` に入れると追従が良くなります（`PROTOCOL.md` の CFG 表）。

PC での制御部の試験（Pico SDK 不要。C コンパイラだけ）：

```
cd software/firmware
gcc -O2 -std=c11 -Isrc test/host_test.c src/ptz_core.c -o host_test -lm && ./host_test
```

## Raspberry Pi Zero 2 W のセットアップ

Raspberry Pi OS Lite（64bit, Bookworm）を想定。

1. `/boot/firmware/config.txt` に追記して再起動：
   ```
   dtoverlay=dwc2,dr_mode=host   # ポゴピン経由の USB（ハブ → カメラ・LAN）をホストで使う
   enable_uart=1
   dtoverlay=disable-bt          # GPIO14/15 を RP2040 との UART に
   ```
   `sudo raspi-config` → Interface → Serial Port：ログインシェル＝No、ハードウェア＝Yes。
2. パッケージとユーザー：
   ```
   sudo apt install -y ustreamer ffmpeg python3-venv python3-opencv opencv-data
   # MediaMTX（WebRTC の中継。64bit OS は arm64、32bit OS は armv7 を選ぶ）
   curl -L -o /tmp/mediamtx.tar.gz https://github.com/bluenviron/mediamtx/releases/download/v1.22.1/mediamtx_v1.22.1_linux_arm64.tar.gz
   sudo tar -xzf /tmp/mediamtx.tar.gz -C /usr/local/bin mediamtx
   sudo useradd -r -s /usr/sbin/nologin -G video,dialout microptz
   sudo mkdir -p /opt/microptz /etc/microptz
   sudo cp -r pi /opt/microptz/
   sudo python3 -m venv --system-site-packages /opt/microptz/venv   # apt の OpenCV・numpy を使う
   sudo /opt/microptz/venv/bin/pip install fastapi "uvicorn[standard]" pyserial httpx
   sudo cp /opt/microptz/pi/config.example.toml /etc/microptz/config.toml
   ```
3. パスワード：`/opt/microptz/venv/bin/python -m microptz passwd`（`/opt/microptz/pi` で実行）で出た行を `/etc/microptz/config.toml` の `[auth]` に貼る。
4. サービス：
   ```
   sudo cp /opt/microptz/pi/deploy/*.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable --now ustreamer microptz
   ```
5. ブラウザで `http://<ホスト名>.local/`（例：ホスト名を `microptz` にすれば `http://microptz.local/`）。

**有線 LAN**：右側面の micro-USB に LAN アダプタを挿すだけです。Raspberry Pi OS の NetworkManager は有線を Wi-Fi より優先するので、挿せば自動で有線に切り替わり、抜けば Wi-Fi に戻ります（画面右上の表示が「有線LAN」／「Wi-Fi」に変わる）。

**外出先から見る**：ルーターのポート開放はせず、Tailscale などの VPN を Pi に入れてください。WebRTC も VPN のアドレスでそのままつながります（MediaMTX は Pi のすべてのネットワークのアドレスをブラウザに伝えます）。VPN を使わずに外から見る場合だけ、`config.toml` の `[webrtc]` の `hosts`（外から見えるアドレス）や `stun` が要ります。

## 未確認のこと（実機で確かめる）

* ファーム 0.2.0 は Pico SDK 2.2.0 でビルドできることと、制御部 `ptz_core.c` の PC での試験 45 項目まで確認しています。実機には書き込んでいません。
* PID の値はモータの模型で決めた初期値です。実機で上の手順 4 のとおり調整してください。
* ustreamer のオプション名（特に `--encoder=HW`）はインストールされた版の `--help` で確認してください。
* カメラが出せる解像度・fps は `v4l2-ctl --list-formats-ext` で確認し、`ustreamer.service` を合わせてください。
* 追従は模擬の部屋でのみ確認しています（動体・指定で、歩く人を常に画面内に収め続けた。中心からのずれは平均 4° 前後）。実機で確かめること：
  * Zero 2 W での処理速度。特に「人物」（HOG）。重すぎる場合は「動体」か「指定」を使ってください。
  * `config.toml` の `camera.latency`（撮影から Pi に届くまでの遅れ、初期 0.12 秒）。追従がカメラの動きに対して行き過ぎる・遅れる場合はここを調整します。
  * 実際の部屋の照明のちらつきや、カーテンの揺れで「動体」が反応しないか。
* 録画・通知は模擬の部屋と模擬の通知先でのみ確認しています。実機で確かめること：
  * 動き検知の誤報（照明のちらつき、カーテン、テレビ、夜間のノイズ）。多ければ「設定 → 録画」で感度を下げる。
  * ntfy・Discord・Telegram への実際の送信（模擬サーバでは形式だけ確認）。特に ntfy の日本語タイトル（RFC 2047 で送っています）。
  * 録画中の Pi の負荷と microSD の書き込み速度（720p・10 コマ/秒で約 1 MB/秒）。
  * H.264/WebRTC は PC（ソフトウェアの libx264、Windows 版 MediaMTX 1.22.1、Chromium 系ブラウザ）でのみ確認しています。実機で確かめること：
  * Pi のハードウェアエンコーダ（`h264_v4l2m2m`）が動くか。`ls /dev/video11` と `ffmpeg -hide_banner -encoders | grep v4l2m2m` で確認。設定 → 映像 に「圧縮 Pi のハードウェア」と出れば使われています。
  * ffmpeg が MJPEG を展開する CPU 負荷（未計測）と、追従・録画と同時に動かしたときの余裕。重ければ画質を「低」にするか、ustreamer の解像度を下げる。
  * 遅延（MJPEG より H.264 の圧縮のぶん遅れる見込み。未計測）。
  * iPhone の Safari での再生。Pi のエンコーダの H.264 プロファイルが合わずに映らない場合は、「自動」なら 15 秒ほどで MJPEG に切り替わります。
  * 古い・新しい MediaMTX：設定に知らない項目があると MediaMTX は起動しないため、アプリはその項目を外して起動し直します（ログに出ます）。動作を確認したのは 1.22.1 です。
* 時計：Pi Zero 2 W には時計用の電池がないので、起動時にネットの時刻（NTP）が取れないと録画の時刻がずれます。インターネットにつながらない有線 LAN だけで使う場合は注意。
