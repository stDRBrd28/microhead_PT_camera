# HAT 部品表（LCSC）

LCSC で全 54 部品（30 品目）の購入先を選びました。在庫と価格は **2026-12-20 時点**（J3 のみ 12-21）の値で、変わります。

- 型番と LCSC 番号の元データは `hat_design.py`（各部品の `Manufacturer` / `MPN` / `LCSC` / `Note`）です。
- `make_outputs.py` を実行すると、次の 2 つの BOM が出ます。
  - `out/microptz_hat_bom.csv`：数量（Quantity）、部品番号、値、フットプリント、メーカー、型番、LCSC 番号、備考。LCSC の BOM アップロードにそのまま使えます。同じ LCSC 番号の部品（ポゴピン P1–P3 など）は 1 行にまとめています。
  - `out/microptz_hat_bom_jlc.csv`：JLCPCB の部品実装に上げるときの列構成（Comment / Designator / Footprint / LCSC Part #）に Quantity を足したもの。
- 在庫と価格は日々変わるので、この文書にだけ書き、BOM には入れていません。こうしておくと、git の差分に出るのは部品を変えたときだけになります。

## 一覧

単価は LCSC の最小購入数での価格です。「1 枚分」「5 枚分」は、最小購入数と数量割引を考慮した購入金額です。

| 数 | 部品番号 | 値 | メーカー | 型番 | LCSC | 在庫 | 最小購入数 | 単価 (USD) | 1 枚分 (USD) | 5 枚分 (USD) |
|---:|---|---|---|---|---|---:|---:|---:|---:|---:|
| 1 | J1 | USB-C 6P | GCT | USB4125-GF-A | [C3151650](https://www.lcsc.com/product-detail/C3151650.html) | **0** | 1 | 1.0455 | 1.05 | 5.23 |
| 2 | R1 R2 | 5.1k | UNI-ROYAL | 0402WGF5101TCE | [C25905](https://www.lcsc.com/product-detail/C25905.html) | 5,727,900 | 100 | 0.0008 | 0.08 | 0.08 |
| 1 | F1 | PTC 2A | Littelfuse | 1206L200SLYR | [C2153854](https://www.lcsc.com/product-detail/C2153854.html) | 1,000 | 5 | 0.2580 | 1.29 | 1.29 |
| 1 | D1 | SMF5.0A | Littelfuse | SMF5.0A | [C151296](https://www.lcsc.com/product-detail/C151296.html) | 63,940 | 5 | 0.1197 | 0.60 | 0.60 |
| 1 | C1 | 47u 10V | Samsung | CL31A476MPHNNNE | [C96123](https://www.lcsc.com/product-detail/C96123.html) | 37,260 | 5 | 0.0903 | 0.45 | 0.45 |
| 1 | D2 | B5819WS | MDD | B5819WS | [C64886](https://www.lcsc.com/product-detail/C64886.html) | 369,450 | 50 | 0.0247 | 1.23 | 1.23 |
| 1 | J5 | Pi pins 1-10 | JXTCONN | PZ2.54-2X5P-H25 | [C42431818](https://www.lcsc.com/product-detail/C42431818.html) | 45,540 | 10 | 0.0535 | 0.54 | 0.54 |
| 4 | R3 R4 R17 R18 | 1k | UNI-ROYAL | 0402WGF1001TCE | [C11702](https://www.lcsc.com/product-detail/C11702.html) | 8,923,300 | 100 | 0.0010 | 0.10 | 0.10 |
| 3 | P1 P2 P3 | Pogo | KERUI | KTR30003UT01-R | [C55342459](https://www.lcsc.com/product-detail/C55342459.html) | 2,830 | 5 | 0.1308 | 0.65 | 1.96 |
| 1 | L1 | 90R@100MHz | Coilcraft | 0805USB-901MLC | [C5441587](https://www.lcsc.com/product-detail/C5441587.html) | 544 | 1 | 1.2113 | 1.21 | 6.06 |
| 1 | U2 | CH334F | WCH | CH334F | [C5187527](https://www.lcsc.com/product-detail/C5187527.html) | 15,995 | 1 | 0.6310 | 0.63 | 3.16 |
| 3 | C2 C5 C7 | 1u | Samsung | CL05A105KA5NQNC | [C52923](https://www.lcsc.com/product-detail/C52923.html) | 2,654,500 | 100 | 0.0044 | 0.44 | 0.44 |
| 3 | C3 C6 C8 | 10u | Samsung | CL10A106MO8NQNC | [C92487](https://www.lcsc.com/product-detail/C92487.html) | 3,183,040 | 20 | 0.0243 | 0.49 | 0.49 |
| 5 | C4 C9 C11 C14 C15 | 100n | Samsung | CL05B104KB54PNC | [C307331](https://www.lcsc.com/product-detail/C307331.html) | 4,044,700 | 100 | 0.0086 | 0.86 | 0.86 |
| 1 | Y1 | 12MHz | Yajingxin | TXM12M0004322CBCDO00T | [C362368](https://www.lcsc.com/product-detail/C362368.html) | 30,220 | 10 | 0.0604 | 0.60 | 0.60 |
| 6 | R5 R6 R7 R12 R13 R14 | 10k | UNI-ROYAL | 0402WGF1002TCE | [C25744](https://www.lcsc.com/product-detail/C25744.html) | 12,568,900 | 100 | 0.0010 | 0.10 | 0.10 |
| 1 | D3 | RB521S-30 | JSCJ | RB521S-30 | [C8523](https://www.lcsc.com/product-detail/C8523.html) | 216,600 | 50 | 0.0184 | 0.92 | 0.92 |
| 2 | U5 U6 | TPS2051C | TI | TPS2051CDBVR | [C129581](https://www.lcsc.com/product-detail/C129581.html) | 22,190 | 5 | 0.3866 | 1.93 | 3.87 |
| 1 | J2 | CAM USB SH5P | JST | SM05B-SRSS-TB(LF)(SN) | [C136657](https://www.lcsc.com/product-detail/C136657.html) | 21,790 | 5 | 0.2852 | 1.43 | 1.43 |
| 1 | U4 | USBLC6-2SC6 | ST | USBLC6-2SC6 | [C7519](https://www.lcsc.com/product-detail/C7519.html) | 36,290 | 5 | 0.1628 | 0.81 | 0.81 |
| 1 | J4 | micro-USB (LAN) | XKB | U254-051T-4BH83-F1S | [C397452](https://www.lcsc.com/product-detail/C397452.html) | 1,435 | 5 | 0.0994 | 0.50 | 0.50 |
| 1 | U1 | RP2040-Zero | Waveshare | RP2040-Zero | [C5350143](https://www.lcsc.com/product-detail/C5350143.html) | 78 | 1 | 6.0156 | 6.02 | 30.08 |
| 4 | R8 R9 R10 R11 | 4.7k | UNI-ROYAL | 0402WGF4701TCE | [C25900](https://www.lcsc.com/product-detail/C25900.html) | 6,633,700 | 100 | 0.0012 | 0.12 | 0.12 |
| 1 | FB1 | 120R 2A | Murata | BLM18PG121SN1D | [C14709](https://www.lcsc.com/product-detail/C14709.html) | 2,576,600 | 50 | 0.0153 | 0.77 | 0.77 |
| 1 | C10 | 22u 10V | Samsung | CL10A226MP8NUNE | [C86295](https://www.lcsc.com/product-detail/C86295.html) | 524,660 | 10 | 0.0196 | 0.20 | 0.20 |
| 1 | C12 | 2.2u 10V | Samsung | CL05A225KP5NSNC | [C107369](https://www.lcsc.com/product-detail/C107369.html) | 851,960 | 20 | 0.0051 | 0.10 | 0.10 |
| 1 | C13 | 10n | Samsung | CL05B103KO5NNNC | [C318577](https://www.lcsc.com/product-detail/C318577.html) | 96,200 | 100 | 0.0043 | 0.43 | 0.43 |
| 1 | U3 | DRV8833PWP | TI | DRV8833PWPR | [C50506](https://www.lcsc.com/product-detail/C50506.html) | 31,580 | 1 | 1.5911 | 1.59 | 7.96 |
| 2 | R15 R16 | 0.5R 1% | UNI-ROYAL | 0603WAF500LT5E | [C45312](https://www.lcsc.com/product-detail/C45312.html) | 94,300 | 100 | 0.0044 | 0.44 | 0.44 |
| 1 | J3 | FFC 10P 0.5 | SHOU HAN | FPC 0.5-10P CTXJ-H1.2 | [C53282326](https://www.lcsc.com/product-detail/C53282326.html) | 1,860 | 5 | 0.1407 | 0.70 | 0.70 |
| | **合計** | | | | | | | | **26.28** | **71.49** |

送料、関税、JLCPCB の実装費は含みません。金額の約 2 割は RP2040-Zero です。

## 要注意の部品

| 部品 | 状況 | 対応 |
|---|---|---|
| **J3** SHOU HAN FPC 0.5-10P CTXJ-H1.2 | 在庫 1,860 個。Molex 54548-1071 が LCSC で入手できないため、この部品に替えました（下接点、スライドロック、高さ 1.2 mm）。 | フットプリントは LCSC 掲載データの寸法で作りました（`FFC_SHOUHAN_FPC-0.5-10P-CTXJ-H1.2`）。発注前にデータシートの推奨ランドと照合してください。 |
| **J1** GCT USB4125-GF-A | LCSC 本体の在庫は 0 です。LCSC の「Other Suppliers」に 75 個（3–5 営業日、1 個 $1.35）と 7,000 個（1,000 個単位）があります。 | そのまま発注できます。後継の USB4135-GF-A（C5438410）は在庫がありますが、シェル脚が面実装で幅も広く、ねじ頭との隙間（1.0 mm）が足りないため、置き換えはできません。 |
| **U1** RP2040-Zero | 在庫 78 個。 | 少量なら問題ありません。 |
| **L1** Coilcraft 0805USB-901MLC | 在庫 544 個、1 個 $1.21。 | 代わりに TDK ACM2012-900-2P（C19972、在庫 8,145 個）が使えますが、ピンの対応とフットプリントの確認が要ります。 |
| **F1** Littelfuse 1206L200SLYR | 在庫 1,000 個。 | 少量なら問題ありません。 |
| **P1–P3** KERUI KTR30003UT01-R | 自由長 3.0 mm、作動高 2.3 mm、1 A。 | 外径とランドの寸法を、フットプリント `Pogo_SMD_D2.0` とデータシートで照合する必要があります（未確認）。 |

## 選定の方針

- **抵抗**：UNI-ROYAL の 1 % 厚膜品を使いました。在庫は数百万個単位です。電流検出用の R15/R16（0.5 Ω、0603）の定格は 0.1 W です。
- **コンデンサ**：Samsung の X5R/X7R を使いました。DC バイアスで容量が落ちるので、5 V の電源ラインでは 10 V 以上の定格にしています。
  - 10 µF（0603）は 16 V 品です。
  - 1 µF は 25 V 品、100 nF は 50 V の X7R です。
  - VCP–VM 間の 10 nF は、データシートの指定どおり 16 V の X7R です。
- **水晶 Y1**：負荷容量（CL）9 pF、±10 ppm です。CH334F の内蔵容量に合わせる範囲（8–10 pF）に入っています。
- **2×5 ヘッダ J5**：樹脂高 2.5 mm、嵌合側 6 mm、端子側 3 mm です。Pi 側に突き出たピンは切ります。
- **JLCPCB で実装する場合**：座標ファイル `out/microptz_hat_pos.csv` は KiCad の形式のままです。JLCPCB の CPL 形式への列名の変換と、部品ごとの回転補正が別途要ります。
