# OV5640 480p30 v3-color（色味改善）— EK-10M50F484

`ov5640-hdmi-480p-v2`（トリプルバッファ＋割り込み管理、保存済み・変更禁止）
の後継。HW（.sof）はv2と同一で、変更はNios Vソフトウェアのみ。
センサ・表示の基本設定はv2と同一: 640×480 RGB565、XCLK 24MHz、
0x3035=0x11、0x3036=0x46（PCLK約56MHz）、HTS=1896、VTS=984、
DVPHO=640、DVPVO=480、0x4300=0x61、向き補正 0x3820=0x46 / 0x3821=0x00、
表示HDMI 480p60。方式・CSR・ビルド手順は `README-v2.md` / `README-v1.md` 参照。

## 採用構成（候補A、2026-12-28実機測定で選定）

初期化表の最後（DVP表の後、ストリームON前）に追加:

| レジスタ | 値 | 意味 |
|---|---|---|
| 0x3406 | 0x01 | AWBゲイン手動モード（0=自動） |
| 0x3400/0x3401 | 0x04/0x6e | Rゲイン 1134（×1/1024、CIP調整時に再調整） |
| 0x3402/0x3403 | 0x04/0x00 | Gゲイン 1024 |
| 0x3404/0x3405 | 0x05/0xd8 | Bゲイン 1496（同上） |
| 0x5302/0x5303 | 0x30/0x10 | CIP（esp32-camera値） |
| 0x5306/0x5307 | 0x1c/0x2c | CIP（esp32-camera値） |
| 0x5308 | 0x25 | CIP（esp32-camera値、初期値も同値だった） |

LENC（0x5000=0xa7）・CMX・ガンマ・AWBチューニング（0x5180系）・
彩度（0x5583=0x40/0x5584=0x10）・AEC目標はLinux初期化表のまま。
AEC/AGCは自動のまま（0x3503=0x00）。

根拠: 0x3400系はLinux `drivers/media/i2c/ov5640.c` の
OV5640_REG_AWB_R/G/B_GAIN・AWB_MANUAL_CTRL、アプリケーションノートの
Light Mode手動表（0x3406=1＋ゲイン、G=1024基準）と同じ形式。
ゲイン値は推測ではなく、下記の閉ループ測定で決めた。

## 測定方法

Webカメラの色味混入を避けるため、Nios Vが表示中フレームバッファ
（LPDDR2、640×480 RGB565）を直接サンプリング（2画素おき）し、
全体平均・明部平均（輝度140〜245、色差<90＝白壁相当）・左右明部平均・
隣接画素差（粒状感の目安）・センサレジスタ読み戻しをJTAG UARTへ出す
（`dump_color_stats`）。1回の起動で複数プロファイルをSCCBで順に適用し
各8秒程度置いて測定したので、照明・被写体・起動ばらつきは共通。
被写体はアクリルスタンド／フィギュア＋白壁＋暗茶色テーブル。

注意: JTAG UARTは64byte FIFOのため、長い行は文字欠落が起きる
（例: bright B=176 が "76" と表示）。下表は欠落を補って読んだ値。
また `log_printf` はvsnprintfを小型フォーマッタに置換した
（vsnprintfがオンチップRAMを約62KB占有していたため。
置換後スタック＋ヒープ空き約63KB、v2は約4.6KB）。
統計出力は短い行＋間隔に簡略化した（競合・overflow等の要点のみ）。

## 現状（v2、自動AWB）の定量評価

- AWBゲイン読み戻し: R≈1501〜1511、G=1024、B≈1572〜1577
- 露出: シャッタ885ライン（VTS984、ほぼ上限）、ゲイン88/16=5.5倍
  （0x350a/0x350b）。暗めの被写体でAECが露出・ゲインとも高め。
- 明部平均 RGB=174,145,176（R/G=1.20、B/G=1.21＝G不足のマゼンタ）
- 全体平均 RGB=133,96,132、左右明部 L=174,140,171 / R=172,146,179
- Webカメラでも白壁が紫がかり＋強い粒状感（capture_color_p0_webcam.jpg）

## 試した項目と効果（明部平均 / 全体平均）

| プロファイル | 明部RGB | 全体RGB | 判定 |
|---|---|---|---|
| P0/Q0 基準（自動AWB） | 174,145,176 | 133,96,132 | 紫がかり |
| P1 esp AWBチューニング（0x5186系） | 171,149,173 | 128,102,127 | 改善するが残る |
| P2 P1+esp CMX（0x5383系） | 179,160,182 | 135,96,139 | 彩度過多・隣接差悪化、不採用 |
| P3 P2+esp CIP/ガンマ | 173,154,170 | 127,96,131 | 明部は改善、全体は基準並み |
| P4 基準へ復帰 | （P0再現） | — | ドリフトなし確認 |
| P5/P6 手動AWB閉ループ2回 | 158,157,159 | 115,92,113 | **中性化、採用（候補A）** |
| P7 ゲイン上限 0x3a19=0x39 | 変化なし | 変化なし | 上限が効かない（ゲイン88のまま） |
| P8 手動AWB+esp CIP | 158,157,159 | 115,92,113 | 候補Aとして確定 |
| Q1 LENC無効（0x5000=0x27） | 168,138,168 | 118,93,121 | 暗くなるだけ、色比不変 |
| Q2 esp LENC表 | 177,142,17x | 136,92,134 | 悪化、不採用 |
| Q4/Q5 LENC無効+手動AWB（候補D） | 152,151,153 | 95,72,96 | 中性だが暗い |
| Q6 AEC目標-25%（0x3a0f系） | 明部ほぼ消失 | 71,72,67 | ゲイン3.75倍だが暗すぎ |
| Q7 彩度0x5583=0x5584=0x30 | ほぼ不変 | ほぼ不変 | 効果小 |
| R1 AEC目標-10% | 148,147,149 | 104,63,102 | ゲイン4.75倍、中間調G低下で紫増 |
| R2 彩度30/30 | 147,147,148 | 103,62,101 | 効果小 |
| S1 単純AWB（0x5183=0x80）自動 | 152,159,151 | 107,85,106 | やや緑寄り、自動の次点 |
| S2 esp AWB自動（再確認） | 170,148,17x | 128,102,127 | P1再現 |

手動AWB閉ループ: 自動ゲインを起点に、明部平均が中性になるよう
Rゲイン×(G明部/R明部)、Bゲイン×(G明部/B明部) を2回反復した
（R 1492→1247→1262、B 1582→1304→1373）。候補Aはその最終値。
照明が変われば最適ゲインは変わる（自動AWBに戻す場合は
0x3406=0x00。単純AWB 0x5183=0x80 が自動の次点だった）。

粒状感: ゲイン5.5倍が主因とみられるが、ゲインを下げると
（AEC目標低下）画面が暗くなり中間調の紫が増えたため不採用。
隣接画素差（クリップ平均）は基準5.96、候補A約5.0前後、
esp CIPでわずかに改善。根本的には照明を明るくするのが有効なはず。

空間的な色むら（左マゼンタ／右ティール）はLENC無効・esp LENC表でも
消えず、明部左右差は小さい（候補A: L=155,150,150 / R=156,157,160）。
被写体側の照明・背景グラデーションの影響が大きいとみられる。

## 最終検証（候補A、初期化時適用）

- 複数回起動で明部平均 158,157,158〜159 を再現（F0/S3/R0）。
- fps=30.01、pops=76800、overflow=0、競合 fb/cam=0/0、
  マネージャエラー=0、missed=0、late_drop=0、fbアンダーフロー定常増加なし。
- 品質ゲートのbad_word_dropは実行により約2〜6%（既知のワード数
  不安定。不良フレームは落として前フレーム繰り返し、表示は守られる）。
- Webカメラ複数キャプチャでシアー・ノイズ帯なし
  （capture_color_candA_final1/2.jpg）。色味の最終判定はモニタ目視。
- 起動失敗（黒画面／UART空、ADV7513 I2C open失敗も1回）は
  既知の実行ばらつきで、再実行で回復した（今回の作業で計4回観測）。

## ビルド・実行

```bash
./build_sw.sh   # BSP + アプリ（HWはv2の.sofをそのまま使用）
./run.sh        # JTAG書き込み + ELF実行（RUN_SECS変更可）
./capture_webcam.sh out.jpg
```

## 残課題

- 照明依存: 手動AWBゲインは現在の照明・被写体で最適化した値。
  環境が変わる場合は再測定（閉ループ手順は上記）か自動AWBへ。
- 粒状感: ゲイン5.5倍。照明追加、またはAEC目標とガンマの
  同時調整で明るさを保ちつつゲインを下げる余地。
- 空間的な色むらの切り分け（被写体照明かセンサ色シェーディングか）。
- 480p60化・起動失敗・ワード数不安定はv2からの既知課題のまま。

## 候補D表示（2026-12-28 12:21〜、ユーザー希望）

候補A表示中にユーザーから「暗い部分が紫になる」と指摘があり、
候補D（候補A＋LENC無効 0x5000=0x27）の表示希望。後にユーザー訂正:
「部屋の照明を落とすと紫の部分が消えた」＝暗部の紫は室内照明と
スマホ画面光の混色・反射が主因で、照明依存。以下の比較は
現在の照明条件（照明を落とした状態、ゲイン96/16=6.0倍、
シャッタ885ライン）での測定であり、照明が変われば結果も変わる。

変更: 初期化表に 0x5000=0x27 を追加し候補Dを初期化時適用。
統計に暗部中性（15<=Y<60、色差<40）と中間調中性
（60<=Y<140、色差<60）バケットを追加。同一起動内で
tick18にLENC有効化（＝候補A）して測定、tick36に候補Dへ復帰。

同一起動・同一照明での比較（フレームバッファ直接サンプリング）:

| 項目 | 候補D (D0/D1/D2) | 候補A (Aref) |
|---|---|---|
| 全体平均 | 94,77,102〜103 | 113,99,116 |
| 明部平均 | 154〜155,154,159〜160 | 163,162,16x（UART文字欠落） |
| 明部左右 | L 148〜149,146〜147,151 / R 150〜151,150〜151,158〜159 | L 159,154,154 / R 162,162,166 |
| 暗部全体 Y<60 | 24,26,25 | 35,35,20 |
| 暗部中性 | 26,30,20 | 34,36,19 |
| 中間調中性 | 101,103,105〜106 | 98,100,95 |

解釈: 候補Dは全体に暗く（明部nも約半分）、明部・中間調中性は
ほぼ中性〜ややB寄り。暗部中性は両候補ともB不足（R,G>B）で
紫（R,B>G）ではなく、暗部の紫はこの測定では再現せず
（照明を落とした条件のためとみられる）。ただし候補Dでは
空間的な色シェーディングが強い: グリッド上部中央セルが
7d2f92〜8b5299（強いマゼンタ）で、Webカメラでも紫の
楕円状むらが見える（capture_color_candD2_1.jpg）。
候補Aの同セルは 999ea6〜99a6ae と中性。LENCは色シェーディング
補正も担っていたとみられる。

表示安定性: fps=30.01、pops=76800、overflow=0、競合0/0、
エラー0、late/missed 0、アンダーフロー定常増加なし（+0）。
bad_word_drop約5.5%（5044 good / 291 bad、既知のばらつき、
品質ゲートが表示保護）。Webカメラ複数キャプチャ
（capture_color_candD2_1〜3.jpg、_final1/2.jpg）で
シアー・ノイズ帯なし。起動失敗（UART空）1回、再実行で回復。
最終状態: 候補D表示中、webcam-view active。
ログ: uart_candD.log。候補Aへ戻す場合は初期化表の
0x5000=0x27 を外す（software/main.c.candA.bak が候補A版）。

## 候補D・照明消灯時の確認（2026-12-28 12:30〜）

ユーザー訂正: 上記候補D比較測定時は照明をつけた状態に戻していた。
その後ユーザーが照明を消したため、消灯状態で再実行して確認した
（候補D初期化→tick18で候補A参照→tick36で候補D復帰→継続表示。
ログ uart_candD_dark.log、キャプチャ capture_color_candD_dark1〜3.jpg）。

消灯時（シャッタ885ライン上限、ゲイン248/16=15.5倍。
点灯時は96/16=6.0倍）候補D D1/D2:

| 項目 | 消灯・候補D | 点灯・候補D（前回） |
|---|---|---|
| 全体平均 | 63,55,40 | 94,77,102 |
| 明部平均 | n≈0（輝度140超がほぼ無い） | 155,154,159 |
| 暗部全体 Y<60 | 31,30,11〜12 | 24,26,25 |
| 暗部中性 | 34〜35,33〜34,21 | 26,30,20 |
| 中間調中性 | 99,83,73 | 101,103,106 |
| グリッド上部中央 | 61504a〜63534c | 7d2f92〜8b5299 |

判定:
- 暗部の紫は消灯時も再現せず（暗部・中間調ともBが最小で
  R>G>Bの暖色寄り。紫=R,B>Gではない）。ユーザーの観察
  「照明を落とすと紫が消える」と整合し、暗部紫は室内照明と
  スマホ画面光の混色・反射が主因とみられる。
- 上部中央のマゼンタむらも消灯時は消失（点灯時 7d2f92 に対し
  消灯時 61504a、Webカメラでも紫の楕円むらなし）。
  LENC無効の色シェーディングは照明条件で顕在化する模様。
- 代わりに全体が暖色・黄緑寄りで暗く、ゲイン15.5倍のため
  粒状感は強い（neigh|dG|x100≈720、点灯時2627より小さいが
  暗部主体のため単純比較不可）。手動AWBゲインは点灯条件で
  最適化した値であり、消灯条件ではB不足になる。
- 同一起動の候補A参照（消灯）: 全体77,66,51、中間調中性
  106,92,76、グリッド上部中央71644f。候補Aの方が明るい。

表示安定性: fps=30.01、pops=76800、overflow=0、競合0/0、
エラー0、late/missed 0、アンダーフロー定常増加なし（+0）。
bad_word_drop約2.8%（5307 good / 153 bad、既知のばらつき）。
fifo_max=1024を記録（overflowは0、表示影響なし）。
Webカメラ3回でシアー・ノイズ帯なし。
最終状態: 候補D表示中、webcam-view active。

## 単純AWB自動・照明ON（2026-12-28 12:37〜、ユーザー希望）

S1プロファイルを初期化時適用に変更（software/main.c、
候補D版は main.c.candD.bak に保存）: LENC有効 0x5000=0xa7、
esp CIP維持、単純AWB 0x5183=0x80、AWBゲイン自動 0x3406=0x00。
開始ゲインはS1遷移時と同じ候補A値 R=1262/G=1024/B=1373。
照明ON条件（シャッタ885ライン上限、ゲイン92/16=5.75倍。
消灯時は248/16=15.5倍だったため点灯と判定できる）。

収束・測定（フレームバッファ直接サンプリング、tick15/30/60/120）:

| 項目 | 単純AWB自動（照明ON） | 候補A（点灯時） |
|---|---|---|
| AWBゲイン R/G/B | 1202/1024/1307（15sで1205/1024/1319、以後安定） | 1262/1024/1373（手動固定） |
| 全体平均 | 107〜111,90〜92,107〜109 | 113,99,116 |
| 明部平均 | 151〜155,159〜161,151〜153（やや緑寄り） | 158,157,158〜159（中性） |
| 明部左右 | L 149〜151,152〜153,143〜145 / R 150〜153,159〜161,153〜156 | L 155,150,150 / R 157,157,160 |
| 暗部全体 Y<60 | 32〜33,38〜39,16〜17 | 35,35,20 |
| 暗部中性 | 31,37〜38,19〜20 | 34,36,19 |
| 中間調中性 | 97〜99,106〜109,93〜96 | 98,100,95 |
| グリッド上部中央 | 98809d〜99889f（ほぼ中性〜微マゼンタ） | 999ea6〜99a6ae |

解釈: 明部は候補Aより緑寄り（GがR/Bより約8高い）で
S1測定（152,159,151）を再現。暗部・中間調もG優位で
紫（R,B>G）ではない。空間的には左側マゼンタ／右側
ティールの傾向が残る（明部左右差、Webカメラでも左紫・
右青緑）。上部中央の強いマゼンタむら（候補D点灯時
7d2f92）は無し。粒状感はゲイン5.75倍で候補Aと同程度。

表示安定性: 約3.3分（cam 5935 good）で fps=30.01、
pops=76800、overflow=0、fifo_max=1、競合0/0、エラー0、
late/missed 0、アンダーフロー定常増加なし（+0）、
bad_word_drop=0（この実行ではワード欠落なし）。
Webカメラ3回（capture_simpleawb_on1〜3.jpg）でシアー・
ノイズ帯なし。ログ uart_simpleawb_on.log。
最終状態: 単純AWB自動表示中、webcam-view active。
次: ユーザーに消灯を依頼し、消灯時の追従性（ゲイン・
色比の再収束）を測定する。

## 単純AWB自動・照明消灯（2026-12-28 12:44〜）

ユーザーが照明を消灯。消灯直後（約1分後）のWebカメラ
キャプチャ capture_simpleawb_dark_pre1〜3.jpg の後、測定
スケジュールを tick 5/15/30/60/120/180/240/300 に延長
（software/main.c、照明ON版は main.c.simpleawb_on.bak）して
消灯状態で再起動し、AWB再収束を測定した。開始ゲインは
候補A値 R=1262/G=1024/B=1373。なおON→OFF遷移そのものの
連続測定ではなく、消灯条件での起動後収束である点に注意
（消灯直後キャプチャでも紫は見えず緑寄りだった）。

消灯条件: シャッタ885ライン上限、ゲイン248/16=15.5倍
（照明ON時92/16=5.75倍）。

| tick | AWBゲイン R/G/B | 全体平均 | 暗部中性 | 中間調中性 |
|---|---|---|---|---|
| 5s | 1024/1081/1571 | 65,72,54 | 26,33,19 | 92,100,77 |
| 15s | 1024/1078/1571 | 64,73,53 | 25,33,19 | 92,100,77 |
| 30s | 1024/1078/1568 | 65,72,54 | 26,33,19 | 92,100,77 |
| 60s | 1024/1078/1568 | 63,72,53 | 25,33,19 | 92,100,77 |
| 120s | 1024/1078/1568 | 63,72,53 | 26,33,19 | 92,100,77 |
| 180s | 1024/1060/1532 | 63,70,52 | 27,33,19 | 92,98,76 |
| 240s | 1024/1060/1547 | 63,70,52 | 26,33,19 | 92,98,76 |

明部バケットはほぼ空（輝度140超がほぼ無い）。グリッド
上部中央は 5c634e〜626b4f でG優位・紫なし。明部左右は
サンプル不足で評価不可。

解釈:
- AWBは5秒時点で既にほぼ収束（Rは下限1024に張り付き、
  Bは1568〜1571）。照明ON時収束値 1202/1024/1307 から
  大きく移動しており、照明変化への追従自体は機能する。
  180sでG/Bがわずかに再調整（1060/1532）し以後安定。
- 色比は全体・暗部・中間調ともG優位（緑寄り）で、
  紫（R,B>G）は定量的にも再現しない。B不足が残る
  （中間調 B/G=0.77）。候補A手動（消灯時 全体77,66,51、
  中間調106,92,76）は暖色寄りで明るく、単純AWB自動は
  緑寄りで暗い。どちらも消灯条件では中性にはならない。
- ユーザー目視「照明ONだと全体的に紫が目立つ」は、
  フレームバッファ測定（ON時もG優位）とは一致せず、
  室内照明の反射・混色とモニタ目視条件の影響が大きい
  とみられる。消灯時は測定・目視とも紫なしで整合。

表示安定性: 約5.5分（cam 9583 frames）fps=30.01、
pops=76800、overflow=0、fifo_max=2、競合0/0、エラー0、
late/missed 0、アンダーフロー定常増加なし（+0）。
bad_word_drop約11%（8528 good / 1061 bad、この実行は
多め。品質ゲートが表示保護）。Webカメラ6回
（pre1〜3、dark1〜3）でシアー・ノイズ帯・紫むらなし、
粒状感はゲイン15.5倍で強め。
ログ uart_simpleawb_dark.log。最終状態: 単純AWB自動
表示中、webcam-view active。

推奨: 通常照明（ON）での色の中性さは候補A（明部
158,157,158）が単純AWB自動（151〜155,159〜161,151〜153、
緑寄り）より良い。単純AWB自動は照明変化に数秒で追従
するが、ON/OFFどちらでも緑寄りに収束する。照明条件が
固定なら候補A、照明が頻繁に変わるなら単純AWB自動。

## 候補A復帰・採用確定（2026-12-28 12:55〜）

単純AWB自動の照明ON/OFF比較後、ユーザーが候補Aを選択。
初期化時適用プロファイルを候補Aに戻した（単純AWB版は
software/main.c.simpleawb_dark.bak に保存）:
手動AWB 0x3406=0x01、R=1262/G=1024/B=1373、esp CIP、
LENC有効 0x5000=0xa7、0x5183=0x14（Linux基準）、AEC/AGC自動。
候補Aを本プロジェクトの採用構成とする。

復帰時の実行ばらつき: 1回目はbad_word_drop約91%
（good 518 / bad 5215、fifo_max=1024）の不良実行、
2回目は起動失敗（UART空）、3回目も不良実行、4回目も
起動失敗。5回目（retry attempt 1、13:04開始）で良好実行:
約75秒で cam 1807 frames、fps=30.01、pops=76800、
overflow=0、fifo_max=2、競合0/0、エラー0、late/missed 0、
アンダーフロー定常増加なし、bad_word_drop約1.7%
（1782 good / 30 bad）。Webカメラ3回
（capture_candA_restore1〜3.jpg）でシアー・ノイズ帯なし。

色測定（F0、10s）: AWBゲイン1262/1024/1373、シャッタ
885ライン、ゲイン124/16=7.75倍、全体124,66,103、
明部168,154,144、明部左右 L=166,148,137 / R=166,154,146、
中間調中性111,102,90。元の候補A測定（明部158,157,158、
ゲイン5.5倍）より暖色寄りでゲインも高いため、照明条件が
元の測定時と同一ではないとみられる（照明ON復帰依頼直後の
測定。点灯時5.75倍・消灯時15.5倍の中間）。照明条件が
元の通常照明に戻れば明部中性化が再現する見込みだが、
今回の条件では未確認。最終状態: 候補A表示中、
webcam-view active。ログ uart_candA_restore.log。

## ISP module isolation experiment (2026-12-28)

Question: does an ISP correction stage (e.g. gamma) underflow and
turn the white wall magenta? Method: candidate A baseline, AEC/AGC
frozen at shutter=885 lines, gain10=128 (8.0x), manual AWB
R=1262/G=1024/B=1373. One module disabled at a time via
0x5000 (b7 LENC, b5 raw gamma, b2 BPC, b1 WPC, b0 CIP; base 0xa7)
and 0x5001 (b7 SDE, b5 scale, b2 UVA, b1 CMX, b0 AWB; base 0xa3),
framebuffer statistics sampled directly (fbdump project,
uart_isp.log). Bright bucket = lum 140-245, chroma<90, every 2nd px.

| condition | mean RGB | bright RGB | bright L / R | midN | clip|dG| |
|---|---|---|---|---|---|
| base (frozen) | 124,67,103 | 169,155,145 | 167,149,138 / 167,155,147 | 110,101,89 | 5.25 |
| gamma off | 67,57,46 | (n=8) | - | 94,78,70 | 5.72 |
| CMX off | 125,94,132 | 185,147,~185 | 172,148,182 / 186,144,197 | 112,133,109 | 3.76 |
| CIP off | 116,98,110 | 158,160,~170 | 154,155,152 / 158,160,157 | 100,101,90 | 6.33 |
| LENC off | 102,68,87 | 163,149,~140 | 157,142,135 / 157,145,140 | 115,107,94 | 5.44 |
| SDE off | 127,65,103 | 173,153,~140 | 170,146,137 / 171,154,147 | 111,99,90 | 5.48 |
| BPC off | 124,68,103 | 169,154,~140 | 166,149,138 / 167,155,146 | 110,101,89 | 5.39 |
| WPC off | 125,68,104 | 170,155,~160 | 167,149,139 / 168,155,148 | 109,100,89 | 5.42 |
| AWB block off | 100,112,72 | 153,~170,110 | 153,165,107 / 152,169,112 | 128,143,93 | 4.66 |
| base again | 124,68,103 | 169,154,145 | 167,149,138 / 167,155,147 | 110,101,89 | 5.25 |
| color bar | 124,126,124 | - | - | - | 0.00 |

(Some bright-B digits were dropped by the non-blocking log; PNG
dumps give exact values: base bright 173,156,149; CIP-off bright
163,161,161; gamma-off mean 68,58,47.)

Findings:
- No single-module underflow signature. The bright wall mean is
  warm (R>G>B), not magenta; magenta fraction of bright pixels
  ((R+B)/2-G>30) is ~0 in all conditions except CMX-off (0.69).
- CMX is strongly suppressing magenta: disabling it makes the
  whole frame magenta. CMX is not the cause.
- CIP (with esp32-camera CIP values) shifts the bright wall warm
  and darkens G relative to R/B: CIP-off bright is neutral
  163,161,161 vs base 173,156,149, and left/right spatial tint
  largely disappears. Trade-off: grain metric clip|dG| rises
  5.25 -> 6.33 (less denoise/sharpening). CIP tuning (Linux CIP
  values instead of esp, or CIP off) is the main improvement
  candidate.
- Gamma off: much darker (mean 67,57,46), color ratios move
  closer to neutral mainly because everything compresses toward
  dark; not an underflow-to-magenta mechanism.
- AWB block off: manual gains are not applied, image goes
  green/yellow (100,112,72). The R/B gain boost is what pushes
  the overall mean magenta-ward; sensor raw is greenish.
- LENC off: darker overall, bright ratio similar; SDE/BPC/WPC
  off: negligible change.
- Internal color bar mean is neutral (124,126,124), grain zero:
  ISP pipeline itself is clean; the tint comes from scene +
  AWB gains + CIP/CMX interaction.
- Stability throughout: fps 30.01, overflow 0, conflict 0/0;
  bad_word_drop ~1-2% (quality gate protects display).
- PNG dumps: isp_gamma_off.png, isp_cip_off.png in fbdump project
  (copies in ~/workspace/fpga-dev-pc/tmp/). A second dump in one
  boot stalled in JTAG UART TX, so dumps were taken one per boot.

## CIP tuning + AWB re-tune (2026-12-28)

CIP registers (app note): 0x5300/01 sharpen MT th1/th2, 0x5302/03
sharpen MT offset1/2, 0x5304/05 DNS th1/th2, 0x5306/07 DNS
offset1/2, 0x5309/0a sharpen TH th1/th2, 0x530b/0c sharpen TH
offset1/2. Linux/app-note values 08,30,10,00,08,30,08,16,-,08,30,
04,06 are already in the init table; esp32-camera overwrites
5302=30,5303=10,5306=1c,5307=2c,5308=25 (stronger sharpen MT +
DNS offsets). Experiment in the fbdump copy, AEC/AGC frozen at
shutter 885 lines, gain10=128 (8.0x), manual AWB R=1262/G=1024/
B=1373, one boot per sequence (uart_cip.log / uart_cip2.log in
ov5640-hdmi-480p-v3-fbdump).

CIP value comparison (bright = white wall, grain = clip|dG|):

| condition | mean RGB | bright RGB | bright L / R | grain |
|---|---|---|---|---|
| esp CIP (cand A) | 124,67,103 | 169,154,144 | 166,149,138 / 167,154,146 | 5.24 |
| Linux CIP | 124,68,103 | 169,154,144 | 166,148,138 / 167,155,146 | 6.08 |
| Linux sharp + esp DNS | 124,67,103 | 169,154,144 | 167,148,138 / 167,154,146 | 5.33 |
| esp sharp + Linux DNS | 124,69,103 | 169,154,145 | 166,149,138 / 167,155,147 | 6.93 |
| half CIP | 124,67,103 | 169,154,144 | 166,148,138 / 167,154,147 | 5.41 |
| CIP off | 116,97,110 | 158,160,157 | 153,155,152 / 158,160,157 | 6.34 |

Findings:
- CIP register values do not change color at all; only grain.
  The esp DNS offsets (5306=1c,5307=2c) are what reduce grain;
  esp sharpen offsets alone make grain worse.
- The warm bright-wall shift is from the CIP block being on
  (demosaic), not its tuning values. CIP off neutralizes bright
  but grain rises 5.24 -> 6.34.

AWB closed-loop re-tune under current lighting (same frozen
conditions), two iterations each:

| condition | AWB R/G/B | mean RGB | bright RGB | bright L / R | midN | grain |
|---|---|---|---|---|---|---|
| esp CIP, old AWB | 1262/1024/1373 | 124,67,103 | 169,154,144 | 166,148,138 / 166,154,146 | 110,101,89 | 5.21 |
| esp CIP, re-tuned | 1134/1024/1496 | 114,88,111 | 157,157,156 | 154,150,150 / 155,156,158 | 97,100,94 | 4.87 |
| CIP off, old AWB | 1262/1024/1373 | 116,97,110 | 158,160,157 | 153,155,152 / 158,159,157 | 100,102,91 | 6.30 |
| CIP off, re-tuned | 1293/1024/1416 | 117,100,111 | 159,160,158 | 154,156,153 / 159,160,158 | 99,101,90 | 6.19 |

Adopted: esp CIP (unchanged) + manual AWB R=1134/G=1024/B=1496
(0x3400/01=04/6e, 0x3404/05=05/d8), applied at init in this
project. Bright wall neutral (157,157,156) with the lowest grain;
CIP off is equally neutral but ~27% grainier. Note the AWB gains
are tuned for the current lighting (gain 8.0x); the previous
R=1262/B=1373 was tuned at gain 5.5x and now reads warm.

Verification of adopted config (AEC/AGC auto, retry attempt 3
after 2 startup failures, uart.log): F0 bright 157,156,156,
F1 (60s) bright 157,157,156, bright L/R 154,151,149 /
155,156,157, midN 97,100,94, grain 5.30, fps=30.01, overflow=0,
conflict 0/0, err=0, bad_word_drop ~1.3% (quality gate).
Webcam captures capture_cip_adopt1-3.jpg: no shear/noise band
(webcam still shows left-side purple from its own color mixing;
framebuffer stats are neutral). PNG dumps: cip_linux.png and
cip_off_awb.png in the fbdump project (copies in
~/workspace/fpga-dev-pc/tmp/). Final state: adopted config
displaying, webcam-view active. Color judgment by monitor eye
still requested.

## 照明ON確定・再測定（2026-12-28 17:32〜、ユーザー目視「紫が目立つ」）

fbdumpコピーを採用構成（AWB 1134/1024/1496、esp CIP、AEC/AGC自動）に
合わせて統計2回＋ダンプ1回（dump_now.log、CRC一致、PNGは
fbdump/framebuffer_now.png、ローカル tmp/framebuffer_now.png）。
被写体は実物のフィギュア3体＋白壁＋暗茶色テーブルに変わっていた。

NOW1/NOW2（シャッタ885ライン、gain10=176=11.0倍）:
全体 114〜115,97,105〜107、明部（140<=Y<=245,色差<90）168,167,163、
明部左右 L=157,154,147〜148 / R=171,170,170、暗部 38,37,21〜22、
暗部中性 37,37,21〜22、中間調中性 114〜115,109,91〜92、
明部マゼンタ率 0.7〜0.9%、clip|dG|=6.7〜6.9。
PNG全画素解析: マゼンタ画素率（(R+B)/2-G>30）は輝度帯依存で
Y60-100:27%、Y100-140:33%（平均131,92,121）、Y140-180:1.7%、
Y180-245:0.3%。明るい白壁は中性だが、やや暗い壁（左・中央）が
飽和したマゼンタになる。境界は輝度等高線に沿う。
旧候補Aダンプ（framebuffer_candA.png）でも Y100-140 は
164,45,140・マゼンタ率81%で同傾向（当時は明部暖色）。
CIP OFF+AWB再調整ダンプでも Y60-140 にマゼンタ残存。
よって紫の主因は明部AWBずれではなく、中間調域でGが落ちる
センサISP側の非線形（CMX/ガンマ/黒レベル系）＋高ゲインとみられる。
モニタ要因ではない（フレームバッファ自体が紫）。

条件変化: ゲイン11.0倍（採用時調整は8.0倍、候補A当初5.5倍）。
被写体がスマホ画面から実物に変わり暗くなったため。
復帰実行では起動ばらつき大: 1回目 bad約82%の不良実行、
2回目は良好（fps30.01、overflow0、競合0/0、bad約4%）だが
gain10=100（6.25倍）、全体105,108,122と青寄りで色も変動。
採用構成は変更せず表示中、webcam-view active。
改善案（未実施）: 中間調を狙ったAWB/CMX/ガンマ調整、
AEC目標を上げて壁を明部域へ寄せる、照明追加でゲイン低下、
CMX係数・黒レベル（0x5588系）の切り分け。

## 中間調マゼンタ改善実験（2026-12-28 17:39〜）

照明ON・実物フィギュア3体。fbdumpコピーで輝度帯別マゼンタ率
（(R+B)/2-G>30）統計を追加し、AEC/AGC凍結・同一起動内で候補比較。
レジスタ根拠: AEC目標0x3a0f/10/1b/1e（データシート）、SDE彩度
0x5583=U/0x5584=V（アプリケーションノート、0x40が中性、初期値
U=0x40/V=0x10）、CMX 0x5381-8b、ガンマ0x5480-90。

主な結果（Y60-100 / Y100-140 マゼンタ率、全体平均、粒状感clip|dG|）:
- ベースライン（凍結）: 37.7% / 36.5%、101,105,121、4.96
- SATV40（5584=0x40）: 微改善。SAT30（30/30）はV彩度が上がり悪化
- CMX esp単独: Y60改善もY100悪化。ガンマesp: 暗化し悪化
- AWB中間調狙い（R x0.88/B x0.90）: 大幅悪化（59%/65%）
- ゲインx1.5（AEC目標上げ相当）: Y60改善も全体平均がマゼンタ化
- ガンマリフト1（中間点+0x0d前後）: 27.8% / 33.5%
- ガンマリフト2（5481-8cを更に上げ）: 19.8% / 30.1%、117,126,139、4.61
- ガンマリフト2+彩度低下（5583=0x30/5584=0x08）: 19.2% / 21.5%、
  118,128,135、4.43
- 彩度低下2（20/05）も同等以上だが脱色懸念で不採用
- ガンマリフト3: 明る過ぎ・白飛び傾向で不採用
- ガンマリフト2+CMX esp: 統計上は帯移動で良く見えたがダンプ画像は
  壁全体が飽和マゼンタ（全体マゼンタ率約38%）で不採用。
  輝度帯別指標だけでなく全体率と画像確認が必須。

採用: 従来採用構成（esp CIP+手動AWB 1134/1024/1496）+
ガンマリフト2（5480=01,81=10,82=26,83=44,84=6a,85=7e,86=88,
87=8e,88=96,89=9e,8a=a6,8b=b4,8c=c0,8d=cd,8e=dd,8f=ea,90=1d）+
SDE彩度低下（5583=30,5584=08）。初期化テーブルに反映済み
（v3-color / fbdump両方）。

検証（AEC/AGC自動、gain10=100）: 明部157,167,171、
Y60-100 22.2% / Y100-140 27.1%（ADOPT1）、ダンプPNG全画素で
全体マゼンタ率16.4%（framebuffer_now.png）->7.7%
（midmag_adopt.png、CRC一致）、全体平均117,124,137。
最終表示（v3-color、gain10=112）: fps=30.01、overflow=0、
競合0/0、アンダーフロー定常増加なし。ただしこの起動は
bad_word_drop約64%と多め（品質ゲートが表示保護、起動ばらつき）。
Webカメラ3回（capture_midmag1-3.jpg）でシアー・ノイズ帯なし、
壁は淡いグレー系。webcam-view active、採用構成表示中。
残課題: 粒状マゼンタ/ティールのスペックル（高ゲイン由来）、
起動ごとの色・bad率ばらつき、明部がやや青緑寄り。
ログ: fbdump uart_midmag1/2.log, uart_midmag_r2/r5.log,
dump_adopt.log。PNG: fbdump/midmag_adopt.png,
midmag_gamlift2.png, midmag_combo.png（不採用例）。

## 影マゼンタ追加調整（2026-12-28 18:29〜）

ユーザー目視「大分良くなったが、照明を遮る影で紫部分が移動する」への追加調整。
fbdumpコピーでAEC/AGC凍結（シャッタ885、gain10=108）・同一起動内比較。
指標追加: chr=平均クロマ(max-min)、viv=クロマ>80画素率、
amag=全体マゼンタ率、mmag=Y60-140マゼンタ率（いずれもx1000、chrは実値）。

ラウンド1（ベース=ガンマリフト2+彩度30/08）:
- BASE: Y60-100 19.7% / Y100-140 24.7%、mmag21.4%、amag6.5%、chr30、粒状3.82
- LIFTLO（低中間ガンマのみ強化）: mmag18.7%、amag7.9%（暗部が帯へ移動）、chr30
- LIFTLO+SAT20(20/05): mmag18.9%、amag8.2%、chr26
- LIFT25（リフト2と3の中間）+SAT20: mmag16.9%、amag6.0%、chr22
- LIFT2+SAT10(10/03): mmag25.3% 悪化。LIFTLO+SAT10: mmag21.0%
- LIFTLO+SAT20+CMX半分: mmag18.4%、amag8.5% 不採用

ラウンド2（鮮やかさとのバランス）:
- BASE: mmag20.5%、amag6.2%、chr30、viv9.8%
- LIFT25+SAT30/08: mmag17.1%、amag6.4%、chr28
- LIFT25+SAT25(28/06): mmag16.3%、amag6.0%、chr25、viv8.5%、粒状3.66
- LIFT25+SAT20: mmag16.2%、amag5.7%、chr22
- LIFT2+SAT20: mmag21.5%（ガンマ強化が主効）

採用: ガンマリフト2.5（5481=14,82=2d,83=4c,84=71,85=83,86=8d,87=93,
88=9b,89=a3,8a=ab,8b=b8,8c=c3,8d=d0,8e=dd,8f=ea）+ SDE彩度28/06。
v3-color / fbdump両方の初期化に反映。mmag約20.5%->16.3%、amag6.2%->6.0%、
代償は平均クロマ30->25（約-17%の脱色）。

検証（AEC自動）: 明部161,171,174、mmag16.5-18.0%、ダンプPNG
shadow_adopt.png（CRC一致、左壁マゼンタが前回midmag_adopt.pngより減少）。
調光検証（RP2040 darker 2 x8）: lux43->21、gain10 108->224、
mmag18.0%->18.5-19.4%、amag6.5%->6.8-7.5%。暗くしても爆発的悪化なし。
brighter 2 x8でlux43へ復帰確認。最終表示v3-color: fps30.01、overflow0、
競合0/0、アンダーフロー定常増加なし（この起動はbad約60%で品質ゲート保護）。
Webカメラcapture_shadow1-3.jpgでシアー・ノイズ帯なし、webcam-view active。
ログ: fbdump uart_shadow_r1/r2/adopt.log、dump_shadow.log。
残課題: 粒状マゼンタ/ティールスペックル、起動ばらつき、明部青緑寄り。

## かくつき切り分け＋カラーバー校正 (2026-12-28 19:09〜)
ユーザー目視: 手を振るとかくつく。色味調整の影響か質問。
現行表示の直近区間: cam30.01fps、good+148/bad+0〜2（約5秒）、
swap+148/repeat+149で実効更新約30fps、overflow0、競合0/0。
累積bad約30%は起動初期に集中。再起動良好実行: bad13/1819=0.7%、
swap約30/秒、fifo_max2、競合0/0。色味レジスタはfpsに無関係。
かくつきはbad率の高い起動（実効fps低下）が主因と判定。
カラーバー校正は別プロジェクト ov5640-colorbar-calib 参照。

## SDE彩度見直し (2026-12-28 19:40〜)
カラーバー校正でSDE 28/06が色圧縮・斜めストライプ主因と判明し、
実写同一条件(AEC/AGC凍結 exp885 gain10=112、同一起動内)で比較。
指標 mmag=Y60-140マゼンタ率、amag=全体、chr=平均クロマ(いずれも%)。
代表ラン(uart_sde.log/uart_sde2.log/uart_sde4.log、被写体・照明で
絶対値はラン間変動、比較は同ラン内):
- 28/06(旧採用): mmag17.4-17.7 amag6.6-7.6 chr24-29
- 40/10(標準): mmag26.1-28.6 amag11.6-13.1 chr37-43 (紫大幅増)
- 35/35: mmag26.7 chr40 / 30/30: mmag23.5 chr38
- 25/25: mmag18.1 amag8.0 chr31 / 20/20: mmag17.0 amag7.5 chr29
- 30/0c: mmag18.8 chr35 / 38/0e: mmag22.2 chr37
- 28/10-18: mmag17.7-17.9 chr25-26 (別ラン、ベース21.9/32)
- 30/18: mmag19.3 amag7.9 chr29 / 32/20: mmag20.9-21.5 chr31
カラーバー(ov5640-colorbar-calib uart_sde_calib.log他):
- 28/06: C47,156,213 stripe114-209 M156,8,197 G90,254,65
- 40/10: C41,252,230 stripe249-255 M230,0,255 (ほぼ公称)
- 25/25: C98,202,213 stripe143-240 / 20/20: C46,154,213 stripe113-212
- 30/30: C65,234,222 stripe205-255 M213,0,245
- 30/18: C74,255,222 stripe255-255(消滅) M197,0,229 G57,255,32 Y255,147,90
- 32/20: C65,253,222 stripe250-255 M205,0,238 Y255,168,82
採用: SDE 30/18 (5583=0x30,5584=0x18)。ストライプ消滅とバー改善を
得つつ、標準40/10よりマゼンタ増を抑えた落とし所。旧28/06比では
mmag約+2pt、chr約+5(鮮やかさ回復)のトレードオフ。
v3-color/fbdump/calib初期化に反映。ガンマリフト2.5・手動AWB維持。
検証: fbdumpダンプ sde_adopt.png(CRC一致、mmag20.3-20.9 amag9.5 chr34-35、
AEC自動)、calib_sde_adopt.png(C74,247,222 stripe240-255)。
最終表示v3-color: fps30.01 overflow0 競合0/0 good1782/bad37、
5583=30/5584=18読戻し確認、Webカメラcapture_sde1-3.jpgシアーなし、
webcam-view active。残課題: マゼンタスペックル、起動ばらつき。
