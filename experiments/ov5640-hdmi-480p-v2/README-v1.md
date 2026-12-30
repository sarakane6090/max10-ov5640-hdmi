# OV5640 480p30安定版（確定版）— EK-10M50F484

**2026-12-27、ユーザーの決定により480p30安定版として確定。**
640x480 RGB565 @30.01fpsキャプチャ -> LPDDR2ダブルバッファ ->
HDMI 480p60表示（フレーム繰り返し）。

確定設定:
- OV5640: XCLK 24MHz、0x3035=0x11、0x3036=0x46（PCLK約56MHz）、
  HTS=1896（0x380c/0x380d=0x07/0x68）、VTS=984、DVPHO=640、DVPVO=480、
  RGB565（0x4300=0x61）、向き補正 0x3820=0x46 / 0x3821=0x00。
  SCCB 0x3c、チップID 0x56/0x40、全レジスタACK（NACK 0）。
  PWDN/RESET未接続で動作。
- cam_capture: posedgeサンプリング（CTRL=0xB）、HREFギャップ同期、
  非同期FIFO 65bit x 1024。fb_reader FIFO 64bit x 512。
  ※cam FIFO 4096 / fb FIFO 128 の配分では480p30でも一時的に
  fifo_max=4096・underflow増加とノイズ帯が出たため、720p版と
  同じ配分（cam 1024 / fb 512）に戻して確定した。
  negedgeサンプリングは悪化したため不採用。
- 実機結果（確定時）: fps=30.01、480ライン x 640画素
  （1280バイト/ライン）、overflow=0、fifo_max=1、
  pops/pushes=76800/76801 word/frame、frame_bytes=614400、
  fb_reader underflowは起動時分のみで定常増加なし。
  Webカメラ複数回キャプチャ（capture_480p30_6.jpg〜8.jpg）で
  月村手毬の写真が正しい向き・構図、シアー・ノイズ帯なしで
  表示されることを確認。色味はセンサ自動AWB/AE依存で、
  撮影条件により紫がかり・粒状感が出る場合がある。
- コンパイル: LE 27,822/49,760（56%）、メモリビット
  1,181,104/1,677,312（70%）、ピン91/360、PLL 3/4、
  セットアップ最悪スラック +0.388ns。
- ビルド/実行: ./build_hw.sh && ./build_sw.sh && ./run.sh
  （GUI不使用、並列2まで）。

60fps化の残課題（下記切り分け参照）: 実センサ480p60
（PCLK約84.8MHz）ではワード欠落が残る。次の一手候補は
(1) sysクロックでhref高期間/ライン周期/フレーム周期を実測、
(2) PCLK位相シフトPLLでサンプリング位相掃引、
(3) センサ側PCLK極性（0x4740）/駆動能力レジスタ調整。

---
以下は720p版から継承した構成説明と、480p60化の切り分け記録。

# OV5640 (DVP) → LPDDR2フレームバッファ → HDMI 720p — EK-10M50F484

MAX 10 (10M50DAF484C6GES) 上で OV5640 の DVP 入力を LPDDR2 の
ダブルバッファへ書き込み、ADV7513 経由で 1280×720@約60Hz HDMI
表示する。hdmi-test プロジェクトを土台に拡張した。

## 構成

```
OV5640 DVP (RGB565, 1280x720@15fps, PCLK約42MHz)
  XCLK 24MHz (altpll 50MHz*12/25), SCCB 0x3c
  -> cam_capture (cam_pclkドメインでRGB565組立、行末320wordへパディング)
  -> 非同期FIFO 65bit x 1024 (CDC、フレームマーカ付き)
  -> Avalon-MMバースト書き込み (64wordバースト、100MHzドメイン)
  -> LPDDR2 UniPHY x16 200MHz 128MB ダブルバッファ
       FB0 0x1000_0000 / FB1 0x1020_0000 (RGB565, stride 2560byte)
fb_reader (ピクセルクロック74.1667MHz, 720p約59.93Hz)
  完了バッファ面をハードウェア信号で受け取りフレーム開始時にラッチ
  -> Avalon-MMバースト読み出し (32word, 複数同時発行)
  -> FIFO 64bit x 512 -> RGB565->RGB888 -> ADV7513 D[23:0]=R,G,B
Nios V/m (50MHz): 初期化 (ADV7513 / OV5640 SCCB) とステータス監視
SCCB/I2C: altera_avalon_i2c IP + トップ明示オープンドレイン
  (ADV7513: 0x42000 IRQ1 / OV5640: 0x46000 IRQ2)
```

- キャプチャは 720p15（0x3035=0x41）。720p30（0x3035=0x21）も
  試したが、表示読み出し約110MB/s + 書き込み約55MB/s の LPDDR2
  競合で FIFO オーバーフローしライタが停止したため、安定動作する
  15fps を採用。表示側は 60Hz でフレーム繰り返し。
- フレーム同期は HREF の垂直ブランキングギャップ検出
  （8192 PCLK 以上 HREF Low）。このモジュール/配線では VSYNC が
  有効にトグルしなかったための回避策。VSYNC ピン自体は接続済み。
- サンプリングは PCLK 立ち下がりシャドウ（CTRL bit2）。
- 向き補正: 0x3820=0x46（ISP+センサ vflip on）、0x3821=0x00
  （mirror off）で上下左右とも正しい向き（180度回転補正）。
  bit[2]=ISP、bit[1]=センサ、bit[0]=ビニング。
- PWDN / RESET は未接続のまま動作（SCCB ACK、チップID読み出し、
  ストリーミングとも正常）。PWDN 接続は不要だった。

## アドレス配置

| アドレス | ペリフェラル |
|---|---|
| 0x0000_0000 | オンチップRAM 128KB（コード） |
| 0x0004_0000 | JTAG UART |
| 0x0004_1000 | LED PIO |
| 0x0004_2000 | ADV7513 I2C (altera_avalon_i2c, IRQ1) |
| 0x0004_3000 | status PIO（LPDDR2 init_done/cal_success/cal_fail/HDMI INTR） |
| 0x0004_4000 | fb_reader 制御（CTRL/FB_BASE/FRAME_CNT/UNDERFLOW/STRIDE） |
| 0x0004_6000 | OV5640 SCCB (altera_avalon_i2c, IRQ2) |
| 0x0004_7000 | cam_capture 制御（下記） |
| 0x1000_0000 | LPDDR2 128MB（FB0、FB1 は +0x20_0000） |

cam_capture レジスタ（バイトオフセット）:
0 CTRL（bit0 enable, bit1 vsync_blank_high, bit2 sample_negedge,
bit3 href_gap_sync）, 4 BUF0_BASE, 8 BUF1_BASE,
12 STATUS（bit0 overflow, bit1 現在の書き込み面, bits[12:2] FIFOレベル）,
16 FRAME_CNT（完了フレーム数）, 20 LINES_VSYNC_LOW, 24 LINES_FRAME,
28 BYTES_LAST_LINE, 32 PIXELS_LAST_LINE, 36 PCLK_PER_FRAME,
40 FRAME_SYS_CYCLES（100MHz換算でfps算出）, 44 COMPLETED_BASE,
48 FIFO_MAX_LEVEL, 52 FRAME_BYTES上限, 56 POP_CNT_LAST（デバッグ）,
60 PUSH_CNT_LAST（デバッグ）。
※多ビット統計のCDCは簡易2段同期のため、ライン毎に変わる値
（pix/line等）はまれにティアリングした異常値を示す。
PCLK_PER_FRAME は VSYNC エッジで上書きされる既知の不具合があり
15159 程度を表示する（実PCLKは HTS1892*VTS740*2byte*15fps
≒ 42MHz）。

## OV5640 レジスタ列と出典

- 初期化表（235レジスタ）: Linux kernel drivers/media/i2c/ov5640.c
  `ov5640_init_setting_30fps_VGA`
  https://fossd.anu.edu.au/linux/v5.11-rc3/source/drivers/media/i2c/ov5640.c
- 720p表（42レジスタ）: 同 `ov5640_setting_720P_1280_720`
  （HTS=1892, VTS=740, DVPHO=1280, DVPVO=720）
- DVP/RGB565上書き（30レジスタ）: OmniVision OV5640 Auto Focus
  Camera Module Application Notes (DVP) の初期設定・720p設定
  https://singtown.com/dl/datasheet/OV5640-SOFTWARE-APPLICATION-NOTE.pdf
  重要な値: 0x300e=0x58（MIPI電源断・DVP有効。これが無いと
  360ラインしか出なかった）, 0x3017=0x7f, 0x3018=0xfc（パッド有効化）,
  0x4300=0x61（RGB565ビッグエンディアン）, 0x501f=0x01（ISP RGB mux）,
  0x3034=0x1a, 0x3035=0x41（720p15; 0x21で720p30）, 0x3036=0x69,
  0x3037=0x13, 0x3108=0x01（PLL）, 0x460c=0x22 + 0x3824=0x01
  （PCLK手動分周）, 0x4837=0x16, 0x503d=0x00（内蔵テストパターン無効を明示）,
  0x3820=0x46, 0x3821=0x00（向き補正）。
- 内蔵カラーバー（0x503d=0x80, 0x4741=0x00）は切り分けに使用。
  ALINX AN5640 マニュアル参照:
  https://docs.alinx.com/wiki/AN/AN5640/AN5640-User-Manual.html
- ミラー/フリップビット定義: OV5640 データシート表4-1
  https://singtown.com/dl/datasheet/OV5640.pdf

## ピン配置

OV5640: ~/fpga/sensors/ov5640/EK-10M50F484.tcl（ユーザー提供・使用実績あり）
cam_xclk=A6, scl=A4, sda=B4, pclk=B7, vsync=E9, href=E8,
data[0..7]=C8,B3,D8,C2,A3,B1,A2,B2、全て 3.3-V LVCMOS。
PWDN/RESET 未接続。HDMI/LPDDR2/クロックは hdmi-test と同一
（ボードユーザーガイド表に基づく、build.tcl 参照）。

## LED（全てactive-low、ボードシルク順）

LED0(D3,PIN_C3)=LPDDR2キャリブレーション成功、
LED1(D4,PIN_C4)=キャリブレーション失敗、
LED2(D5,PIN_C5)/LED3(D6,PIN_D5)/LED4(D7,PIN_C7)=
ソフトウェアのハートビート（メインループでカウント表示）。
※内部信号名 led_n[4:0] はシルクと逆順（led_n[4]=LED0）。

## ビルド・実行（GUI不使用）

```
./build_hw.sh   # qsys-script -> qsys-generate -> Quartus -> .sof
./build_sw.sh   # niosv-bsp/app + CMake -> .elf
./run.sh        # quartus_pgm -> juart-terminal(90s) + niosv-download
```
並列ジョブ2まで。run.sh は前回の juart-terminal が残っていると
プログラミングに失敗する（90秒タイムアウト待ち）。JTAG UART
出力が空の実行もたまにあるため、その場合は run.sh を再実行する。

## 実機結果（2026-12-27）

- SCCB ACK、チップID 0x300a=0x56, 0x300b=0x40。初期化・720p・
  DVP上書きとも全レジスタ ACK（NACK 0）。PWDN未接続で問題なし。
- キャプチャ統計（安定時）: lines_frame=720, bytes/line=2560,
  pix/line=1280, fps=14.99, pushes/pops=230401/230400 word/frame
  （=1280*720*2byte + マーカ）, FIFOオーバーフローなし,
  FIFO最大レベル約26/1024（word数ゲート追加後）, 完了バッファ面が交互に切替,
  fb_reader アンダーフローは起動時分のみで定常増加なし。
- Webカメラ（Logitech C270）でモニタ確認: センサ前のスマホに
  表示された写真（月村手毬のアクリルスタンド2つとフィギュア、
  青緑の髪・白壁・下部に濃い茶色のテーブル）が正しい向き・
  構図で全面表示されることを確認
  （capture_ov5640_l.jpg, capture_ov5640_l2.jpg,
  capture_final_clean1.jpg, capture_final_clean2.jpg,
  capture_gate1.jpg〜capture_gate3.jpg）。
- フルコンパイル成功: LE 22,908/49,760 (46%)、レジスタ15,697、
  メモリビット 1,181,104/1,677,312 (70%)、ピン91/360、PLL 3/4。
  セットアップ最悪スラック +0.388ns（UniPHY内部resync系
  ホールドのみ -0.03〜-0.12ns の微小違反、hdmi-test と同等）。

## 残課題

- 720p30 は LPDDR2 読み書き競合で FIFO オーバーフローし
  ライタ停止。ライタのパイプライン化、表示30Hz化、バースト/
  調停の最適化が候補。現状は 720p15 で安定。
- 実行によってはノイズ帯が出るフレームがある（起動直後や
  モード遷移直後）。再実行（再初期化）で解消することが多い。
  サンプリング位相/PCLK信号品質、FIFOオーバーフロー履歴
  （sticky）の影響が疑われる。
- VSYNC が有効にトグルしないため HREF ギャップ同期を使用。
  PWDN/RESET を配線して電源投入シーケンスを正規化すれば
  VSYNC 同期に戻せる可能性がある。
- PCLK_PER_FRAME 統計の上書き不具合（上記）。露出/AWBは
  センサ自動のまま。色順は正常（青緑の髪・茶色テーブル確認）。

## ハマりどころメモ（hdmi-test から継承）

- BSPデフォルトでは .rodata/.rwdata/.bss/.heap/.stack が最大メモリ
  （LPDDR2）に配置され、キャリブレーション前にCPUがハングする。
  build_sw.sh で全セクションをオンチップRAMへ固定している。
- UniPHY使用時は quartus_map 後に生成 pin_assignments.tcl を
  quartus_sta で適用してからフルコンパイルする（DQグループ割当て）。
- CLK125M (PIN_K22) はLPDDR2と同バンクのためI/O規格は1.2-V HSUL。
- altera_iopll/altera_pll はMAX 10で使えないため、ピクセル/XCLK
  PLLは top.sv で altpll を直接インスタンス化。
- SDCでシステム/LPDDR2/ピクセル/カメラPCLKの各ドメインを
  非同期指定する。cam_pclk は 84MHz（720p30時）で制約。
- fb_reader/cam_capture のFIFOは同期読みRAM推論が必須。
- I2C/SCCB は altera_avalon_i2c IP + 明示オープンドレインが必須
  （双方向PIO一方向接続ではACKが届かない）。
- 画素数ゲート（pix_line_cnt<1280）を入れると何故か半分の
  word数しか push されず上半分しか書けなかった。代わりに
  word数ゲート（words_line_cnt<320）+ 行末パディングで
  ちょうど 320word/line に揃えると、余分な word 挿入による
  ノイズ帯が解消し pushes=230401/frame で安定した。

## 480p60化の切り分け結果 (2026-12-27 夜)

- ダミーDVP回路 (dummy_dvp.sv, top.sv USE_DUMMY) を実装。85MHz PCLK
  (125MHz*17/25)、HTS=1440/VTS=984、640x480 RGB565カラーバー+
  グラデーション+ライン番号マーカ。結果: 59.98fps、overflow=0、
  pops/pushes=76800/76801 word/frame、frame_bytes=614400、
  fifo_max=1、fb underflow定常増加なし。Webカメラでもシアーなし
  (capture_dummy85_1.jpg〜3.jpg)。**cam_capture/FIFO/writer/LPDDR2/
  fb_reader/HDMI経路は実センサ条件のタイミングでも正常**。
- 実センサ (PCLK約84.8MHz, HTS=1440, VTS=984, 59.84fps) では
  overflow再現、pops約64.8k/76.8k (negedgeサンプリング)、
  posedgeサンプリングで約74.1kまで改善。内蔵カラーバー
  (0x503d=0x80) でも再現。cam FIFO 4096化+fb FIFO 128化でも
  欠落残存 (fifo_max=4096)。
- 結論: 原因はセンサ側DVP信号 (PCLKのゲーティング/瞬間周波数、
  hrefデューティ、データ有効窓、信号品質) とFPGA入力の相互作用。
  次の一手: (1) sysクロックでhref高期間/ライン周期/フレーム周期を
  実測する統計追加、(2) PCLK位相シフトPLLでのサンプリング位相掃引、
  (3) センサ側PCLK極性 (0x4740) / 駆動能力レジスタ調整。
- 安定動作するセンサ設定: PCLK約56MHz (0x3036=0x46), HTS=1896,
  VTS=984 で480p30.01、overflow=0、pops=76800正確、frame_bytes=
  614400。VTSを492/560に下げると出力ラインが241/275に切れる
  (VTS/2-5程度) ため、VTS削減でのfps向上は不可。
- 切り分け時点のソース状態: USE_DUMMY=0 (センサ入力)、センサ設定は
  84.8MHz/HTS1440/VTS984 (59.84fps、欠落あり)、posedgeサンプリング、
  cam FIFO 4096、fb FIFO 128、調停 cam1/fb2/cpu3。
  その後、冒頭の480p30安定版として確定した。
