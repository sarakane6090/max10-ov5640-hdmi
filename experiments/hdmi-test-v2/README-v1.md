# HDMIテストパターン（LPDDR2フレームバッファ）— EK-10M50F484

MAX 10 (10M50DAF484C6GES) 上で、LPDDR2をフレームバッファとして
1280×720@約60HzのHDMIテストパターンをADV7513経由で出力する。

## 構成

```
Nios V/m (50MHz) ── Avalon-MM ──┬─ オンチップRAM 128KB (コード)
                                ├─ JTAG UART / LED PIO / status PIO
                                ├─ altera_avalon_i2c IP (ADV7513設定, 過去プロジェクト方式)
                                ├─ fb_reader 制御レジスタ
                                └─ LPDDR2 UniPHY (200MHz, 128MB) ← フレームバッファ
fb_reader (ピクセルクロック74.1667MHz)
   Avalon-MMバーストマスタ → LPDDR2読み出し → FIFO(64bit×512)
   → RGB565→RGB888変換 → 720pタイミング生成 → ADV7513 (D[23:0]=R,G,B)
```

- 解像度: 1280×720、ピクセルクロック74.1667MHz（125MHz×89/150、altpll）
  → フレームレート約59.93Hz
- フレームバッファ: LPDDR2先頭（CPUアドレス0x1000_0000）にRGB565、stride 2560byte
- テストパターン: カラーバー＋グラデーション＋白枠＋移動する白い四角（動的要素）
- LPDDR2: LPDDR2 SDRAM Controller with UniPHY、x16、200MHz、基準クロック100MHz
  （CLK100M_LPDDR2, PIN_E10）、Half-rate、Avalon 64bit
- ADV7513: altera_avalon_i2c IP（IRQ1、アドレス0x72、HALドライバ）、
  初期化レジスタ列は過去プロジェクト EK-10M50F484_HDMI と同一
  （0xD6=0xC0 HPD常時High、0x41=0x10、固定レジスタ、Input ID 0、
  0x16=0x38、0xAF=0x04 等）。トップで明示的オープンドレイン
  （oeで'0/'z切替、inで読み戻し）。
- LED（全てactive-low、ボードシルク順）:
  LED0(D3,PIN_C3)=LPDDR2キャリブレーション成功、
  LED1(D4,PIN_C4)=キャリブレーション失敗、
  LED2(D5,PIN_C5)/LED3(D6,PIN_D5)/LED4(D7,PIN_C7)=
  ソフトウェアのハートビート（メインループでカウント表示）。
  ※内部信号名 led_n[4:0] はシルクと逆順（led_n[4]=LED0）。

## アドレス配置

| アドレス | ペリフェラル |
|---|---|
| 0x0000_0000 | オンチップRAM 128KB |
| 0x0004_0000 | JTAG UART |
| 0x0004_1000 | LED PIO |
| 0x0004_2000 | adv7513_i2c (altera_avalon_i2c CSR, IRQ1) |
| 0x0004_3000 | status PIO (bit0=init_done, bit1=cal_success, bit2=cal_fail) |
| 0x0004_4000 | fb_reader制御 (0:CTRL, 4:FB_BASE, 8:FRAME_CNT, 12:UNDERFLOW, 16:STRIDE) |
| 0x1000_0000 | LPDDR2 128MB |

## ビルド・実行

```bash
./build_hw.sh   # qsys生成 → Quartusコンパイル → hdmi_test.sof
./build_sw.sh   # BSP + アプリ → software/app/build/hdmi_test.elf
# JTAG書き込み + ELF実行（niosv-download / juart-terminal は環境に合わせる）
```

GUI不使用。Platform Designer構成は `create_qsys.tcl`、
カスタムコンポーネントは `fb_reader.sv` + `fb_reader_hw.tcl`、
ピン割り当ては `build.tcl`（ボードユーザーガイドの表に基づく）。

## 出典

- MAX 10 FPGA 10M50 Evaluation Kit User Guide (Altera docs.altera.com)
  — HDMIピン表3-13、LPDDR2ピン表3-16、クロック表
- ADV7513 Programming Guide / Hardware User's Guide (Analog Devices)
  — 固定レジスタ、Input ID 0 のデータ配置 D[23:16]=R, D[15:8]=G, D[7:0]=B
- LPDDR2 SDRAM Controller with UniPHY IP documentation (Altera)

## 将来拡張（OV5640）

OV5640 (DVP) 入力を追加する場合、カメラ書き込み用Avalon-MMマスタを
LPDDR2に追加し、ダブルバッファで fb_reader と切り替える構成を想定。
ピン配置は `~/fpga/sensors/ov5640/EK-10M50F484.tcl`（PWDN未接続）。

## 実機結果（2026-12-27）

- フルコンパイル成功: LE 14,036/49,760 (28%)、メモリビット 66%、PLL 2/4。
  セットアップ最悪スラック +0.388ns（UniPHY内部resync系ホールドのみ
  -0.1ns程度の微小違反あり）。
- LPDDR2キャリブレーション成功（init_done=1, cal_success=1, cal_fail=0）。
  LED[4]点灯で目視可能。
- LPDDR2 memtest PASS（全128MB疎アクセス＋1MBブロック全数チェック）。
- テストパターン書き込み完了、fb_reader動作中:
  frame_cnt増加、アンダーフローは有効化直後の1フレーム未満のみで
  定常状態では増加なし（複数バースト同時発行で帯域確保）。
- ADV7513無応答問題（解決済み）: 当初PIOビットバンギングI2Cでは
  バス電気的に正常（アイドル両High、プルダウン/リードバック正常）でも
  0x72/0x7AともACKなし・全アドレススキャン無応答だった。
  過去プロジェクト ~/fpga/sample/EK-10M50F484_HDMI と比較したところ
  ピン割り当て（SCL=C16, SDA=B17、HDMIデータ/同期/クロック全て）は
  完全一致しており、差分はI2C実装方式のみだった:
  過去=altera_avalon_i2c IP＋トップ明示オープンドレイン（oe/in分離）、
  当初=双方向PIO＋assign hdmi_scl=i2c_io[1] の一方向接続。
  過去方式に置き換え、初期化列も過去プロジェクトと同一にしたところ
  ACK取得（reg0x42=0xF0: HPD＋モニタセンス）、初期化全ACK、
  モニタにカラーバー＋グラデーション＋移動ボックス表示を
  Webカメラで確認（capture5.jpg〜capture7.jpg、色順正常）。
  なおLED0(D3)のみ点灯は「キャリブレーション成功＋ソフト未到達」
  の正常な状態だった（上記LED対応参照）。

## ハマりどころメモ

- BSPデフォルトでは .rodata/.rwdata/.bss/.heap/.stack が最大メモリ
  （LPDDR2）に配置され、キャリブレーション前にCPUがハングする。
  build_sw.sh で delete/add_section_mapping により全セクションを
  オンチップRAMへ固定している。
- UniPHY使用時は quartus_map 後に生成 pin_assignments.tcl を
  quartus_sta で適用してからフルコンパイルする（DQグループ割当て）。
- CLK125M (PIN_K22) はLPDDR2と同バンクのためI/O規格は1.2-V HSUL。
- altera_iopll/altera_pll はMAX 10で使えないため、ピクセルクロックPLLは
  top.sv で altpll メガファンクションを直接インスタンス化。
- SDCでシステム/LPDDR2/ピクセルの3クロックドメインを非同期指定しないと
  セットアップ違反が大量に出る。
- fb_readerのFIFOは同期読みRAM推論が必須（非同期読みだとLE 140%）。
  バーストは複数同時発行しないと720pでアンダーフローする。
