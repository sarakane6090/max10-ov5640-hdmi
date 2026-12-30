# max10-ov5640-hdmi — 最終版

OV5640カメラ（RAW8）→ MAX 10 FPGAでデモザイク・色処理 → LPDDR2トリプルフレームバッファ → HDMI 720p60表示、の最終版です。EK-10M50F484（Intel MAX 10）+ Nios V/m、HDLはSystemVerilog。

「むぎ」は **Muse（MetaのパーソナルAIエージェント）** です。環境構築・設計・実装・実機検証・切り分け・記録をClaude（むぎ）が、方針・配線・目視判断を人間が担当しました。

![構成ブロック図](experiments/docs/images/ov5640-hdmi-raw8-block.png)
（生成イメージではなく、正確性を優先して描画した図。Avalon-MMライトは空中線表記でLPDDR2へ接続）

## 最終版スペック

- 入力: OV5640 DVP RAW8 1280×720@60（SCLK=PCLK 67.2MHz、HTS1520/VTS735、`0x3824=0x02`、DVP駆動2x `0x302c=0x42`）
- 画像処理（PL）: 双線形デモザイク（Bayer phase1）、黒レベル16、WB 123/128/121（厚紙カラーバー校正済み）、ガンマ、CCM、彩度144/128。センサAWB OFF
- フレームバッファ: LPDDR2 RGB565トリプルバッファ（2MiBストライド）、割り込み＋品質ゲート（画素数exact・overflow=0のみ表示）
- 表示: HDMI 720p60（ADV7513）、FPS OSD（CAM/EFF、表示側重ね、FBは汚れない）
- クロッククロッシング: Platform Designer FIFO方式（HANDSHAKE既定が帯域律速だった。詳細は [experiments/README.md](experiments/README.md) と [experiments/docs/DEVELOPMENT.md](experiments/docs/DEVELOPMENT.md)）
- PWDN/RST電源投入シーケンス実装済み
- ダウンロードはOpenOCD方式（`niosv-download -g -o`。Ashling方式はELFロード破壊のため不使用）

## ディレクトリ構成

```
rtl/top.sv                  統合のみ（PWDN/RSTシーケンス含む）
rtl/capture/cam_capture.sv  DVP受信・デモザイク・WB/ガンマ/CCM/彩度・RGB565化
                            （非同期FIFO・Avalon-MMライタ・CSR/IRQ含む）
rtl/display/fb_reader.sv    Avalon-MMリーダ・FIFO・720pタイミング・FPS OSD
                            （CSR/IRQ含む）
rtl/memory/ rtl/control/    上記モジュール内の該当セクションへの案内
software/main.c             初期化とメインループ・統計表示
software/board.h            ベースアドレス・CSR定義
software/driver/ov5640.c    OV5640 SCCB制御・色設定・タイミング切替
software/driver/ov5640_tables.h  OV5640設定テーブル（GPL-2.0-or-later）
software/driver/adv7513.c   ADV7513 I2C制御
software/driver/buffer_manager.c  トリプルバッファ管理・割り込み
software/utils/log.c        非ブロッキングデバッグプリント
software/utils/osd.c        FPS計算・OSD更新
experiments/                これまでの実験プロジェクト一式
                            （旧トップREADMEは experiments/README.md）
```

メモリ/制御ロジックは検証済みタイミング・CDC挙動を変えないため、cam_capture/fb_reader内のセクションとして保持しています（各ファイルのセクションバナー参照）。

## ビルド・実行

```sh
./build_hw.sh   # qsys生成 → Quartusコンパイル → max10_ov5640_hdmi.sof
./build_sw.sh   # Nios V BSP + アプリ → software/app/build/max10_ov5640_hdmi.elf
./run.sh        # JTAG書き込み + ELFダウンロード（OpenOCD）+ UART取得
```

環境: Quartus Prime Lite 25.1std、Nios Vライセンス、Ubuntu 22.04.5 LTS。

## 実験の記録

到達までの実験・切り分け・ベンチマークは [experiments/README.md](experiments/README.md) と [experiments/docs/DEVELOPMENT.md](experiments/docs/DEVELOPMENT.md) に残しています。LPDDR2実効レートベンチは `experiments/lpddr2-bench/`。

## 残課題

- 起動依存の表示underflow（全画素マゼンタ塗りつぶし、キャプチャ正常、再起動で復帰。機構未特定）
- 長期安定性・温度依存の検証
- 480p60化（センサDVP相互作用でワード欠落、未解決）

## ライセンス

自作部分はMIT（[LICENSE](LICENSE)）。OV5640初期化レジスタテーブルを含むファイルのみGPL-2.0-or-laterで、最終版では `software/driver/ov5640_tables.h` に分離しています。詳細は [NOTICE](NOTICE)。
