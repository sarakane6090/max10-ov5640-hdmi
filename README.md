# MAX 10 OV5640 → HDMI

Intel MAX 10 開発キット（EK-10M50F484）で、OV5640 カメラ（DVP）の映像を
LPDDR2 フレームバッファ経由で HDMI 表示する FPGA プロジェクト集です。
RTL は SystemVerilog、制御は Nios V（ベアメタル）です。

![実験室の概念図](docs/images/lab-concept.png)

*実験環境の概念図（生成イメージ図。実写ではなく、被写体は概念的なおもちゃに置き換えています）*

## 完成版（まず見てほしいもの）

| プロジェクト | 内容 |
|---|---|
| [`ov5640-hdmi-raw8`](ov5640-hdmi-raw8/) | **RAW8 720p30**。OV5640 を RAW8（1 byte/画素）出力にして書き込み帯域を半減し、PL 双線形デモザイク＋WB/ガンマ/CCM/彩度で RGB565 化。`0x3824=0x02`（PCLK=SCLK）必須で、720p30 でも PCLK は 42MHz に収まる。ZYBO 版で実証した色構成を移植（MAX 10 側の厚紙カラーバー再校正は未実施で、やや緑寄り） |
| [`ov5640-hdmi-v2`](ov5640-hdmi-v2/) | **720p15 完成版**。表示 VSYNC 割り込み＋キャプチャ完了割り込みによるトリプルバッファ管理。ワード数と FIFO オーバーフローを検査する品質ゲートで不良フレームを表示前に落とすため、間欠ノイズが出ません。紫・ノイズなしを実機目視確認済み |
| [`ov5640-hdmi-480p-v3-color`](ov5640-hdmi-480p-v3-color/) | **480p30 色確定版**。手動 AWB＋ガンマリフト＋SDE 30/18。色味をカラーバー校正で切り分けて調整した落としどころ |
| [`hdmi-test-v2`](hdmi-test-v2/) | LPDDR2 フレームバッファ経由 720p テストパターン（割り込み＋トリプルバッファ） |

## 切り分け・校正の記録

| プロジェクト | 内容 |
|---|---|
| [`ov5640-hdmi-v2-3824exp`](ov5640-hdmi-v2-3824exp/) | RAW8 で必須だった `0x3824=0x02`（PCLK=SCLK）を RGB565 720p15 へ横展開する実験。等価構成は動作するが PCLK・帯域とも利点がなく、v2 へは反映しないと判定した記録。帯域軽減は RAW8 化が正解という結論の裏付け |
| [`ov5640-colorbar-calib`](ov5640-colorbar-calib/) | センサ内蔵カラーバー（上半分・固定）＋CPU 描画基準バー（下半分）の分割表示。U/V 非対称な SDE 彩度低下が色圧縮と周期 7 斜めストライプの主因と特定した記録 |
| [`ov5640-hdmi-480p-v3-fbdump`](ov5640-hdmi-480p-v3-fbdump/) | フレームバッファ直ダンプ基盤（表示面固定、JTAG UART 転送、CRC32 付き） |
| `ov5640-hdmi` / `ov5640-hdmi-480p` / `hdmi-test` | 初期版（ダブルバッファ／単一バッファ）。完成版との比較用に保存 |
| `max10-blink` / `niosv-hello` | MAX 10 LED 点滅、Nios V/m Hello World（スモークテスト） |
| — | ZYBO Z7-20（Zynq-7000）ベアメタル Hello World は別リポジトリ [zybo-z7-20-baremetal](https://github.com/sarakane6090/zybo-z7-20-baremetal) に分離しました |

開発の経緯・切り分け・判断理由は [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) にまとめています。

## 起動失敗の根本原因（特定済み）

長く「起動ごとのばらつき」と見えていた JTAG UART 空・黒画面の起動失敗は、
設計やセンサではなく **Ashling GDB サーバの ELF ロード破壊**が原因でした。
ロード直後に on-chip RAM をダンプして ELF の期待値と比較すると、セクション内の
ランダムな位置で 4 バイトワードが 1 個欠落し、以降が -4 バイトずれていることが
分かりました。ずれたコードを実行するため main() 到達前に illegal instruction
trap で停止していたのです。ダウンロードを OpenOCD 方式
（`niosv-download -g -o`）に切り替えると起動 45 回＋ロード検証 15 回の
60/60 がクリーンでした。詳細は
[`ov5640-hdmi-raw8`](ov5640-hdmi-raw8/) の README と
[docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) に記録しています。
他プロジェクトの `run.sh` への OpenOCD 方式の横展開は未実施です。

## 既知の残課題

- 起動ごとの不良フレーム率のばらつき（0.7%〜60%）。品質ゲートが表示を保護しますが、高い起動では実効フレームレートが下がり、かくついて見えます（上記の起動失敗とは別問題）
- RAW8 720p60 候補（SCLK=PCLK 67.2MHz＋ブランキング短縮）は未判定。RAW8 の色味は MAX 10 側での厚紙カラーバー再校正が未実施
- 480p60 化（実センサ DVP 信号と FPGA 入力の相互作用でワード欠落。ダミー DVP では 85MHz でも正常）
- 各 README に切り分け結果と次の一手を記録しています

## 環境・再現手順

- ボード: EK-10M50F484（MAX 10 10M50DAF484C6GES）、OV5640 DVP モジュール、HDMI は ADV7513
- ツール: Quartus Prime Lite 25.1std（Nios V ライセンス要）、Ubuntu 22.04.5 LTS
- 各プロジェクトは CLI スクリプト（`create_qsys.tcl`、`build.sh`、`run.sh` 等）で再現可能にしています。詳細は各プロジェクトの README を参照してください
- 生成物（`.sof`、ビルド出力、ダンプ等）は `.gitignore` で除外し、ソース・スクリプト・README のみを追跡しています

## 開発体制について

このプロジェクト集は、人間と AI アシスタント **Muse**（Meta のパーソナル AI エージェント。
この開発では「むぎ」という名前で呼ばれています）との共同作業で進めました。

- **Muse（むぎ）**: 環境構築、設計、SystemVerilog / C 実装、合成、実機検証、切り分け実験、記録
- **人間**: 方針・優先順位の決定、配線・部品購入・機器配置、モニタ目視確認、仮説の提案

専用 PC 上で Muse が SSH 経由で Quartus / Vivado を CLI 駆動し、
カウンタ・フレームバッファダンプ・カラーバー校正といった実測に基づいて
デバッグを進めた記録が、各 README と開発ストーリーに残っています。

## ライセンス

- 自作部分は **MIT**（[LICENSE](LICENSE)）
- OV5640 センサ初期化レジスタ表を含むファイルは、Linux カーネルの
  `drivers/media/i2c/ov5640.c` 由来のため **GPL-2.0-or-later** です。
  該当ファイルには SPDX ヘッダを付け、出典を [NOTICE](NOTICE) に明記しています
  （全文は [LICENSES/GPL-2.0-or-later.txt](LICENSES/GPL-2.0-or-later.txt)）
