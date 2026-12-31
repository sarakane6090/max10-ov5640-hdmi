# max10-ov5640-hdmi — 最終版

OV5640カメラ（RAW8）→ MAX 10 FPGAでデモザイク・色処理 → LPDDR2トリプルフレームバッファ → HDMI 720p60表示、の最終版です。EK-10M50F484（Intel MAX 10）+ Nios V/m、HDLはSystemVerilog。

「むぎ」は **Muse（MetaのパーソナルAIエージェント）** です。環境構築・設計・実装・実機検証・切り分け・記録をClaude（むぎ）が、方針・配線・目視判断を人間が担当しました。

![構成ブロック図](experiments/docs/images/ov5640-hdmi-raw8-block.png)
（生成イメージではなく、正確性を優先して描画した図。Avalon-MMライトは空中線表記でLPDDR2へ接続）

## 最終版スペック

- 入力: OV5640 DVP RAW8 1280×720@30（既定。SCLK=PCLK 42MHz、HTS1892/VTS740、`0x3824=0x02`、DVP駆動2x `0x302c=0x42`）。キャプチャ60fps（SCLK=PCLK 67.2MHz、HTS1520/VTS735）へ切替可能（表示は720p60のまま、下記）
- 画像処理（PL）: 双線形デモザイク（Bayer phase1）、黒レベル16、WB 123/128/121（厚紙カラーバー校正済み）、ガンマ、CCM、彩度144/128。センサAWB OFF
- フレームバッファ: LPDDR2 RGB565トリプルバッファ（2MiBストライド）、割り込み＋品質ゲート（画素数exact・overflow=0のみ表示）
- 表示: HDMI 720p60（ADV7513）、FPS OSD（CAM/EFF、表示側重ね、FBは汚れない）
- クロッククロッシング: Platform Designer FIFO方式（HANDSHAKE既定が帯域律速だった。詳細は [experiments/README.md](experiments/README.md) と [experiments/docs/DEVELOPMENT.md](experiments/docs/DEVELOPMENT.md)）
- PWDN/RST電源投入シーケンス実装済み
- ダウンロードはOpenOCD方式（`niosv-download -g -o`。Ashling方式はELFロード破壊のため不使用）

## ディレクトリ構成

```
rtl/top.sv                  統合のみ（PWDN/RSTシーケンス含む）
rtl/capture/cam_capture.sv  DVP受信・ラインバッファ・3x3ウィンドウ・
                            4画素パック
rtl/capture/demosaic.sv     双線形デモザイク（1段）
rtl/capture/wb_gamma.sv     黒レベル/WB/ガンマ（1段）
rtl/capture/ccm.sv          CCM 3x3（積→和/クランプ、2段）
rtl/capture/saturation_rgb565.sv  彩度・RGB565化（差分1段＋組み合わせ）
rtl/display/fb_reader.sv    720pタイミング・画素アンパック・表示出力
rtl/display/fps_osd.sv      FPS OSD（表示側重ね、フォントROM含む）
rtl/control/cam_csr.sv      cam_capture CSR（レジスタ0〜43）
rtl/control/fb_csr.sv       fb_reader CSR（レジスタ0〜31）
rtl/memory/cam_async_fifo.sv   非同期FIFO（グレイコードポインタ、overflow会計）
rtl/memory/cam_burst_writer.sv Avalon-MMピンポンバーストライタ＋書込み管理
rtl/memory/fb_fetch_engine.sv  Avalon-MMバーストリーダ＋FIFO RAM・破棄会計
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

2026-12-31に機能別モジュール分解を実施しました。純粋なデータパス（デモザイク、黒レベル/WB、ガンマ、CCM、彩度、RGB565化）とFPS OSDを切り出し（パイプライン段数・レイテンシ不変）、CSRは `rtl/control/` に集約しました（レジスタマップ不変、ソフトウェア変更なし）。状態を持つ管理レジスタ（書き込みシャドウ、IRQ、フレーム境界ラッチ等）はエンジン側に残し、CSRのデコード済み書き込みストローブで駆動します。続けてDMAも分離しました（非同期FIFO／バーストライタ／フェッチエンジンを `rtl/memory/` へ。境界は従来のセクション境界そのままで、CDC構造・破棄ビート会計・レジスタマップは不変）。各段階でシミュレーション・合成・実機確認（stageD good550/bad0、underflow定常増分0）を行いました。

## ビルド・実行

```sh
./build_hw.sh   # qsys生成 → Quartusコンパイル → max10_ov5640_hdmi.sof
./build_sw.sh   # Nios V BSP + アプリ → software/app/build/max10_ov5640_hdmi.elf
                # 既定は起動時30fps。CAPTURE_FPS=60 ./build_sw.sh で60fps
./run.sh        # JTAG書き込み + ELFダウンロード（OpenOCD）+ UART取得
                # 実行中にキー 3=30fps / 6=60fps / t=トグル
```

環境: Quartus Prime Lite 25.1std、Nios Vライセンス、Ubuntu 22.04.5 LTS。

## 実験の記録

到達までの実験・切り分け・ベンチマークは [experiments/README.md](experiments/README.md) と [experiments/docs/DEVELOPMENT.md](experiments/docs/DEVELOPMENT.md) に残しています。LPDDR2実効レートベンチは `experiments/lpddr2-bench/`。

## 起動依存underflowの原因と対策（2026-12-30）

全画素マゼンタ・キャプチャ正常・再起動で復帰、という起動依存の
表示underflowは、`fb_reader` のフレーム境界での破棄ビート会計が
原因だった。旧実装は前フレームの未着ビート数を8bitの
`discard_remaining` で数えていたが、フレーム境界で到着した
ビートの分を無条件に引くため、未着0で到着すると255へ
アンダーフローし得た。また前フレームの破棄残りがある状態で
次の境界を迎えると残りを数え落とした。破棄カウンタが過大に
なると、新フレームのバーストは発行されても到着ビートが全て
破棄され、`beats_inflight` が減らないため発行も止まり、
「5バースト/フレーム発行・160ビート/フレーム到着・全て破棄・
FIFO空」という自己持続状態に入る。実機の異常状態で
fb読出ビート増分160/フレーム・wait増分0・FIFO水位0を確認し、
LPDDR2キャリブレーションやクロッククロッシングアダプタの
停止ではないことを切り分けた。ELF再ロードでは復帰せず、
SOF再書込（リセット）でのみ復帰することも確認した。

対策（現 `rtl/memory/fb_fetch_engine.sv`）:

- 破棄残り＋inflight＋境界で受理されたリクエストを合計し、
  境界到着ビート分を引く会計に変更（0で飽和、カウンタ10bit化）。
- フレーム境界で `waitrequest` 中のリクエストを取り下げない
  （Avalonプロトコル違反）。受理後にそのビートを破棄する
  `cancel_pending` 状態を追加。
- 破棄ビートのドレイン中は新規発行を止め、フレーム取得を
  常にクリーンな状態から開始する。
- 発行ゲートが受理中バーストを数え落としてFIFO満杯
  （水位512・ビートドロップ、inflight最大160）に達していた
  点も修正（inflight上限128、水位最大510、ドロップ0）。
- ビートが約6.7ms途絶えたら会計をクリアするウォッチドッグと、
  状態・診断カウンタ（レジスタ29〜31、定常ログに表示）を追加。
  ウォッチドッグ後に遅れて届くビートはstrayとして抑制する。

検証: 修正版でフル起動（SOF+ELF）5回すべて段階underflow増分0・
定常増分+0・診断カウンタ0。従来トラップを再現したELF再ロード
条件（SOFなし、タイミング切替リトライ経路）でもunderflow増分0・
fb帯域147MB/s表示値を維持した。なお起動直後のunderflow累計
（約1.6万〜75万）は `fb_reader` 有効化直後の部分フレーム分で、
段階・定常の増分が0であることで判定する。

## キャプチャ30/60fps切替（2026-12-31）

HW構成は変えず、センサタイミングテーブル切替のみでキャプチャ
720p30/60を切り替えられます。表示はどちらもHDMI 720p60で、
FPS OSDのCAM/EFFも追随します（30fps時はCAM約30.0、EFF約30）。

- 起動時選択: 既定30fps。`CAPTURE_FPS=60 ./build_sw.sh` で60fps起動。
  30fps起動時は段階遷移の後半（67MHz系）を省略し、stageB
  （raw30）で定常に入ります。
- 実行時切替: `./run.sh` 実行中にキー `3`（30fps）/`6`
  （60fps）/`t`（トグル）。切替時はキャプチャ停止→スタンバイ
  でテーブル適用→再開し、5秒測定でbad率2%以下・underflow
  増分0を判定します。30→60は直接遷移を試し、失敗時は実績
  ある段階遷移（67low→67mid→60）、それでも駄目なら30fpsへ
  戻します。`run.sh` はELFダウンロード中はjuart-terminalの
  stdinを切り離し（tty stdinだとJTAGチェーンをロックして
  OpenOCDが失敗するため）、バナー確認後にstdin付きで再起動
  してキーを受け付けます。
- 30fpsはSCLK=PCLK 42MHz・HTS1892/VTS740でライン時間45µs
  （60fpsは67.2MHz・HTS1520/VTS735で22.6µs）。露光レジスタ
  値が同じでも露光時間が約2倍になり、AECゲインが下がります。

実機比較（2026-12-31、照明点灯・照度61〜64lx、同一被写体、
定常統計ログの `ae`/`noise` 行。noiseは表示FB中央部の緑
チャンネル平均・横隣接差・連続フレーム差）:

| | 60fps | 30fps |
|---|---|---|
| 実測fps / PCLK | 60.15 / 67.199MHz | 29.99 / 42.000MHz |
| 露光レジスタ 0x3500-02 | 0x001bc | 0x001bc（時間は約2倍） |
| AECゲイン | 15.50x（上限） | 8.00x |
| FB平均（緑） | 87.3 | 87.3 |
| 横隣接差 hdiff | 10.53 | 9.77 |
| フレーム間差 tdiff | 11.3 | 8.7 |
| bad / underflow増分 | 0 / 0 | 0 / 0 |

ゲインが上限15.5倍から8倍へ下がり、時間ノイズ指標tdiffが
約23%改善しました。実ユースケースで60fpsが過剰なら30fpsを
推奨します。2026-12-31にリポジトリ既定を30fpsへ変更しました
（60fpsは起動時選択・実行時キーで切替可能）。

## 残課題

- 長期安定性・温度依存の検証
- 480p60化（センサDVP相互作用でワード欠落、未解決）
- ELF再ロード時のバッファ管理状態不整合（表示トラップとは別。
  通常運用はSOF+ELFのフル起動）

## ライセンス

自作部分はMIT（[LICENSE](LICENSE)）。OV5640初期化レジスタテーブルを含むファイルのみGPL-2.0-or-laterで、最終版では `software/driver/ov5640_tables.h` に分離しています。詳細は [NOTICE](NOTICE)。
