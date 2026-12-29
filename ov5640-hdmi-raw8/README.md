# OV5640 RAW8 + PLデモザイク -> LPDDR2 -> HDMI 720p (MAX 10実験)

OV5640をRAW8出力（1 byte/画素）で動かし、MAX 10側で双線形デモザイク＋
黒レベル/WB/ガンマ/CCM/彩度を行ってRGB565化し、LPDDR2トリプルバッファ
経由でHDMI 720p60表示する実験プロジェクト。完成版
[ov5640-hdmi-v2](../ov5640-hdmi-v2/)（RGB565 720p15）とは別プロジェクト
として分け、v2は変更していない。色構成はZYBO Z7-20版
（zybo-z7-20-baremetal/ov5640-hdmi、RAW8 720p60実証済み）で厚紙
カラーバー校正した最終値を移植した。

## 構成

- ボード: EK-10M50F484 (10M50DAF484C6GES), Quartus Prime Lite 25.1std
- CPU: Nios V/m, on-chip RAM 128KB, JTAG UART（ログは非ブロッキング）
- LPDDR2: UniPHY, Avalon-MM 64bit, base 0x1000_0000
- フレームバッファ: 3面, 2MiB stride（v2と同一）
- 表示: 1280x720@59.93Hz, ADV7513（v2と同一）
- キャプチャ: OV5640 DVP RAW8 1280x720、HREFギャップ同期、
  PCLKネガティブエッジサンプリング（v2と同一）
- 割り込み＋トリプルバッファ管理、品質ゲートはv2方式を踏襲し、
  ゲート条件に画素数921600・ライン数720正確を追加
- PWDN/RESETは未接続（v2で動作実績あり）

### デモザイク/色パイプライン（cam_capture, PCLKドメイン）

ZYBO版 `rtl/cam_capture.sv` の5段パイプラインを移植:

1. 双線形デモザイク平均（3x3窓、Bayer phase既定1、左端/上端2画素は
   グレー代替。ZYBOと同一の位相対応・同一の1画素ずれ挙動）
2. 黒レベル16減算＋WB（R116/G128/B124、128=1.0x）＋PLガンマ
3. CCM 3x3乗算（係数1/32スケール
   `[62,-9,-16; -16,31,15; -14,-31,79]`）
4. CCM和/クランプ
5. 輝度/差分→彩度144/128→RGB565、4画素/64bitワードにパックして
   既存の非同期FIFO→Avalonバーストライタへ

ZYBO版との差分:

- ラインバッファは2本ではなく**3本ローテーション**（各2048x8、
  使用は1280列）。MAX 10 M9Kでは同一バッファの読み書き同時アクセスの
  読み出し値が不定になり得るため、書いているバッファを読まない構成に
  した。各バッファは1リードポート（登録出力）＋1ライトポートでM9K推論。
  初回合成では2リードポート構成がRAM推論されずLE化したため修正した。
- 短いラインはゼロパディングしない（v2はパディングしていた）。
  ワード数/画素数が不正確になり品質ゲートでそのフレームを落とす。
- 色パラメータはAvalonレジスタ27-31（WB/CCM0-2/COLOR_CTRL）で設定可能。
  準静的レジスタとしてPCLKドメインへ2段同期するので、キャプチャ有効化
  前に設定すること。リセット既定値もZYBO最終値。
- 統計レジスタ32-35を追加: PCLK/フレーム、画素数/フレーム、
  バイト数/フレーム、ライン数/フレーム（制御アドレスを5bit→6bitに拡張）。

資源見積り（合成前）: ラインバッファ 3x2048x8=49kbit、乗算器15個
（WB3+CCM9+彩度3）、パイプラインレジスタ/加算器でLE約1-2k。
実測は下記「合成結果」のとおり見積りどおりだった。

帯域: FB書き込みはRGB565のままなので720p30で55MB/s、表示読み出し
720p60で111MB/s、合計平均166MB/s。DVP入力は720p30でも42MB/s
（RGB565 720p15と同レート）。

## センサ設定候補

fps = SCLK / (HTS x VTS)。RAW8ではSCLK=PCLK（1 byte/画素）。
XCLK 24MHz、初期化表・720p表はv2と同一で、フォーマットのみ
`0x4300=0x00`（RAW8 BGGR）、`0x501f=0x03`（ISP RAW/DPC）、
`0x5001=0x82`（センサAWB OFF）に変更。

| 候補 | 設定 | SCLK=PCLK | HTS/VTS | fps | 根拠 |
|---|---|---|---|---|---|
| A: RAW8 720p15（開始点） | mult105 (`0x3036=0x69`), `0x3035=0x41`, `0x3824=0x02` | 21MHz | 1892/740 | 15.0 | v2 RGB565 720p15と同一PLL＋PCLK分周2。`0x3824=0x01`のままだとPCLK42MHzでHREF幅1280のまま画素数が数十/フレーム欠け、FIFO満杯・表示underflow増加を実測したため分周2が必須 |
| B: RAW8 720p30（目標） | mult210 (`0x3036=0xd2`), `0x3035=0x41`, `0x3824=0x02` | 42MHz | 1892/740 | 30.0 | ZYBO raw30実証済み。DVPピン速度はv2 RGB565 720p15（42MHz）と同一でMAX 10実績帯域内 |
| C: ブランキング短縮30fps | SCLK33.6MHz（例 sys2/mult84）, `0x3824=0x02` | 33.6MHz | 1520/735 | 30.1 | PCLKをさらに下げられるが、HTS1520はZYBOで67.2MHz時のみ実証。Bが通れば不要 |
| D: 720p40 | sys3/mult210 (`0x3035=0x31`) | 56MHz | 1892/740 | 40.0 | ZYBOでSCLK56MHz画素数exact（39.7fps）。MAX 10では480p30のPCLK約56MHz安定実績帯域 |
| E: 720p60（ストレッチ） | mult84 (`0x3036=0x54`), `0x3035=0x11`, `0x3824=0x02` | 67.2MHz | 1520/735 | 60.1 | ZYBO最終構成。MAX 10では56MHz安定〜84MHz帯ワード欠落の間の未知帯域。30fps安定後に単独で判定 |
| 禁止 | SCLK84MHz狙い各種 | 64-65で頭打ち | - | 60 | ZYBOでHREF幅切り詰め（画素数約590k）。使わない |

ポイント: RAW8化で720p30のPCLKは42MHzであり、480p60でワード欠落した
約84MHz帯には入らない。ブランキング短縮はPCLK低減のためではなく
60fps化（候補E）のための手段。

SDCのcam_pclk制約は14.0ns（71.4MHz、ZYBOと同一）に設定し、候補Eの
67.2MHzに対するヘッドルームも合成で確認する。実動作点は42MHz。

## ビルド・実行

    ./build_hw.sh   # qsys生成 -> Quartus compile -> hdmi_test.sof
    ./build_sw.sh   # Nios V BSP + app -> software/app/build/hdmi_test.elf
    RUN_SECS=120 ./run.sh   # JTAG書き込み + ELFダウンロード + UARTログ

アプリは段階を順に実行しUARTへログを出す:

1. テストパターン表示、LPDDR2校正・メモリテスト
2. センサID確認＋初期化（RAW8 720p15、候補A）
3. stageA測定5秒（fps/good/bad/bad率/画素数/ライン数/overflow/
   競合/FB平均）→ 合否判定（fps13-17、good>=50、bad率<=10%、
   画素数・ライン数正確）
4. stageA合格時のみ候補B（720p30）へ切替えて測定5秒→判定
   （fps27-33、good>=100、bad率<=5%、画素数・ライン数正確、競合0）。
   不合格なら候補Aへ自動復帰して再測定
5. センサ内蔵カラーバー（`0x503d=0x80`）のFBパッチ平均8点で
   Bayer位相/色順を確認→カラーバーOFF
6. 定常統計5秒ごと

測定窓のfpsはdelay_usの近似で実際より低く出る（stageBで27.4表示、
実fpsはCAM_SYS_CYCLESから29.99）。判定閾値はそれを織り込んでいる。

## 実機検証手順

1. MAX 10へOV5640（PWDN/RESET未接続）とHDMIを接続し、USB列挙
   （USB-BlasterII）を確認する。
2. `./build_hw.sh && ./build_sw.sh` 後、`RUN_SECS=120 ./run.sh`。
3. UARTログで stageA/stageB の判定、fps、PCLK/フレーム
   （A/Bとも約1,400,080）、画素数921600、ライン720、
   bytes/frame 921600、overflow、bad率、競合カウンタを確認する。
4. 色はFB統計（FB平均、カラーバーパッチ）で判定し、Webカメラは
   表示有無・画角の補助に留める。被写体画像はリポジトリに入れない。
5. 目視確認: 表示のちらつき/シアー/ノイズ帯、動きの滑らかさ
   （30fps化の体感）、色味（白の色かぶり、彩度）。
6. 起動ごとのbad率ばらつきがあるため、複数回起動・数分観測してから
   安定と判断する。単発成功で確定しない。

## 合成結果

2026-12-29、Quartus Prime Lite 25.1std、フルコンパイル成功:

- LE 30,242/49,760（61%、v2比+1,419）
- メモリ 1,230,256/1,677,312bit（73%、v2比+49,152bit＝ラインバッファ分）
- 埋め込み乗算器 19/288（7%）、PLL 3/4
- cam_pclk setup slack +1.366ns（Slow 85C、14.0ns＝71.4MHz制約。
  実動作42MHzに対しては約+11ns、候補E 67.2MHzに対しても余裕あり）
- memphy resyncのhold slack負（-0.06〜-0.12ns）はv2にもある既知事項

## 実機検証結果

2026-12-29、EK-10M50F484＋OV5640（PWDN/RESET未接続）＋HDMIで実機検証。
USB-BlasterII列挙確認後、`RUN_SECS=150 ./run.sh` で段階実行した
（UART空の起動失敗が2回あり、再実行で回復。v2でも既知のばらつき）。

- stageA RAW8 720p15（候補A、`0x3824=0x02`）: 測定窓で
  good=68 / bad=0 / ovf_drop=0、画素数921600・ライン720・
  bytes/frame 921600正確、FB平均[107,115,105]。判定PASS。
- stageB RAW8 720p30（候補B、mult210+`0x3824=0x02`）:
  good=137 / bad=0 / ovf_drop=0、画素数・ライン数正確、
  FB平均[111,119,108]。判定PASSし30fpsを維持。
  定常統計では fps=29.99、PCLK=41.999MHz、PCLK/frame=1,400,079、
  words/line=320、競合カウンタ conflict_fb=0 / conflict_cam=0、
  表示underflowは起動時分から定常増加なし（+0）。
  約2分観測でgoodは増え続け、bad_word_drop=69・ovf_drop=2は
  起動/切替/カラーバー期間分で定常では増加しなかった。
  fifo_max=1024（起動/切替時に満杯到達。定常overflow増加なし）。
- センサ内蔵カラーバーのFBパッチ平均（RGB 0-255）:
  [176,180,182] [179,185,180] [136,171,145] [104,156,104]
  [195,129,127] [149,25,7] [1,71,87] [130,150,152]。
  赤パッチはR優位、青パッチはB優位でBayer phase1・色順は妥当。
- Webカメラでモニタ表示を確認: 厚紙カラーバーがシアー・ノイズ帯
  なしで表示された（画像はリポジトリに入れていない）。
- 最終状態はRAW8 720p30表示のまま残した。

残課題・注意:

- 起動ごとのbad率ばらつきとUART空起動失敗はv2同様にあり得る。
  複数回起動での再現確認が望ましい。
- 色味はZYBO校正値の移植で、MAX 10側での厚紙カラーバー再校正は
  未実施。FB平均はやや緑寄り（[111,119,108]）だが被写体・照明依存。
- 候補E（720p60、PCLK67.2MHz）は未実施。30fps安定を複数起動で
  確認してから単独で判定すること。
- ソフトウェア: vsnprintfが浮動小数点printfを引き込みプログラムが
  121.6KBとなり、128KB on-chip RAMでスタック余地が88Bしか残らず
  実機でstack smashingが発生した。整数専用ミニフォーマッタに置換し
  60.8KBに削減して解決した。今後のNios Vプロジェクトでも
  vsnprintf/printfの浮動小数点引き込みに注意すること。

## 注意

- 初期化表を含む `software/main.c` はGPL-2.0-or-later（既存方式踏襲）。
  その他はMIT。
- fb_readerのmem_burstcountポート7bit、PCLKネガティブエッジ
  サンプリング必須など、v2の注意点はそのまま当てはまる。

## 起動失敗（JTAG UART空）の解析 2026-12-29

約1時間の切り分け結果。結論は「原因の完全特定には至らず、
自動リトライで実用上回避」。

### 再現率（同一SOF/ELF、バナー有無で判定）

| 手順 | 失敗 |
|---|---|
| 従来run.sh相当（juart先行、`-g`のみ） | 3/10 |
| A: `niosv-download -g -r`（debug reset付き） | 2/10 |
| B: juart-terminalをダウンロード後に起動 | 1/10 |
| C: SOF書き込み後5秒待ってからダウンロード | 4/10 |

有意差と言えるほどの差はなく、どの手順でも発生する。

### 失敗時の状態（実測）

- モニタは黒画面（Webカメラで確認）。LED PIOはリセット値0x1fのまま。
- juart-terminal再接続では回復しない。`niosv-download -g -r`
  （ELF再ロードなしのreset+go）でも回復しない。
- GDBでhaltして読むと、CPUはtrap handlerの`break_operation`
  （0x104のebreak）で停止。mcause=2（illegal instruction）。
  2つの型を観測した:
  1. mepc=0xe70c（.rwdata内のalt_fd_list付近＝データ領域を実行）、
     mtval=0xe6d8（alt_dev_null）、mie=0x70080、mip=0x80（timer pending）、
     sp=0x1ff20、tp=0xd604。alt_sys_init前後まで進んだ形跡。
  2. mepc=0xffe0ffe0（ゴミ値）、mie=0、tp=0、sp=0x1ffa0。
     _start直後〜alt_load付近で落ちた形跡。
- つまり「CPUが起動していない/JTAG UARTだけ死んでいる」のではなく、
  main()到達前にillegal instructionでtrapしてebreak停止している。
  LPDDR2キャリブレーションは成功している（status PIO=0x3）。
- PCをentry（0x3b7c）に設定してcontinueしても回復しなかった（1回）。
- **ELFを再ダウンロード（SOF再書き込みなし）すると回復した（1回）。**

### 原因判定（推測、未確定）

- 確定: main()前のillegal instruction trap。データ領域へのジャンプや
  ゴミmepcから、関数ポインタ/戻りアドレス等の破壊が疑われる。
- 推測: SOF書き込み直後、ELFロード前にCPUが未初期化RAMを実行して
  周辺/メモリを触ること、またはgdbの`continue&`+detach競合が
  関与する可能性がある。ただし`-r`付き・juart後起動・待ち時間変更の
  どれでも消えなかったため、単一要因ではなさそう。
- 完全特定には、失敗時のメモリダンプと正常時とのdiff、または
  mtvec/break_operationへの計装が必要。今回は時間上限のため未実施。

### 対策（実施済み）

- `run.sh`に自動リトライを組み込んだ: バナーが12秒以内に出なければ
  ELFダウンロードを最大3回まで再試行する。SOFは再書き込みしない。
- 検証: 新run.shで起動し、720p30定常（fps=29.99、PCLK=41.999MHz）
  への到達を確認。リトライ発動自体の再現確認は未実施
  （ELF再ダウンロード単体での回復は1回実測済み）。
- 残課題: 根本原因特定、他プロジェクト（v2等）へのリトライ横展開は
  未実施。横展開する場合は各run.shへ同じ方式を適用すること。

### 続報: 根本原因はAshling GDBサーバのロード破壊（2026-12-29）

自動化した再現実験とメモリダンプdiffで根本原因を特定した。

- 起動失敗率: Ashling（既定）ELFのみ再ダウンロード3/15、SOF込み1/10。
  SOF書き込みやCPUの未初期化RAM実行は必須条件ではない。
- OpenOCD（`niosv-download -o`）: ELFのみ0/15、SOF込み0/30。
- ロード直後（CPU halted、PC=_start）にon-chip RAMをダンプしELF
  PT_LOAD期待値と比較: Ashlingはjuart併走2/10、juartなし3/15で破壊、
  OpenOCDは0/15。juart-terminal併走は要因ではない。
- 破壊パターン: セクション（.textまたは.rwdataイメージ）内のランダムな
  位置で4バイトワードが1個欠落し、セクション末尾まで全体が-4バイト
  ずれる。末尾ワードは重複して埋まる。例: 0x6dc、0x2f68、0x9b58
  （.text）、0xfed0（.rwdataイメージ）から欠落開始。
- ダンプ自体の誤りではないことは、OpenOCD経由とAshling経由の
  独立した読み出しが完全一致することで確認した。
- ずれたコードを実行するため、main()前にillegal instruction trap
  （mcause=2）し、データ領域実行やゴミmepcとして観測されていた。
  関数ポインタ破壊や割り込みは原因ではなかった。

対策: `run.sh`のダウンロードをOpenOCD方式（`niosv-download -g -o`）に
変更した（起動45回＋ロード検証15回、計60/60クリーン）。
バナー待ち自動リトライは安全網として残した。
他プロジェクト（v2等）のrun.shは未変更で、同じ方式への横展開が望ましい。
Ashling経路でワードが落ちる内部理由（JTAG TCK 24MHz、program buffer
経由のabstract command等）は未特定だが、OpenOCD経路で回避できる。
