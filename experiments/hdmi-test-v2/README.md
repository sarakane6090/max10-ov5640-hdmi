# HDMIテストパターン v2（トリプルバッファ＋割り込み管理）— EK-10M50F484

`hdmi-test`（v1、保存済み・変更禁止）の後継。v1は単一フレームバッファへ
Nios Vが移動白ボックスを直接描き直していたため、描画と読み出し走査が
交差してちらつきが目視確認された。v2は書き込み側・読み出し側とも
割り込み可能にし、SW（Nios V割り込みハンドラ）が面を管理する
トリプルバッファ構成にした。720pタイミング・ADV7513初期化・LPDDR2構成は
v1と同一（詳細は `README-v1.md`）。

## 方式

- 面は3面、LPDDR2上2MiBストライド:
  FB0 `0x1000_0000` / FB1 `0x1020_0000` / FB2 `0x1040_0000`
  （1280×720 RGB565、stride 2560byte）。面番号は `base[22:21]`。
- 状態遷移（SW管理）: `FREE → WRITING → READY → DISPLAYING → FREE`
  - 表示VSYNC割り込み（IRQ2）: HWがフレーム境界（垂直ブランキング開始）
    で読み出しシャドウをラッチした直後に発生。ハンドラは
    `ACTIVE_BASE` と状態を照合し、旧表示面をFREE化、最古のREADY面を
    読み出しシャドウへキュー（次のフレーム境界でラッチ）、FREE面を
    書き込み用に割り当てる。
  - 描画完了割り込み（IRQ3）: メインループが描画後に `DRAW_DONE` へ
    面番号を書くと発生。ハンドラがREADY化、表示キュー投入、
    次のFREE面割り当てを行う。
  - メインループは割り当てられたWRITING面だけを描画し、
    `DRAW_BEGIN`/`DRAW_DONE` でHWへ書き込み面を通知する。
    描画中の面・表示中の面へは決して書かない／読まない。
- HWシャドウ: 読み出しシャドウ（`RD_SHADOW`）はSWがいつ書いても
  フレーム境界でのみ `ACTIVE_BASE` とフェッチエンジンへラッチされる。
- フォールバック:
  - READYが無いVSYNCではシャドウが表示面を指したまま＝フレーム繰り返し。
  - 描画後にFREEが無ければ書き込み側が次VSYNCまで待つ（上書きしない）。
- 競合検出: HWが「書き込み面＝表示面」になった回数を数える
  （フレーム境界での照合＋`DRAW_BEGIN`時の照合）。正常時は0。

## CSRマップ（fb_reader、ベース 0x0004_4000、バイトオフセット）

| オフセット | 名前 | 内容 |
|---|---|---|
| 0 | CTRL | [0]=enable [1]=hw_fb_base使用（旧方式、v2では0） |
| 4 | RD_SHADOW | 読み出しシャドウ面アドレス（境界ラッチ） |
| 8 | FRAME_CNT | 表示フレーム数 |
| 12 | UNDERFLOW | アンダーフロー画素数 |
| 16 | STRIDE | ラインストライド（byte） |
| 20 | ACTIVE_BASE | 現在表示中の面アドレス |
| 24 | IRQ_STATUS | [0]=vsync [1]=draw_done（1書きでクリア） |
| 28 | IRQ_ENABLE | [0]=vsync [1]=draw_done |
| 32 | CONFLICT_CNT | 競合回数（書き込みでクリア） |
| 36 | SWAP_CNT | 面切替回数（書き込みでクリア） |
| 40 | REPEAT_CNT | フレーム繰り返し回数（書き込みでクリア） |
| 44 | WR_STATUS | [0]=wr_valid [2:1]=wr_idx [3]=draw_valid [5:4]=draw_idx [6]=ext_wr_valid [9:7]=ext_wr_onehot [11:10]=draw_done_idx |
| 48 | DRAW_BEGIN | 書き込み面番号を書く |
| 52 | DRAW_DONE | 完了面番号を書く（IRQ3発生） |
| 56 | VSYNC_IRQ_CNT | VSYNC割り込み発生回数（HW） |
| 60 | DRAW_IRQ_CNT | 描画完了割り込み発生回数（HW） |
| 64 | RD_STATUS | [3:2]=active_idx [5:4]=shadow_idx [6]=active_valid [7]=shadow_pending |
| 68 | SHADOW_WRITE_CNT | シャドウ書き込み回数 |

割り込み番号（`create_qsys.tcl`）: JTAG UART=0、ADV7513 I2C=1、
fb VSYNC=2、fb描画完了=3。SWは `alt_ic_isr_register` で登録。

アドレス配置の他はv1同一（オンチップRAM 0x0、JTAG UART 0x40000、
LED 0x41000、ADV7513 I2C 0x42000、status 0x43000、LPDDR2 0x10000000）。

## ビルド・実行（GUI不使用、並列2）

```bash
./build_hw.sh   # qsys生成 → Quartusコンパイル → hdmi_test.sof
./build_sw.sh   # BSP + アプリ → software/app/build/hdmi_test.elf
./run.sh        # JTAG書き込み + ELF実行、JTAG UARTをuart.logへ（RUN_SECSで秒数変更可、既定90）
./capture_webcam.sh out1.jpg out2.jpg  # webcam-view停止→撮影→再開
```

## v1との差分

- `fb_reader.sv`: 読み出しシャドウ＋境界ラッチの明示化（フェッチは
  元々境界ラッチだった）、`ACTIVE_BASE`、VSYNC/描画完了IRQ、
  競合・切替・繰り返しカウンタ、書き込み面報告入力（one-hot＋valid、
  本プロジェクトでは未接続で `DRAW_BEGIN` 経路を使用）、
  制御アドレス5bit化。
- `fb_reader_hw.tcl` / `create_qsys.tcl` / `top.sv`: IRQ2系統と
  conduit追加。
- `software/main.c`: トリプルバッファ管理（割り込みハンドラ）、
  3面へパターン描画、面ごとのボックス消去（グラデーション復元）、
  統計出力。ボックス移動周期はv1と同じ約100ms。

## 実機検証結果（2026-12-28）

- コンパイル: LE 15,087/49,760（30%）、メモリビット66%、PLL 2/4、
  セットアップ最悪スラック +0.388ns（v1と同等）。
  ※fb_readerの2つのIRQに `associatedAddressablePoint` を付けると
  BSP生成が「1スレーブにIRQは1つまで」で失敗するため、IRQ定義では
  アドレス指定を外している（IRQ番号はcreate_qsys.tclで固定、SWは
  番号を直接指定）。
- 実機（uart_v2_good.log、約45秒観測）: LPDDR2 memtest PASS、
  ADV7513全ACK、競合カウンタ=0、マネージャエラー=0。
  統計例: fb frames=2757、swap=219、repeat=1461、
  vsync_isr=1681、draw_isr=220（描画完了ごとに面切替1回、
  残りはフレーム繰り返し。ボックス更新周期約128ms）。
  アンダーフローは有効化直後の1フレーム未満（739,840画素）で
  定常状態では増加なし（+0）。
- Webカメラ3回キャプチャ（capture_v2_1.jpg〜3.jpg）: カラーバー・
  グラデーション正常、白ボックスは1個のみで位置が移動し、
  ゴースト／シアーなし。
- ちらつき自体の最終判定はモニタ直接目視が必要（Webカメラでは
  判定不可）。構成上は描画中の面を表示しないため、v1の
  「描画と走査の交差」は発生しない。
- 既知の不安定さ: JTAG UART出力が空／起動途中で止まる実行が
  時々ある（v1でも知られた現象）。その場合はrun.sh再実行。

## 白ボックス停止の原因と修正（2026-12-28）

ユーザー目視で「テストパターンは綺麗（ちらつきなし）だが白ボックスが
移動せず、LEDも止まっていた」と報告があった。

原因はバッファ管理のデッドロックではなく、JTAG UARTのブロッキング
printfだった。run.shのjuart-terminalがタイムアウトで終了すると、
ホスト側で読む者がいなくなりTX FIFOが満杯になって、統計出力の
printf()がメインループを永久にブロックする。fb_readerの走査は
継続するため最後の面が綺麗に表示され続けるが、描画・面切替・LED
更新は止まる。juart-terminalを再接続するとブロックが解けて
描画が再開することを実機で確認した（再現条件は「端末終了後」で
決定的。起動直後や割り込み競合ではない）。

修正: software/main.cの全printfを非ブロッキングなlog_printf()に
置換。JTAG UART制御レジスタのWSPACEを見て、FIFOが満杯のまま
一定回数（500000スピン）経過したらメッセージの残りを捨てて戻る。
端末接続時は通常通りログが出て、未接続時も描画が継続する。

検証（修正後）:
- RUN_SECS=40で実行し端末終了後6秒間隔で2回キャプチャ:
  白ボックス位置が変化（capture_fix_a.jpg / capture_fix_b.jpg）。
- RUN_SECS=120で再実行: 端末接続中swap=779→780付近まで増加、
  conflict=0、err=0、アンダーフロー定常増加なし。端末終了後に
  キャプチャ2回（capture_fix_final_a.jpg / capture_fix_final_b.jpg）で
  ボックス移動を確認。その後juart-terminalを再接続すると
  draw_done=1040→1100と、端末不在期間も描画・面切替が継続して
  いたことがカウンタでも確認できた。
- 最終状態はhdmi-test-v2表示中（ボックス移動継続）、
  webcam-viewはactive。

## 白ボックスの周期的固まりの原因と修正（2026-12-28）

ユーザー目視で「カラーバー1本分（約160画素）移動するごとに
2〜3フレーム固まる」と報告があった。意図した挙動ではない。

原因は2つ重なっていた。

1. 統計出力の周期と一致するログスピン: 旧版は8画素/描画・
   20描画ごとに print_stats() を呼んでいた（20×8=160画素=
   カラーバー1本分）。log_printf() のスピン上限が
   「1文字あたり500000回」だったため、端末未接続時は
   1回の呼び出しで約50万回のCSR読み出しを空転してから
   メッセージを捨てていた。print_stats() は2回呼ぶため、
   20描画ごとに描画が数フレーム分止まっていた。
2. 描画更新レート自体が低かった: 100msのペーシング遅延＋
   差分描画で約136ms周期（約7.4回/秒、8画素ずつ移動）。
   表示60fpsに対してフレーム繰り返しが多く、動きが
   階段状だった。

修正（software/main.c）:

- log_printf() のスピン上限を「メッセージ全体で2000回」の
  共有予算に変更。最悪でも表示1フレーム未満で戻る。
  統計出力は300描画ごと（約5秒ごと）に変更。
  ※代償として、端末接続時でも長い統計行は途中で
  切り捨てられることがある（先頭の frames/conflict/swap は
  読める）。表示・描画には影響しない。
- 100msペーシング遅延を削除し、トリプルバッファ管理の
  面割当て（定常では表示VSYNCごとに1面）で自然に
  VSYNCペースの描画にした。移動量は1画素/描画
  （約60画素/秒で、従来の約59画素/秒と同等）。
- erase_box() が画素ごとにグラデーションを除算・乗算で
  再計算していたため差分描画が1フレーム周期を超え、
  更新が2フレームに1回（30回/秒）に量子化されていた。
  グラデーションテーブル参照に変更した。

検証（修正後）:

- 統計300描画区間で frames +300 / swap +300 を継続確認
  （描画・面切替とも表示フレームごとに1回、約60回/秒。
  修正前は frames +約163 / swap +20 で約7.4回/秒、
  ペーシング削除のみの中間版は frames +約600 / swap +300
  で30回/秒だった）。
- conflict=0、err相当の異常なし、アンダーフローは
  起動時分のみで定常増加なし。
- Webカメラキャプチャ（capture_smooth_1.jpg〜3.jpg）で
  白ボックス1個・ゴースト/シアーなし・位置移動を確認。
- 端末（juart-terminal）終了後も移動継続を確認
  （capture_smooth_final_a.jpg / capture_smooth_final_b.jpg）。
- 最終状態はhdmi-test-v2表示中、webcam-viewはactive。
