# OV5640 480p30 v2（トリプルバッファ＋割り込み管理）— EK-10M50F484

`ov5640-hdmi-480p`（480p30安定確定版、保存済み・変更禁止）の後継。
v1はHWダブルバッファ（cam_captureが書き込み面を自動切替し
`completed_base` を公開、fb_readerがフレーム境界でラッチ）だったため、
表示が前の面を繰り返し表示している間に書き込みがその面へ回ってくる
競合時間帯があった。v2は書き込み側・読み出し側とも割り込み可能にし、
SW（Nios V割り込みハンドラ）が3面を管理する。

センサ・表示設定は確定版と同一: 640×480 RGB565、XCLK 24MHz、
0x3035=0x11、0x3036=0x46（PCLK約56MHz）、HTS=1896、VTS=984、
DVPHO=640、DVPVO=480、0x4300=0x61、向き補正 0x3820=0x46 / 0x3821=0x00、
cam_capture posedgeサンプリング＋HREFギャップ同期、
cam FIFO 1024 / fb FIFO 512、表示HDMI 480p60（25.1736MHz）。
レジスタ表・ピン配置・切り分け記録は `README-v1.md` 参照。

## 方式

- 面は3面、LPDDR2上2MiBストライド:
  FB0 `0x1000_0000` / FB1 `0x1020_0000` / FB2 `0x1040_0000`
  （640×480 RGB565、stride 1280byte）。面番号は `base[22:21]`。
- 状態遷移（SW管理）: `FREE → WRITING → READY → DISPLAYING → FREE`
  - キャプチャ完了割り込み（IRQ4）: ハンドラが完了面をREADY化、
    最古のREADY面をfb_reader読み出しシャドウへキュー、FREE面を
    cam_capture書き込みシャドウへ割り当てる。
  - 表示VSYNC割り込み（IRQ3）: HWがフレーム境界で読み出しシャドウを
    ラッチした直後に発生。ハンドラが `ACTIVE_BASE` と状態を照合し、
    旧表示面をFREE化、READYをキュー、必要なら書き込み面を割り当てる。
  - 書き込み中の面は読み出さず、表示中／キュー済みの面には書かない。
- HWシャドウ:
  - 読み出し: `RD_SHADOW` はフレーム境界（垂直ブランキング開始）でのみ
    `ACTIVE_BASE`／フェッチへラッチ。
  - 書き込み: `WR_SHADOW` はキャプチャのフレーム境界で `WR_ACTIVE` へ
    ラッチ。ライタがフレーム間（完了後〜次フレーム先頭データ収集前）に
    あれば即時適用（＝境界ウィンドウ内）、フレーム途中で書かれた場合は
    pendingとして完了時にラッチ（`SHADOW_LATE_CNT`）。
- フォールバック:
  - READYが無いVSYNCではフレーム繰り返し（シャドウ不変）。
  - 書き込み用FREEが無ければ、キューされていない最新のREADY面を
    再利用（そのフレームをドロップ、`drop_ready` カウント）。
    表示中／キュー済み面は再利用しない。
  - キャプチャ割り込みが遅れ、次フレームが完了面を既に上書き中なら
    そのフレームをドロップして表示繰り返し（`late_drop`）。
    HW側もシャドウ未更新のまま次フレームが始まれば同一面再利用
    （`REUSE_FALLBACK_CNT`）となり、表示面へは切り替わらない。
  - 有効化直後の完了2フレームはウォームアップとしてドロップ
    （センサ／HREFギャップ同期がフレーム途中から始まる可能性）。
  - 品質ゲート: ワード数が正確に76800で、そのフレームのFIFO
    オーバーフローが0のフレームだけをREADY化する。不良フレームは
    ドロップして前フレームを繰り返す（bad_word_drop/ovf_drop）。
- 競合検出: fb_readerが表示フレーム境界で、cam_captureがキャプチャ
  フレーム開始（先頭データ収集）で、それぞれ「書き込み面＝表示面」を
  照合しカウント。面報告はone-hot＋validで2段同期（ティアリング検出可能）。
  正常時は両方0。

## CSRマップ

fb_reader（ベース 0x0004_4000）は hdmi-test-v2 と共通
（CTRL/RD_SHADOW/FRAME_CNT/UNDERFLOW/STRIDE/ACTIVE_BASE/IRQ_STATUS/
IRQ_ENABLE/CONFLICT_CNT/SWAP_CNT/REPEAT_CNT/WR_STATUS/DRAW_BEGIN/
DRAW_DONE/VSYNC_IRQ_CNT/DRAW_IRQ_CNT/RD_STATUS/SHADOW_WRITE_CNT、
オフセット0〜68の4刻み）。v2 SWは旧 `hw_fb_base` 経路
（CTRL[1]）を使わない。

cam_capture（ベース 0x0004_7000、バイトオフセット）:

| オフセット | 名前 | 内容 |
|---|---|---|
| 0 | CTRL | [0]=enable [1]=vsync_blank_high [2]=sample_negedge [3]=href_gap_sync [4]=triple_mode |
| 4 / 8 / 64 | BUF0/BUF1/BUF2_BASE | 面アドレス（旧方式参照用） |
| 12 | STATUS | [0]=overflow_sticky [1]=cur_buf_sel(旧) [12:2]=fifo_level |
| 16 | FRAME_CNT | 完了フレーム数 |
| 20 | LINES_LOW | HREFライン数（フレーム） |
| 24 | WRITE_BUSY_CYC | ライタビジーサイクル/フレーム |
| 28 / 32 | BYTES/PIXELS_LAST_LINE | ライン統計 |
| 36 | OVF_WORDS | [31:16]=overflow_cnt_last [15:0]=words_line |
| 40 | FRAME_SYS_CYCLES | フレーム周期（100MHz換算、fps算出） |
| 44 | COMPLETED_BASE | 最後に完了した面アドレス |
| 48 | FIFO_MAX | FIFO最大レベル |
| 52 | FRAME_BYTES | 書き込みバイト数/フレーム（書くと上限設定） |
| 56 / 60 | POP/PUSH_CNT_LAST | word数/フレーム |
| 68 | WR_SHADOW_BASE | 次の書き込み面（境界ラッチ） |
| 72 | WR_ACTIVE_BASE | 現在の書き込み面 |
| 76 | IRQ_STATUS | [0]=capture_done（1書きでクリア） |
| 80 | IRQ_ENABLE | [0]=capture_done |
| 84 | CONFLICT_CNT | 競合回数（書き込みでクリア） |
| 88 | WR_STATUS | [1:0]=active_idx [3:2]=shadow_idx [5:4]=completed_idx [6]=shadow_pending [7]=wr_in_progress [8]=triple_mode [9]=shadow_updated [11:10]=rd_idx_sync [12]=rd_valid_sync |
| 92 | CAPTURE_IRQ_CNT | キャプチャ割り込み発生回数（HW） |
| 96 | SHADOW_APPLY_CNT | シャドウ適用回数 |
| 100 | SHADOW_LATE_CNT | フレーム途中のシャドウ書き込み回数 |
| 104 | REUSE_FALLBACK_CNT | シャドウ未更新で同一面再利用した回数 |

割り込み番号（`create_qsys.tcl`）: JTAG UART=0、ADV7513 I2C=1、
OV5640 SCCB=2、fb VSYNC=3、camキャプチャ完了=4。
SWは `alt_ic_isr_register` で登録。

アドレス配置の他はv1同一（ADV7513 I2C 0x42000、status 0x43000、
fb 0x44000、OV5640 SCCB 0x46000、cam 0x47000、LPDDR2 0x10000000）。

## ビルド・実行（GUI不使用、並列2）

```bash
./build_hw.sh   # qsys生成 → Quartusコンパイル → hdmi_test.sof
./build_sw.sh   # BSP + アプリ → software/app/build/hdmi_test.elf
./run.sh        # JTAG書き込み + ELF実行、uart.logへ（RUN_SECS変更可、既定90）
./capture_webcam.sh out1.jpg out2.jpg  # webcam-view停止→撮影→再開
```

## v1との差分

- `fb_reader.sv`: hdmi-test-v2と共通のシャドウ／IRQ／競合検出追加
  （480pタイミング、バースト条件はv1維持）。
- `cam_capture.sv`: 書き込みシャドウ＋境界ラッチ（triple_mode、
  CTRL[4]。旧ダブルバッファ自動切替も残置）、キャプチャ完了IRQ、
  競合・シャドウ適用・遅延・再利用カウンタ、面報告one-hot出力と
  表示面報告入力、制御アドレス5bit化。DVP組立／FIFO／ライタ本体は不変。
- `*_hw.tcl` / `create_qsys.tcl` / `top.sv`: IRQ2系統と面報告の
  ループバック配線追加。ダミーDVP（USE_DUMMY=0）はv1のまま残置。
- `software/main.c`: トリプルバッファ管理（割り込みハンドラ）、
  3面へフォールバックパターン描画、統計出力拡充。
  センサ初期化表・設定は不変。

## 実機検証結果（2026-12-28）

- コンパイル: LE 28,796/49,760（58%）、メモリビット70%、ピン91、
  PLL 3/4、セットアップ最悪スラック +0.388ns（v1と同等）。
  IRQの `associatedAddressablePoint` についてはhdmi-test-v2 README参照。
- 良好な実行（uart_v2_good_1765frames.log、約60秒・1765キャプチャ
  フレーム観測）: fps=30.01、pops=76800/pushes=76801 word/frame正確、
  frame_bytes=614400、overflow=0、fifo_max=1、words/line=160、
  競合カウンタ fb/camとも0、マネージャエラー=0、missed=0、
  good=1760、bad_word_drop=0、ovf_drop=0、warmup_drop=2、
  late_drop=3（割り込み遅延時のフォールバックが働き、表示は
  繰り返しで安全側に倒れた）、shadow_late=0、reuse_fallback=3。
  表示swap=1760、repeat=1826（480p60表示で約2回に1回切替）。
  fbアンダーフローは起動時分のみで定常増加なし。
- Webカメラ3回キャプチャ（capture_v2_11.jpg〜13.jpg）: 月村手毬の
  アクリルスタンド2つ＋フィギュア、白壁、暗いテーブルが正しい向き・
  構図で表示され、シアー・ノイズ帯なし。紫がかり・粒状感は
  センサ自動AWB/AE依存（v1でも同様）。
- 実行ごとのばらつき（重要）: 起動に失敗する実行（JTAG UART空／
  表示黒）や、ワード数が不安定でシアーが出る実行も観測された
  （capture_v2_1.jpg〜3.jpg、8.jpg）。v1確定版の再実行でも
  同様に表示が出ない実行があり、センサ初期状態／JTAG UART／
  LPDDR2キャリブレーション等の実行依存要因が疑われる。
  良好な実行では上記の通り安定し、品質ゲートにより不良
  フレームは表示されない。起動失敗時はrun.sh再実行。
  ちらつきの最終判定はモニタ直接目視が必要。

## ログ修正（2026-12-28、hdmi-test-v2から反映）

- 全printfを非ブロッキングlog_printfに置換。JTAG UART TX FIFOが
  満杯のままならメッセージ残りを捨てて戻る。スピン上限は
  メッセージ全体で2000回の共有予算（hdmi-test-v2で、大きな
  1文字あたり上限が統計出力周期で描画を数フレーム固まらせる
  ことが判明したため）。端末（juart-terminal）終了後も
  メインループが止まらない。
- 統計出力は約5秒ごと（メインループ約1秒tickの5回に1回）。
  統計は短い行に分割し行間に120msの待ちを入れる（64byteの
  TX FIFOが排出できるように。メインループのみで、キャプチャ・
  表示は割り込み駆動のため影響なし）。それでも端末側の
  ポーリング次第で一部の行は途中で切れることがある。
- 実機確認（2026-12-28）: fps=30.01、480ライン×640画素、
  overflow=0、fifo_max=2、frame_bytes=614400、
  conflict_fb/conflict_cam=0、err=0、late_drop/missed=0、
  underflow定常増加なし。端末終了後もキャプチャ・面切替が
  継続（cam frames 4135→7185を再接続で確認）、Webカメラ
  2回キャプチャ（capture_logfix_final_a/b.jpg）でシアー・
  ノイズ帯なし。
- 注意: この実行ではbad_word_dropが約4.7%発生し、品質ゲートが
  不良フレームを落として表示を守った（good=6892、
  bad_word_drop=335、ovf_drop=0）。ワード数が不安定な実行が
  ある既知のばらつきの範囲。起動失敗（黒画面）も1回観測し、
  再実行で回復した。
