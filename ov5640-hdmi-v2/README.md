# OV5640 -> LPDDR2 -> HDMI 720p v2 (interrupt + triple buffer)

OV5640 DVP 1280x720 RGB565キャプチャ15fpsをLPDDR2トリプルバッファ経由で
HDMI 720p60表示する。ov5640-hdmi（ダブルバッファ版）に、
ov5640-hdmi-480p-v2で実績のある割り込み＋トリプルバッファ管理を適用した版。
センサ設定・色味は元の720p15版のまま（480p確定色構成は適用していない）。

## 構成

- ボード: EK-10M50F484 (10M50DAF484C6GES), Quartus Prime Lite 25.1std
- CPU: Nios V/m, on-chip RAM 128KB, JTAG UART
- LPDDR2: UniPHY, Avalon-MM 64bit, base 0x1000_0000
- フレームバッファ: 3面, 2MiB stride (FB0 0x1000_0000 / FB1 0x1020_0000 / FB2 0x1040_0000)
- 表示: 1280x720@59.93Hz, pixel clock 74.1667MHz (125MHz*89/150), ADV7513
- キャプチャ: OV5640 DVP RGB565 1280x720@15fps, 320ワード/ライン, 230400ワード/フレーム
- 割り込み: 表示VSYNC=IRQ3, キャプチャ完了=IRQ4
- SW状態管理: FREE -> WRITING -> READY -> DISPLAYING -> FREE
- シャドウレジスタはフレーム境界でのみラッチ（表示面がフレーム途中で変わらない）
- 品質ゲート: ワード数230400正確かつFIFO overflow=0のフレームのみREADY
- 競合カウンタ（書き込み面==表示面）で競合0を検証
- ログは非ブロッキング（JTAG UART未接続でも停止しない）

## ビルド・実行

    ./build_hw.sh   # qsys生成 -> Quartus compile -> hdmi_test.sof
    ./build_sw.sh   # Nios V BSP + app -> software/app/build/hdmi_test.elf
    RUN_SECS=120 ./run.sh   # JTAG書き込み + ELFダウンロード + UARTログ

## 注意

- fb_readerのmem_burstcountポートは7bit必要（BURST_BEATS=32）。
  5bitだと32が0に切り捨てられ、表示アンダーフローとキャプチャ
  FIFOオーバーフローが連鎖する（480p版はBURST=16で5bitで足りた）。
- 起動ごとのbadフレーム率ばらつきは480p版と同様にあり得る。
  品質ゲートが表示を保護する。

## 検証結果

2026-12-28 実機検証（良好実行、約4分観測）:
- キャプチャ 14.99fps、720ライン、320ワード/ライン、pops=230400正確
- FIFO overflow=0、fifo_max=1、frame_bytes=1843200
- good=3599 / bad_word_drop=9（約0.25%）、ovf_drop=0、mgr err=0
- 競合カウンタ conflict_fb=0 / conflict_cam=0
- 表示 swap=3683 / repeat=11786（15fpsキャプチャ→60fps表示のフレームリピート）
- underflowは起動直後の52480から定常増加なし（+0）
- Webカメラ3回: シアー・ノイズ帯・ちらつきなし（capture_v2_1..3.jpg）
- LE 58%、メモリ70%、PLL 3/4。memphy resyncのhold slack負は元版にもある既知事項
- 起動ばらつき: UART空の起動失敗が複数回あり、再実行で回復（480p版と同様）
- 移植時の注意: 720pはPCLKネガティブエッジサンプリング必須
  （CAM_CTRL bit2。480p版はポジティブエッジで、移植時に落とすと
  ワード欠落する）。fb_reader burstcountポート7bitも必須（上記）。
