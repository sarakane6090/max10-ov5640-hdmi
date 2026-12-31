# rtl/memory

DMA（Avalon-MMバーストライタ/リーダとFIFO）を2026-12-31に
モジュール分離しました。境界は従来のセクション境界そのままで、
CDC構造・タイミング・破棄ビート会計・レジスタマップは不変です。

- `cam_async_fifo.sv` — PCLKドメインとシステムクロックドメイン間の
  非同期FIFO（65bit、グレイコードポインタ、overflow会計）。
- `cam_burst_writer.sv` — FIFOから64ワード単位で集めてLPDDR2へ
  ピンポンバースト書き込み。状態を持つv2書込みシャドウ／IRQ／
  競合管理レジスタもここに置き、`cam_csr` のデコード済み
  書き込みストローブで駆動します。
- `fb_fetch_engine.sv` — Avalon-MMバーストリーダ（32ビート×
  最大2本同時発行）＋同期FIFO RAM。フレーム境界の破棄ビート会計・
  `cancel_pending`・ウォッチドッグ（2026-12-30の起動依存
  underflow対策）を含みます。

検証: 各モジュールのシミュレーション（FIFO＋ライタは
waitrequestストール込みで200ワード＋マーカー、フェッチエンジンは
小フレーム128ビートの順序・会計確認）と、段階ごとの合成・実機確認
（stageD good550/bad0、underflow定常増分0、診断カウンタ0）。
