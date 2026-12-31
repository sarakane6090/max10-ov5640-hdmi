# rtl/control

CSR（レジスタマップのデコード・設定レジスタ・読み出しmux）を集約したモジュール群です。レジスタマップ（アドレス・ビット配置）は分解前と同一で、ソフトウェア側の変更はありません。

- `cam_csr.sv` — cam_captureのCSR（レジスタ0〜43）。設定レジスタ（CTRL、バッファベース、色設定など）を所有し、状態を持つ管理レジスタ（書き込みシャドウ、IRQ、競合カウンタ）はライタエンジン側（`rtl/memory/cam_burst_writer.sv`）に残して、デコード済み書き込みストローブ（`wr_shadow_write`等）で駆動します。
- `fb_csr.sv` — fb_readerのCSR（レジスタ0〜31）。設定レジスタ（CTRL、RD_SHADOW、STRIDE、IRQ_ENABLE、OSDなど）を所有し、フレーム境界の状態（active/shadowラッチ、IRQ pending、swap/repeat/競合カウンタ、DRAW宣言）はタイミング側（`rtl/display/fb_reader.sv`）とフェッチエンジン（`rtl/memory/fb_fetch_engine.sv`）に残して、デコード済み書き込みストローブで駆動します。

PWDN/RST電源投入シーケンスは `rtl/top.sv` にあります。
