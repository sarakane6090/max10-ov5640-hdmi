# OV5640 RAW8 720p60 判定実験 (MAX 10)

[ov5640-hdmi-raw8](../ov5640-hdmi-raw8/)（RAW8 720p30）の別構成実験。
完成版 v2（RGB565 720p15）と RAW8 720p30 は無変更。2026-12-30 実機判定。

## 結論

- **DVP サンプリング PCLK 67.2MHz: 合格。** 段階C（67.2MHz・長ブランキング
  HTS1892/VTS2368・15fps）で画素数 921,600・ライン 720 exact、good 137/bad 0
  （run2）、PCLK 実測 67.200MHz。56MHz安定〜84.8MHz失敗の中間は通る。
- **キャプチャ 720p60: 合格。** 段階D（HTS1520/VTS735）で fps 60.15、
  good 550/bad 0（10秒窓、run2・run3）、競合 0、overflow 0、定常約3分
  good 増加継続（bad_word_drop は起動/切替分のみ）。
- **表示込み 720p60: 当初不合格 → クロッククロッシング FIFO 化で合格**
  （2026-12-30 後段、下記「実効帯域向上」節）。初期構成では表示
  underflow が有効画素の約14%（AVL16 構成では全数）まで増えたが、
  主因は LPDDR2 本体ではなく Platform Designer のクロッククロッシング
  アダプタ既定 HANDSHAKE だった。FIFO 方式に変えると定常 underflow
  増分 +0 で 720p60 表示が成立した。
- 最終表示は 720p60 ライブで残した（段階D good550/bad0、定常
  underflow +0、bad_word_drop は起動/切替分の 3 のみ）。

## LPDDR2 帯域の見立て（221MB/s は厳しいか）

理論値: LPDDR2 x16・200MHz DDR = 400MT/s × 2B = **800MB/s**。
UniPHY Avalon 側も 64bit @ AFI 100MHz = 800MB/s で一致する。
「200MB/s」はメモリクロック 200MHz との混同と思われる。

需要: FB 1,843,200B/フレーム。書込 60fps 110.6 + 読出 60fps 110.6
= **221MB/s（理論の 28%）**。720p30 時は書込 55.3 + 読出 110.6
= 166MB/s で underflow 定常増加なし。

実効が理論に届かなかった理由（測定カウンタで特定、2026-12-30）:

- cam（100MHz ref）・fb（74.17MHz pixel）・UniPHY AFI（100MHz）は
  別クロックドメインで、Platform Designer のクロッククロッシング
  アダプタ既定は **HANDSHAKE**。これが Avalon 転送を直列化し、
  各マスタを約110〜160MB/s に制限していた。
- 測定カウンタ（cam regs 36-43 / fb regs 18-25、転送 beat 数・
  waitrequest サイクル・バースト数・FIFO 水位）での内訳:
  720p30 で cam wait 27%・busy 34%（beat 受付は約5サイクルに1回）、
  fb は req アサート中のほぼ全サイクル waitrequest。720p60 では
  cam wait 54%・busy 68%、fb は段階C 以降ほぼ完全飢餓
  （読出 0〜19MB/s、underflow 全画素級）まで崩れた。
- UniPHY 既定 `AVL_MAX_SIZE=4` の 4beat 細切れは副次的で、
  AVL16 化はむしろ悪化した（下表）。リフレッシュや行切替も主因ではない。

試した対策と結果:

| 構成 | キャプチャD | 表示 underflow | 備考 |
|---|---|---|---|
| 初期（AVL4, cam優先）run2 | good550/bad0 | 有効画素の約14% | Webカメラではライブ映像、マゼンタ不可視 |
| AVL16, cam優先 run3 | good550/bad0, fifo_max3, writer busy 68.6% | 有効画素全数/フレーム | 表示凍結。64はRAM配置不可でフィット失敗 |
| AVL16, fb優先 run4 | good389/bad161 (29%) | 有効画素全数/フレーム | 優先度入替では総量不足は解消しない |
| AVL16, fb優先, burst merge+interrupt run5 | good411/bad139 (25%) | 有効画素全数/フレーム | 改善なし |

## 実効帯域向上: クロッククロッシング FIFO 化（2026-12-30）

`create_qsys.tcl` に次を追加し、ベースライン（AVL4、cam優先1/fb優先2）
のまま単一変数で比較した:

    set_interconnect_requirement {$system} {qsys_mm.clockCrossingAdapter} {FIFO}

| 段階 | cam wait/busy | fb wait | fb 読出 | underflow |
|---|---|---|---|---|
| B 720p30 HANDSHAKE | 27% / 34% | 15% | 130MB/s表示値 | 定常+0 |
| B 720p30 FIFO | **3% / 9%** | **0%** | 130MB/s表示値 | 定常+0 |
| D 720p60 HANDSHAKE | 54% / 68% | 飢餓 | 0〜19MB/s | 全画素級 |
| D 720p60 FIFO | **6% / 19%** | **0%** | **117MB/s表示値** | **定常+0** |

（MB/s 表示値は測定窓の名目秒数で割った値で実需要より約1割大きい。
720p60 の実需要は書込110.6+読出110.6=221MB/s。）

- 段階D good550/bad0（切替後3秒の整定待ちを判定前に追加。
  bad フレームは切替直後に集中し定常では止まるため）、
  定常 bad_word_drop 増加なし、overflow 0、競合 0。
  Webカメラでもカラーバー全面表示・シアー/マゼンタなし。
- 起動ごとの bad 率ばらつきは残存（別起動で段階D bad 33〜42%、
  ただし定常では bad 増加停止・underflow +0）。単発で安定と断言しない。
- 代償: LE 62%→73%（FIFO アダプタ分）。メモリ 73% のまま。
  setup slack +1.352ns。hold は初期構成で -0.072ns（3パス）の
  観測あり、要注視。
- 完成版 ov5640-hdmi-raw8（720p30）への FIFO 化横展開は未実施。
  横展開すれば帯域余裕が増えるが、LE 増加と再検証が必要。
- 色設定は本実験版では校正前の WB 116/128/124 のまま
  （校正済み 123/128/121 は ov5640-hdmi-raw8 側）。

## 段階判定の実測（run2、初期構成＝720p30 と同一 SOF）

| 段階 | 設定 | fps実測 | PCLK | good/bad | 画素/ライン | fifo_max | 競合 |
|---|---|---|---|---|---|---|---|
| A | RAW8 720p15 | 14.99 | 21.0MHz | 59/9 (13.2%) | exact | 1 | 0 |
| B | RAW8 720p30 | 29.99 | 42.0MHz | 126/11 (8.0%) | exact | 1 | 0 |
| C | 67.2MHz HTS1892/VTS2368 | 14.99 | 67.200MHz | 137/0 | exact | 51 | 0 |
| C2 | 67.2MHz HTS1520/VTS1470 | 30.1 | 67.2MHz | 137/0 | exact | 72 | 0 |
| D | 67.2MHz HTS1520/VTS735 | 60.15 | 67.199MHz | 550/0 | exact | 73 | 0 |

- センサ設定: `0x3037=0x13, 0x3036=0x54, 0x3035=0x11, 0x3824=0x02`
  （ZYBO 実証値）。露光リードバック exp=0x001bc0（444ライン）、
  gain は段階が進むにつれ 0x2c→0x58。
- run1 では C（VTS2368）から直接 D（VTS735）へ跳ぶと frames=0 で
  止まり、fb_average の LPDDR2 読みで CPU が飢餓して停止した。
  C2（VTS1470）を挟むと D へ遷移できる。測定から FB メモリ読みを外した。
- 起動ごとの bad 率ばらつきは従来どおり大きい（段階A 0〜38%、
  段階C 0〜55%）。単発の bad 率で安定と断言しないこと。
  段階D の bad 0 は run2/run3 の2回確認。

## タイミング・資源

- SDC の cam_pclk 制約は既存の 14.0ns（71.4MHz）のまま。
  setup slack: 初期 SOF +1.366ns、AVL16 版 +1.679ns、
  優先度入替版 +1.361ns、burst merge 版 +2.014ns（いずれも Slow 85C）。
  67.2MHz（14.88ns）に対して余裕あり。再合成は帯域対策のためで、
  サンプリング判定自体は同一 SOF で実施した。
- 資源: LE 61%、メモリ 76%（AVL16 版。初期 73%）。
  AVL_MAX_SIZE=64 はメモリ 88% で RAM 配置不可。

## PWDN/RST

- 更新ピン配置（`~/fpga/sensors/ov5640/EK-10M50F484.tcl`）:
  PWDN=PIN_A5、RST=PIN_B5。ZYBO で使った接続モジュール。
- 旧 SOF では A5/B5 が未使用ピン（弱プルアップ入力）で、PWDN
  （アクティブ High）にとってはアサート側だったが、モジュール側
  プルダウンが勝って動作していた。
- 本実験の HW 版では top.sv で cam_pwdn=0 / cam_rst=1 を静的駆動する
  （CSR 制御・復帰シーケンスは未実装。720p60 判定を優先した）。

## ビルド・実行

    ./build_hw.sh   # qsys -> Quartus -> hdmi_test.sof
    ./build_sw.sh   # Nios V BSP + app
    RUN_SECS=240 ./run.sh   # 段階A/B/C/C2/D 自動判定 + 定常統計

段階D が合格条件（exact、good>=400、bad率<=20%、競合0、
underflow 増分<=921,600）を満たせば 60fps を維持し、
満たさなければ 720p30 へ自動復帰する。判定前に切替後3秒の
整定待ちを入れる。各段階で帯域カウンタ（bw cam/fb 行）も出力する。

## 注意

- 初期化表を含む `software/main.c` は GPL-2.0-or-later。その他は MIT。
- 被写体画像はリポジトリに入れていない。色判定は FB 統計優先、
  Web カメラは表示・幾何のみ。
