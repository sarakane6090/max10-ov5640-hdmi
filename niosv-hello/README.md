# Nios V/m Hello World (EK-10M50F484)

MAX 10 (10M50DAF484C6GES) 上の Nios V/m 最小システム。
構成: Nios V/m (Avalon IF, debug有効) + オンチップメモリ128KB (0x0) +
JTAG UART (0x40000) + LED PIO 5bit (0x41000) + timer/dm agent。
クロック50MHz (PIN_J10)、LEDはmax10-blinkと同じピン (active-low)。

## 前提
- Quartus Prime Lite 25.1std (/opt/altera/25.1std)
- Nios Vライセンス: ~/fpga/license/niosv_license.dat
  (~/fpga/env.sh で SALT_LICENSE_FILE / LM_LICENSE_FILE を設定)

## ビルドと実行
```bash
./build_hw.sh    # qsys生成 -> HDL生成 -> Quartusフルコンパイル -> niosv_hello.sof
./build_sw.sh    # BSP + Hello World ELF (software/app/build/hello.elf)

source ~/fpga/env.sh
quartus_pgm -c "USB-BlasterII" -m JTAG -o "p;niosv_hello.sof"
juart-terminal --quit-after=20 &   # JTAG UART受信
# OpenOCD方式 (-o) を使う。既定のAshling経路はELFロード時にワード欠落を起こし
# 起動失敗の原因になる（トップREADME参照）。run.sh に自動リトライ込みで集約済み。
./run.sh
```

ソフトウェアは "Hello from Nios V/m on MAX 10!" の後、LEDに
カウント値 (active-low) を表示しながら count を出力し続ける。
