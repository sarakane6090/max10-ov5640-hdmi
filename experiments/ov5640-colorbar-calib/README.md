# OV5640 color-bar calibration display (2026-12-28)

User proposal: freeze OV5640 internal color bar (0x503d=0x80) in the
upper half, draw CPU reference bars (nominal RGB) in the lower half,
so ISP color reproduction can be judged without lighting/scene.

- Based on ov5640-hdmi-480p-v3-fbdump (adopted ISP config: esp CIP,
  manual AWB 1134/1024/1496, gamma lift2.5, SDE sat 28/06).
  HW .sof reused. v3-color / v2 unchanged.
- Tick 8: 0x503d=0x80. Tick 18: color stats. Tick 20: freeze
  capture+manager, compose lower half, dump FB (base64+CRC32),
  keep split screen frozen on monitor.
- Bar order: white yellow cyan green magenta red blue black.
  Sensor bar edges measured x=0,74,157,239,320,402,483,566,640;
  reference bars use same edges.
- Run: ./build_sw.sh && ./run_dump.sh ; decode: python3 decode_dump.py
  (startup failures with empty UART occur; retry).

Measured sensor bars (mean RGB, 2026-12-28, CRC match) vs nominal:
white 255,255,255 / 255,255,255; yellow 255,255,123 / 255,255,0;
cyan 50,164,213 / 0,255,255 (diagonal demosaic pattern, large sd);
green 90,254,65 / 0,255,0; magenta 164,3,182 / 255,0,255;
red 148,20,16 / 255,0,0; blue 0,8,131 / 0,0,255;
black 0,4,0 / 0,0,0. Values vary somewhat between boots
(magenta/red especially). Test pattern passes through AWB/CMX/
gamma/SDE, so this measures the whole ISP chain, not raw sensor.
PNG: colorbar_calib.png (local copy ~/workspace/fpga-dev-pc/tmp/).

## ISP stage isolation (2026-12-28 evening)

One stage at a time returned to plain state from adopted config,
AEC/AGC frozen, bars measured in Nios from displaying surface
(y30-210, bar inset 6px). Log: dump_isp_stages.log.
Order W Y C G M R B K; nominal 255,255,255 / 255,255,0 /
0,255,255 / 0,255,0 / 255,0,255 / 255,0,0 / 0,0,255 / 0,0,0.

- BASE (adopted): 255,255,255 255,255,123 45,158,213
  90,254,65 156,7,197 156,16,27 0,7,131 0,4,0.
  Cyan stripe (x-y)%7 class G range 114-213, hi(G>180)=372pm.
- AWB_AUTO (3406=0, gains 1501/1024/1571): bars unchanged.
- GAMMA_STD (Linux curve): bars unchanged.
- SDE_STD (5583=40,5584=10): 255,255,255 255,251,49
  41,252,230 24,255,0 230,0,255 194,0,24 0,0,213 0,4,0.
  Cyan stripe range 249-255 (gone). => Adopted SDE sat 28/06
  is the main cause of color compression/mixing AND stripe.
- CMX_OFF (5001=a1): bars unchanged (pattern bypasses CMX/AWB/
  gamma, or those stages precede pattern insertion).
- CIP_OFF (5000=a6): colors collapse (Y/C 182,64,197 etc),
  stripe gone; overflow drops during this stage. CIP required.
- LENC_OFF (5000=27): ~unchanged (M R 156->172).
- ALL_PLAIN (Linux init only, AWB auto; 5308 kept esp 0x25):
  255,255,255 255,255,49 41,255,230 24,255,0 230,0,255
  213,0,24 0,0,213 0,4,0. Stripe gone. PNG calib_allplain.png
  (CRC match), local ~/workspace/fpga-dev-pc/tmp/.

Implication: SDE saturation-down (28/06, asymmetric U/V) bought
midtone-magenta reduction at large color-fidelity cost. Revisit
adopted config: SDE std (40/10) or symmetric mild reduction,
re-check midtone magenta on real scene. AWB/gamma/CMX effects
cannot be judged from color bar (pattern insertion point).

## SDE candidates (2026-12-28 evening)
Adopted SDE changed 28/06 -> 30/18 after real-scene comparison
(see v3-color README). Calib: 30/18 cyan 74,255,222 stripe
255-255 (gone), magenta 197,0,229, green 57,255,32,
yellow 255,147,90. Standard 40/10 remains closest to nominal
but real-scene midtone magenta 26-29% vs 30/18 ~19%.
PNG: calib_sde_adopt.png (CRC match). Init tables updated.
