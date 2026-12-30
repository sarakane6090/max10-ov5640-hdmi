# rtl/control

CSR/IRQ logic lives in the control-register sections of `rtl/capture/cam_capture.sv` and `rtl/display/fb_reader.sv`; PWDN/RST power sequencing is in `rtl/top.sv`. Not extracted into separate modules in the final-version refactor to avoid changing verified behavior.
