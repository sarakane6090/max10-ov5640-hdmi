# rtl/memory

Avalon-MM burst writer/reader and FIFOs live inside `rtl/capture/cam_capture.sv` (async FIFO + ping-pong burst writer sections) and `rtl/display/fb_reader.sv` (FIFO RAM + fetch engine sections). They were not extracted into separate modules in the final-version refactor to avoid changing verified timing/CDC behavior; section banners in each file mark the boundaries.
