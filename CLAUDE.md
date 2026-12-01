# Project context for Claude Code

ESP32-S3 USB audio test bench. Windows plays into the device's UAC2 speaker
endpoint (2 ch), the ESP routes/processes it, and returns it on the mic
endpoint (2 ch). Goal: a dense set of DSP effects (EQ, dynamics, modulation,
reverb, spectral) whose effect on each channel can be measured from Windows.
See README.md for usage, console commands and the roadmap.

## Hardware
- ESP32-S3-DevKitC-1 v1.1, module ESP32-S3-WROOM-2-N32R8V
  (32 MB octal flash, 8 MB octal PSRAM, VDD_SPI 1.8 V).
- GPIO35/36/37 unusable (octal bus). GPIO47/48 are 1.8 V. RGB LED = GPIO38.
- Two USB ports: "UART" (CP2102, flashing + console on UART0) and "USB"
  (native OTG = the audio device). Both plugged into the Windows PC.

## Status (Phases 1 and 2 verified on hardware, 2026-12-01)
- Builds with zero warnings on ESP-IDF v5.3.5 (Phase 1 also on v5.5.6;
  Phase 2 not yet built there). 16-bit verified on hardware; 24-bit formats
  built in Phase 1 but are untested on hardware.
- Local toolchain: ESP-IDF v5.3.5 at C:\esp\v5.3.5\esp-idf, activate with
  C:\Espressif\tools\Microsoft.v5.3.5.PowerShell_profile.ps1. Board console =
  COM12 (CP2102). Host Python: project .venv (py 3.14, --system-site-packages).
- Hardware results: enumerates (VID 303A PID 8001), boots clean, PSRAM OK.
  `lab_test.py null` BIT-EXACT both channels over 20 s; `tf --ref micL` with
  `preset abL`: 0.00 dB, -6.00 dB after `gain -6`, -180 deg after `pol inv`.
  DSP load for the Phase 1 graph: ~5.7 % avg (13.8k / 240k cycles).
- Host side: use WDM-KS (lab_test.py default). PortAudio WASAPI exclusive
  corrupts the stream (host-side buffer bugs, proven with a sample-counter
  test that is clean on WDM-KS). WASAPI shared is not transparent (capture APOs).
  Windows names the endpoints "usb uac" (hardcoded in usb_device_uac).
- Known: a handful of IN FIFO overflows per stream open/close (`status`),
  audio during the stream stays bit-exact. Not yet investigated.
- tf analysis artifact: regularisation (reg=1e-6 of peak) reads ~-0.01 dB
  above 10 kHz and up to -0.2 dB in the last bins below f2; not the device.
- Phase 2 verified on hardware (2026-12-01): empty / fully bypassed chains
  and 32 active 0 dB eq bands are BIT-EXACT (`preset fx` + `null`). eq vs
  RBJ formula (9 modes, tf --smooth 0 --level -24): median 0.003 dB /
  0.007 deg, <= 0.017 dB wherever the response is within 6 dB of its top
  (larger only in deep stop bands = 16-bit measurement noise). Click test
  (2nd difference of a 1 kHz sine): gain changes, bypass/un-bypass, insert,
  freq glides clean; `eq type` switch and strip `delay` jumps click (STEP).
  eq band ~1,570 cycles/block; 32 bands = 27.6 % of core 1. Scenes: save,
  refuse-while-streaming, load, boot scene across reset all work (~1.4 KB each).

## Key design decisions
- Core 0: TinyUSB + UAC tasks + console. Core 1: DSP task only.
- 48-sample (1 ms) float32 blocks. Graph: 4 sources (spkL spkR genA genB)
  -> route_in 4x4 -> 4 strips (s0..s3) -> route_out 2x8 -> micL/micR.
- Clocking: DSP runs when speaker data arrives (host USB clock); a 1 ms
  esp_timer paces it when nothing plays. Processed blocks are written
  directly into TinyUSB's IN FIFO from the DSP task (usb_audio_io_sink);
  uac_input_cb returns 0 bytes and only signals "mic stream open". This
  avoids crystal-vs-host drift (sample slips). It depends on
  usb_device_uac 1.3.x internals -> pinned "~1.3.2". IN FIFO is configured
  overwritable, so always check tu_fifo_remaining() before writing.
- CONFIG_FREERTOS_HZ=1000 is required (UAC mic task uses pdMS_TO_TICKS(2)).
- Unity gain paths are bit-exact (gain ramps skip when cur == target == 1.0).
- Windows volume/mute requests are recorded but not applied.
- Params: console does read-modify-write of ae_params_t via
  ae_get_params/ae_set_params; DSP picks up a new version at block start.
  gen_trigger[] restarts a generator. Gains are smoothed per block.
  Console commands keep ae_params_t in a static (it's ~1.5 KB); REPL and DSP
  task stacks are 8 KB.
- Strip = input mix -> chain (chain.c) -> delay -> gain/pol/mute.
  Chain = up to 8 slots of modules (modules/ae_module.h). Each slot config has
  a unique instance id; chain_sync() on the DSP side matches runtime state by
  (id, type), so insert/remove/move keep the other modules' state.
  Framework smooths params per block (LINEAR / LOG one-pole 0.2, STEP
  immediate) and passes p_changed so modules recompute coefficients only
  while moving. Bypass = 10 ms dry/wet crossfade; fully bypassed slots are
  skipped (bit-exact, 0 cycles). Fresh/re-enabled slots reset() at target
  values and fade in from dry. Module state: AE_SLOT_STATE_BYTES (512) inline.
- Module ids (ae_module_id_t) are stored in scenes: append only.
  AE_PARAMS_VERSION must be bumped whenever ae_params_t layout changes;
  scenes with another version are refused (ESP_ERR_INVALID_VERSION).
  ae_sanitize_params() runs on every loaded scene.
- eq uses a trapezoidal SVF (Simper), not esp-dsp's DF2 biquad: identical to
  the RBJ cookbook responses (< 0.002 dB in float32, checked offline incl.
  20 Hz), accurate at low f, stable under modulation; peak/shelf at 0 dB is
  bit-exact (m1 = m2 = 0).
- Scenes: NVS namespace "scenes", blob = header (magic, version, size) +
  ae_params_t. Save/delete refused while USB streams (flash write stalls both
  cores) unless 'force'. "boot" scene is loaded before USB starts.

## Next (Phase 3)
- Known rough edges: STEP params (eq type) and strip delay jump instantly and
  click; `rm`/`clear`/scene load are not crossfaded. Possible fix: duck the
  slot through dry (wet -> 0, apply, wet -> 1) on STEP changes.
- Modules: multi-band / higher-order EQ, Linkwitz-Riley crossovers, gate,
  compressor/limiter, expander. Then delays/modulation/reverb (needs an
  allocation hook for PSRAM buffers, run on core 0 before the slot goes
  live), then FFT-based effects.
- Base graph costs ~14k cycles/block (5.9 %) with nothing active; worth
  profiling (meters, 4 PSRAM delay lines always written, mix matrices).
- Keep `status` CPU-load numbers in view; budget is 240k cycles per block.
