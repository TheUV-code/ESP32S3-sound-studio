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

## Status (Phases 1-3 verified on hardware, 2026-12-01)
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
- Phase 3 verified on hardware: comp / gate / limit outputs equal float32
  Python mirrors of the algorithms within 0.5-1.8 LSB (sample by sample,
  incl. knee, rms, hold, lookahead). comp static curve = formula within
  0.0013 dB; burst timings = mirror expectations within ~1 ms (e.g. attack 5 ms
  -> 63 % at 5.19 ms; limiter release 31.90 vs 31.96 ms). Limiter output never
  above ceiling. filter = scipy butter (median <= 0.004 dB; odd orders
  included); LR24 LP+HP sum flat within 0.010 dB. Dynamics below threshold
  and limiter below ceiling are BIT-EXACT. CPU with pink noise: comp 9.3k
  (rms 16.2k), limit 5.0k, gate 4.6k, filter lr48 4.2k cycles/block.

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
- Dynamics (modules/dyn_util.h): level = peak held over the last 20 blocks
  (instant attack; static curve exact above ~50 Hz; release starts up to
  20 ms late). log2/exp2 are polynomial approximations (newlib's cost
  hundreds of cycles); level dB and linear gain are cached and the gain
  smoother snaps within 1e-4 dB so steady states hit the cache. Module
  readout() returns the block's gain reduction -> chain listing (current and
  peak since `reset`). Limiter: required gain r = ceil/|x|, moving min over
  L = lookahead+1 (monotonic deque) then moving average over L, applied to
  input delayed L-1 -> provably <= ceiling; final clamp for rounding.
- filter: Butterworth sections Q = 1/(2cos(phi)), phi = (2k-1)pi/2N (even N)
  or k*pi/N (odd N, plus one-pole); LR = Butterworth(N/2) twice. Odd-order
  bug was caught offline against scipy butter - keep that check for changes.
- Slot state is 2 KB inline (limiter lookahead buffers); internal heap
  ~182 KB free with the four chains allocated.
- lab_test.py dyn: aligns with an appended chirp (tone correlation is
  ambiguous by whole periods) and measures gain as one-period RMS ratio
  (Hilbert envelopes leak across 30-40 dB steps and mis-time releases).
- GUI (host/lab_gui.py, tkinter): talks only through the text console. Reads
  `dump modules` (param descriptors -> controls are generated, nothing
  per-module in the GUI), `dump state` (after structural changes / Reload) and
  polls `dump live` every 150 ms (meters + GR since the previous poll: the
  engine keeps a second set of accumulators, ae_read_live(), separate from the
  'since reset' meters). Commands end with a bare LF and the reply ends at
  the "lab> " prompt (~36 ms for dump live). Jobs with a key are coalesced
  (slider drags send only the latest value). Keep dump output one line, JSON,
  append-only fields; when adding console features, mirror them in dump state
  if the GUI should show them. Detects board restarts (boot banner) and reloads.
- Scenes: NVS namespace "scenes", blob = header (magic, version, size) +
  ae_params_t. Save/delete refused while USB streams (flash write stalls both
  cores) unless 'force'. "boot" scene is loaded before USB starts.

## Next (Phase 4)
- Known rough edges: STEP params (eq type) and strip delay jump instantly and
  click; `rm`/`clear`/scene load are not crossfaded. Possible fix: duck the
  slot through dry (wet -> 0, apply, wet -> 1) on STEP changes.
- Phase 4: delays (fractional, ping-pong), chorus/flanger/phaser, reverb,
  short convolution - needs an allocation hook for PSRAM buffers, run on
  core 0 before the slot goes live. Then FFT-based effects.
- Dynamics gaps: strips are mono, so no stereo-linked compression (needs a
  sidechain / link between strips); no sidechain filter; multiband
  compression would need a strip-splitting graph (crossover outputs).
- GUI checked on hardware (scripted widget drags/clicks -> board state matches,
  scene save/load/del, wheel dispatch, EN reset recovery); the scripts are in a
  scratchpad, not in the repo.
- The Phase 2/3 hardware checks (eq vs RBJ, click test, counter test, dynamics
  mirrors, filter vs butter) live only in a scratchpad - worth moving into
  host/ as a regression suite.
- Base graph costs ~14k cycles/block (5.9 %) with nothing active; worth
  profiling (meters, 4 PSRAM delay lines always written, mix matrices).
- Keep `status` CPU-load numbers in view; budget is 240k cycles per block.
