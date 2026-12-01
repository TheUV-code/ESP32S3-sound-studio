# ESP32-S3 Audio Lab — Phase 3

A USB audio test bench. Windows sees a 2-in/2-out USB sound card
("ESP32-S3 Audio Lab"). Whatever Windows plays into its **speaker** goes
through a routable DSP graph on the ESP32-S3 and comes back as its
**microphone**, alongside built-in test generators.

Phase 1 = the plumbing: bit-exact loopback, routing matrix, generators,
meters, CPU profiler, serial console, and a Python measurement script.
Phase 2 = the effect framework: every strip runs a chain of up to 8 effect
modules with bypass, smoothed parameters and per-slot CPU readout; whole
setups are saved as scenes in flash.
Phase 3 = dynamics and steep filters: `comp`, `limit`, `gate` (with live
gain-reduction readout) and `filter` (Butterworth / Linkwitz-Riley up to
48 dB/oct, for crossovers), plus `lab_test.py dyn` to measure them.

Target board: **ESP32-S3-DevKitC-1 v1.1, N32R8V** (WROOM-2, 32 MB octal flash,
8 MB octal PSRAM, 1.8 V SPI).

---

## 1. Hardware notes for N32R8V

* Plug in **both** USB ports:
  * **UART** port → flashing + serial console (`lab>` prompt, 115200 baud)
  * **USB** port → the USB audio device
* GPIO35/36/37 are used by the octal flash/PSRAM — don't use them.
* GPIO47/48 run at 1.8 V on this module — avoid them for 3.3 V parts.
  The RGB LED on v1.1 is GPIO38.
* Keep PSRAM at 80 MHz (the 120 MHz option is experimental and temperature-sensitive).

`sdkconfig.defaults` already sets octal flash/PSRAM, 240 MHz, `-O2`,
1 kHz FreeRTOS tick (required, see comments), and console on UART0.

## 2. Build & flash

ESP-IDF v5.3 or newer (verified to build cleanly on **v5.5.6**).

```
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor        # COMx = the UART port
```

Dependencies are fetched by the component manager on first build:
`espressif/usb_device_uac ~1.3.2`, `espressif/tinyusb ^0.19.0~3`,
`espressif/esp-dsp ^1.8.0`.

To try 24-bit: `idf.py menuconfig` → USB Device UAC → bit resolution →
"24-bit (in 32-bit slot)". The firmware handles 16, 24-packed, 24-in-32 and 32.

## 3. Windows setup (once)

Sound control panel (`mmsys.cpl`):

* Playback **and** Recording → ESP32-S3 Audio Lab → Properties
  * Advanced: 2 channel, 16 bit, 48000 Hz; allow exclusive mode ✔
  * Enhancements / Audio enhancements: **off**
* Don't make it the default device (system sounds would land in your measurements).
* The Windows volume slider is reported in `status` but **not applied**, so the path stays bit-exact.

## 4. Control panel (GUI)

```
pip install pyserial
python host/lab_gui.py                 # finds the CP210x (UART) port and connects
python host/lab_gui.py --port COM12
```

A desktop app (tkinter, no other dependencies) that drives the serial console
for you:

* **Routing**: preset buttons and the 2 x 8 output matrix (click a cell to
  connect at 0 dB / disconnect, wheel = ±1 dB, right-click = type a gain).
* **Generators** A and B: type, frequency / sweep range / impulse period, level.
* **Strips** s0..s3 (tabs): input mix, gain, delay, polarity, mute, and the
  effect chain: add effects, bypass, reorder, reset, remove, a slider or
  selector per parameter, plus CPU and live gain reduction per effect.
* **Scenes**: list, load, save, delete.
* **Levels** of every node and both outputs (RMS bar, peak line, peak hold, clip
  light), DSP load, stream state, clip and overflow counters.
* A log of every command sent, and a command line for anything else.

Sliders: drag; double-click = default; right-click = type a value (`2.5k`
works); mouse wheel = fine steps (Ctrl+wheel inside a panel that scrolls,
Shift = finer). A dragged slider sends only its latest value, so the console
never falls behind.

The app reads the board with `dump modules | state | live` (one line of JSON
each), so it needs the firmware from this commit or later. Effect controls are
generated from the module descriptions, so new modules appear without GUI
changes. If the board restarts, the app reloads its setup. Close the app
before using `lab_console.py` or `idf.py monitor` (one program per COM port).

## 5. Console cheat sheet

```
help                         all commands
status                       USB stream state, clock source, CPU load, error counters
meters / reset               peak & RMS of every node since 'reset'

preset passthru              micL<-spkL, micR<-spkR           (default, bit-exact)
preset abL                   micL<-spkL dry, micR<-s0 wet      (A/B test the left channel)
preset abR                   micL<-spkR dry, micR<-s1 wet
preset fx                    micL<-s0, micR<-s1
preset gens | genfx          on-board generators (genfx: micL dry genA, micR via s2)

route                        print both routing matrices
route in  s0 spkR -6         strip s0 additionally takes spkR at -6 dB
route out R s1 off           disconnect s1 from micR

strip                        print strips
strip s0 gain -6             gain in dB
strip s0 pol inv             polarity invert
strip s0 mute on
strip s0 delay 48            delay in samples (max 4800 = 100 ms)

gen A sine 1000 -20          1 kHz at -20 dBFS
gen A sweep 20 20000 5 1 -12 log sweep 5 s + 1 s gap, repeating
gen B pink -20 | white -20
gen A impulse 500 -6         impulse every 500 ms
gen A off

modules                      effect modules and their parameters
chain                        all effect chains (with CPU per slot)
chain s0 add eq type highpass freq 80        append a module, parameters optional
chain s0 add gain at 0 gain -6               insert at position 0
chain s0 1 freq 120 q 2                      set parameters (smoothed, several at once)
chain s0 1 off | on                          bypass (10 ms crossfade) / back in
chain s0 1 default                           parameters back to defaults
chain s0 move 1 0 | rm 1 | clear
chain s0 add comp threshold -24 ratio 4 attack 5 release 120
chain s0 add limit ceiling -1 lookahead 48     brickwall, 1 ms lookahead

scene                        list saved scenes
scene save mytest            save the whole setup (routing, strips, chains, gens)
scene load mytest
scene save boot              'boot' is loaded at power-up
scene del mytest

dump modules | state | live  one line of JSON (for host tools; 'live' = meters since the last 'dump live')
```

Graph:

```
spkL ─┐            ┌─ s0 ─┐
spkR ─┤  route in  ├─ s1 ─┤  route out   ┌─ micL
genA ─┤  (4 x 4)   ├─ s2 ─┤  (2 x 8, any ├─ micR
genB ─┘            └─ s3 ─┘  node)       ┘
strip = input mix → effect chain (≤ 8 modules) → delay → gain/polarity/mute
```

Gain changes are smoothed (~5 ms) so they don't click; at exactly 0 dB the path stays bit-exact.

### Effect chains

* **Bypass is free and bit-exact**: a fully bypassed module is not run at all. An
  empty chain, or one with everything bypassed, is the Phase 1 bit-exact path.
* **Parameters glide**: levels in dB move linearly, frequencies and Q
  geometrically (~5 ms time constant). Switch-type parameters (`eq type`,
  `gain invert`) change at once; `eq type` therefore clicks, `invert` doesn't
  (the gain module ramps every change across 1 ms).
* **Bypass, un-bypass and insert crossfade over 10 ms.** `rm`, `clear` and
  loading a scene are immediate.
* **Editing keeps state**: every module instance has an id, so inserting,
  removing or moving one module doesn't reset the others.
* **CPU**: `chain s0` shows each slot's cost (dynamics also show gain
  reduction: current and peak since `reset`). Cycles per 1 ms block, with pink
  noise keeping the dynamics busy (budget 240,000):

  | gain | eq | filter lr48 | gate | limit (lookahead 48) | comp peak | comp rms |
  |---|---|---|---|---|---|---|
  | 530 | 1,580 | 4,160 | 4,610 | 5,020 | 9,340 | 16,210 |

  One of each on a strip = 24.5 % of core 1. On a steady signal the dynamics
  modules get cheaper (comp ~3,900): the level and gain conversions are cached.

| Module | Parameters |
|---|---|
| `gain` | `gain` −80…+24 dB, `invert` off/on. 0 dB not inverted is bit-exact. |
| `eq` | `type` peak / lowshelf / highshelf / lowpass / highpass / bandpass / notch / allpass, `freq` 10 Hz…23 kHz, `q` 0.1…40, `gain` ±30 dB (peak and shelves). Trapezoidal SVF: same response as the RBJ cookbook biquads, accurate at low frequencies. Peak/shelf at 0 dB is bit-exact. |
| `filter` | `type` lowpass / highpass, `freq`, `slope` 6…48 dB/oct, `align` bw (Butterworth) / lr (Linkwitz-Riley, −6 dB at `freq`; odd orders round up). Same response as `scipy.signal.butter`. An lr lowpass and highpass at the same `freq` sum flat (LR24, LR48; invert one side for LR12 / LR36). |
| `comp` | `threshold` −80…0 dB, `ratio` 1…100, `knee` 0…30 dB, `attack` 0.05…500 ms, `release` 1…5000 ms, `makeup` −20…40 dB, `detect` peak / rms. Gain computed in dB (soft knee), smoothed on the gain. Times are 63 % of a step. Below threshold with no makeup: bit-exact. |
| `limit` | `ceiling` −40…0 dB, `release` 1…5000 ms, `lookahead` 0…96 samples. Brickwall: the output never exceeds the ceiling. Delays the signal by `lookahead` samples. Below the ceiling: bit-exact (delayed). |
| `gate` | `threshold` −100…0 dB, `ratio` 1…100 (2 = gentle expander, 100 = gate), `range` 0…100 dB, `attack` (opening), `hold` 0…2000 ms, `release` (closing). Starts closed. Open: bit-exact. |

Level detection (`comp` peak, `gate`): the peak over the last ~20 ms, so a
steady tone reads its true peak and the static curve is exact for anything
above ~50 Hz. The release therefore starts up to 20 ms after the level drops
(a 100 ms release reaches 63 % after ~120 ms). `comp` rms: 10 ms mean square;
a sine reads 3 dB below its peak.

### Scenes

Saved in the `nvs` partition (24 KB, about 10 scenes). A flash write stalls both
cores for tens of ms, so `scene save` / `scene del` refuse to run while USB audio
is streaming (stop playback and recording first, or add `force` and accept a
glitch). Loading only reads and is allowed any time. A scene saved by firmware
with a different parameter layout (`AE_PARAMS_VERSION`) is refused, not
misread.

### Adding a module

1. `main/modules/mod_<name>.c`: parameter table + `reset()` + `process()` in a
   `const ae_module_t` (see `mod_gain.c` for the smallest example).
2. Append an id to `ae_module_id_t` in `ae_module.h` (append only: ids are
   stored in scenes) and add it to the table in `modules.c`.
3. Add the source file to `main/CMakeLists.txt`.

State must fit in `AE_SLOT_STATE_BYTES` (2 KB); large buffers (delay lines,
reverbs) need an allocation hook, planned for Phase 4. Dynamics modules can
add a `readout()` that returns the block's gain reduction for the `chain`
listing; `modules/dyn_util.h` has the shared detector and fast dB math.

## 6. Measuring on Windows

```
pip install numpy scipy sounddevice matplotlib pyserial
python host/lab_test.py devices
python host/lab_console.py --port COMx "preset abL" status   # drive the board console from scripts
```

* `lab_test.py` uses **WDM-KS** by default. PortAudio's WASAPI *exclusive* mode
  corrupted the stream on real hardware (stale 1024-frame blocks in full duplex,
  20 ms dropouts with separate streams), and WASAPI *shared* mode is not transparent
  (capture effects high-pass the signal). WDM-KS is bit-exact. Use
  `--hostapi WASAPI` only if you know why.
* Windows lists the endpoints as **"usb uac"** (e.g. `Speakers (usb uac)`): the
  UAC component hardcodes its interface string, so `CONFIG_UAC_TUSB_PRODUCT` only
  changes the USB product name. `lab_test.py` looks for "Audio Lab" and then "usb uac".
* `lab_console.py` opens the UART with DTR/RTS released, so it does not reset the board.

| Test | Board | Command | Expect |
|---|---|---|---|
| Bit-exact loopback | `preset passthru` | `lab_test.py null` | `BIT-EXACT` on both channels |
| Round-trip latency | `preset passthru` | `lab_test.py latency` | a few ms + Windows buffering |
| Effect response (A/B) | `preset abL`, then change `strip s0 …` | `lab_test.py tf --ref micL --chan L --out s0` | flat 0 dB at defaults; −6 dB after `strip s0 gain -6`, 180° after `pol inv` |
| EQ response | `preset abL`, `chain s0 add eq gain 6 q 1` | `lab_test.py tf --ref micL --smooth 0 --level -24 --out eq` | +6 dB bell at 1 kHz; matches the RBJ formula within ~0.02 dB |
| Bypass is bit-exact | `preset fx`, chains bypassed or empty | `lab_test.py null` | `BIT-EXACT` |
| Dynamics static curve | `preset abL`, `chain s0 add comp` | `lab_test.py dyn --mode curve` | level in vs out per step (sine peak dBFS), gain change, true output peak |
| Attack / release | same | `lab_test.py dyn --mode burst --lo -40 --hi -10` | gain over time; 63 % / 90 % times after each step |
| Crossover sums flat | s0: `filter type lowpass slope 24 align lr`, s1: same `highpass`; `route in s1 spkR off`, `route in s1 spkL 0`, `route out R s1 0` | `lab_test.py tf --ref micL` | 0 dB ± 0.01 dB, allpass phase |

`dyn` times its steps with a broadband chirp it appends after the measurement
(a tone alone is ambiguous by whole periods), reports the module's latency
(e.g. a limiter's lookahead) and measures gain as a one-period RMS ratio,
so time resolution is ~1 period (1 ms at the default 1 kHz).
| Effect response, no PC playback | `gen A sweep 20 20000 5 1 -12`, `preset genfx` | `lab_test.py tf --ref micL --no-play --out s2` | same, driven by the on-board sweep |
| Plain capture | anything | `lab_test.py record --seconds 10 --out cap.wav` | |

`tf` writes `<out>.png` (magnitude, phase, impulse response) and `<out>.csv`.
The `--ref micL` mode divides processed by dry *from the same recording*, so
Windows buffering, timing and clock drift cancel out — use it for all effect
measurements. REW (Room EQ Wizard) works the same way with its dual-channel
"loopback as timing reference" mode.

## 7. How the clocking works (and why)

* While Windows streams to the speaker, the DSP task runs a 48-sample block each
  time 1 ms of speaker audio arrives — the whole chain is **locked to the USB host
  clock**, so input and output can't drift.
* When nothing is playing, a 1 ms timer paces the engine so the generators keep
  running.
* Processed blocks are written straight into TinyUSB's IN FIFO from the DSP task.
  The UAC component's own mic task would pull on the ESP's crystal clock instead,
  which drifts vs. the host clock and would force a dropped/repeated sample roughly
  every second. TinyUSB's IN flow control (47/48/49-frame packets around a
  half-full FIFO) absorbs the rate difference instead. `uac_input_cb` therefore
  only reports "mic stream open". This depends on usb_device_uac 1.3.x behaviour —
  hence the version pin.

Core 0: TinyUSB, UAC tasks, console. Core 1: DSP only.
`status` shows DSP load as % of core 1 per 1 ms block.

## 8. Roadmap

1. **Phase 1** — pass-through, routing, generators, meters, profiler. ✔ (verified on hardware)
2. **Phase 2** — strip framework: per-strip chain of up to 8 modules with bypass, smoothed
   parameters, scenes in NVS; first modules `gain` and `eq`. ✔ (verified on hardware)
3. **Phase 3** — compressor, brickwall limiter, gate/expander, Butterworth /
   Linkwitz-Riley filters up to 48 dB/oct, gain-reduction readout,
   `lab_test.py dyn`. ✔ (verified on hardware)
4. **Phase 4** — delays (fractional, ping-pong), chorus/flanger/phaser, Freeverb → 8-line FDN,
   short convolution (partitioned FFT) using PSRAM.
5. **Phase 5** — FFT analyzer streamed to the PC, spectral gate / noise reduction, vocoder.
6. Optional — I2S codec for real mics/speakers, Wi-Fi web UI.

Host tools: `lab_gui.py` control panel ✔.

## Files

```
main/main.c            startup
main/audio_engine.*    DSP task, routing, strips, meters, profiler, clocking
main/chain.*           effect chain runtime: smoothing, bypass crossfade, instance ids, CPU per slot
main/scenes.*          scenes in NVS
main/modules/          effect module API (ae_module.h), registry, gain, eq, filter, comp, limit, gate,
                       dyn_util.h (level detector, fast log2/exp2)
main/usb_audio_io.*    UAC callbacks, sample-format conversion, IN FIFO writer
main/generators.*      sine / log sweep / white / pink / impulse
main/console_cmds.*    serial console
host/lab_test.py       Windows measurement script
host/lab_console.py    send console commands over the UART port from scripts
host/lab_gui.py        control panel: buttons, sliders, meters over the console
```
