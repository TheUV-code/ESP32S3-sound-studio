#!/usr/bin/env python3
"""
ESP32-S3 Audio Lab - Windows-side measurement helper.

    pip install numpy scipy sounddevice matplotlib

Commands
    devices                      list the lab's audio endpoints
    null                         bit-exact loopback check   (board: preset passthru)
    latency                      round-trip latency          (board: preset passthru)
    tf                           transfer function of an effect, magnitude + phase + impulse response
    record                       just record the mic endpoint to a WAV (e.g. on-board generators)

Transfer-function modes (tf --ref ...)
    micL     dual-channel: H = micR / micL. Board preset abL (or abR / genfx).
             micL carries the dry signal, micR the processed one, both recorded
             together, so timing and drift cancel out. This is the preferred mode.
    played   H = mic channel / the sweep this script played. Includes the
             Windows output path; useful for checking the plain loopback.

Add --no-play with --ref micL to measure using an on-board generator instead
(board: gen A sweep 20 20000 5 1 -12 ; preset genfx).
"""
import argparse
import sys
import time

import numpy as np

try:
    import sounddevice as sd
except (ImportError, OSError):  # allow --help / offline analysis without the package or PortAudio
    sd = None

FS = 48000
# Windows names the endpoints after the UAC control-interface string, which
# usb_device_uac 1.3.x hardcodes as "usb uac" (CONFIG_UAC_TUSB_PRODUCT only
# sets the USB product string). Try both.
DEVICE_HINTS = ("Audio Lab", "usb uac")
# WDM-KS, not WASAPI: PortAudio's WASAPI exclusive mode corrupted the stream on
# hardware (blocks 1024 frames stale in full duplex, 20 ms of silence every 40 ms
# with separate streams), while WDM-KS is bit-exact. Shared mode is not
# transparent (capture APOs high-pass the signal).
DEFAULT_HOSTAPI = "WDM-KS"


# --------------------------------------------------------------------------
# Device handling
# --------------------------------------------------------------------------
def find_devices(hint, hostapi_name):
    apis = sd.query_hostapis()
    api_idx = next((i for i, a in enumerate(apis) if hostapi_name.lower() in a["name"].lower()), None)
    if api_idx is None:
        sys.exit(f"host API '{hostapi_name}' not found; available: {[a['name'] for a in apis]}")
    for h in ([hint] if hint else DEVICE_HINTS):
        ins, outs = None, None
        for i, d in enumerate(sd.query_devices()):
            if d["hostapi"] != api_idx or h.lower() not in d["name"].lower():
                continue
            if d["max_input_channels"] >= 2 and ins is None:
                ins = i
            if d["max_output_channels"] >= 2 and outs is None:
                outs = i
        if ins is not None and outs is not None:
            return ins, outs
    sys.exit(f"could not find {hint or ' / '.join(DEVICE_HINTS)} input+output on {hostapi_name}. Run 'devices'.")


def stream_settings(args):
    if args.shared or "wasapi" not in args.hostapi.lower():
        return None
    return sd.WasapiSettings(exclusive=True)


def dtype_for(bits):
    return {16: "int16", 24: "int32", 32: "int32"}[bits]


def full_scale(bits):
    return {16: 32768.0, 24: 2147483648.0, 32: 2147483648.0}[bits]


def play_and_record(args, signal, extra_s=0.6):
    """Full-duplex play + record on the lab device. signal: (n, 2) array in dtype."""
    ins, outs = find_devices(args.device, args.hostapi)
    ws = stream_settings(args)
    pad = np.zeros((int(extra_s * FS), 2), dtype=signal.dtype)
    out = np.concatenate([pad, signal, pad])
    rec = sd.playrec(out, samplerate=FS, channels=2, dtype=signal.dtype,
                     device=(ins, outs), extra_settings=(ws, ws) if ws else None, blocking=True)
    return out, rec


def record_only(args, seconds):
    ins, _ = find_devices(args.device, args.hostapi)
    ws = stream_settings(args)
    rec = sd.rec(int(seconds * FS), samplerate=FS, channels=2, dtype="float32",
                 device=ins, extra_settings=ws, blocking=True)
    return rec


# --------------------------------------------------------------------------
# Signal helpers
# --------------------------------------------------------------------------
def log_sweep(f1, f2, seconds, level_db):
    n = int(seconds * FS)
    t = np.arange(n) / FS
    L = seconds / np.log(f2 / f1)
    x = np.sin(2 * np.pi * f1 * L * (np.exp(t / L) - 1.0))
    fade = int(0.01 * FS)                       # 10 ms fades against clicks
    w = np.ones(n)
    w[:fade] = np.hanning(2 * fade)[:fade]
    w[-fade:] = np.hanning(2 * fade)[fade:]
    return (10 ** (level_db / 20)) * x * w


def find_lag(ref, sig):
    """Lag (samples) of sig relative to ref, via FFT cross-correlation."""
    n = 1 << int(np.ceil(np.log2(len(ref) + len(sig))))
    c = np.fft.irfft(np.fft.rfft(sig, n) * np.conj(np.fft.rfft(ref, n)), n)
    lag = int(np.argmax(np.abs(c)))
    return lag - n if lag > n // 2 else lag


def frac_octave_smooth(f, mag, frac):
    if frac <= 0:
        return mag
    k = 2 ** (1 / (2 * frac))
    csum = np.concatenate([[0.0], np.cumsum(mag ** 2)])
    lo = np.searchsorted(f, f / k)
    hi = np.maximum(np.searchsorted(f, f * k), lo + 1)
    return np.sqrt((csum[hi] - csum[lo]) / (hi - lo))


def transfer_function(x, y, reg=1e-6):
    n = 1 << int(np.ceil(np.log2(len(x))))
    X, Y = np.fft.rfft(x, n), np.fft.rfft(y, n)
    pX = np.abs(X) ** 2
    H = Y * np.conj(X) / (pX + reg * pX.max())
    f = np.fft.rfftfreq(n, 1 / FS)
    return f, H


# --------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------
def cmd_devices(args):
    apis = sd.query_hostapis()
    hints = [args.device] if args.device else DEVICE_HINTS
    for i, d in enumerate(sd.query_devices()):
        mark = "  <== lab" if any(h.lower() in d["name"].lower() for h in hints) else ""
        print(f"[{i:2d}] {apis[d['hostapi']]['name']:<22} in {d['max_input_channels']} "
              f"out {d['max_output_channels']}  {d['name']}{mark}")


def cmd_null(args):
    """Independent random noise on L and R; the board must send it back unchanged."""
    rng = np.random.default_rng(1)
    dt = dtype_for(args.bits)
    fs_int = full_scale(args.bits)
    n = int(args.seconds * FS)
    # Half-scale noise, quantised to the device's real resolution.
    step = 1 if args.bits == 16 else 256
    lim = int(fs_int / 2) // step
    sig = (rng.integers(-lim, lim, size=(n, 2)) * step).astype(dt)

    out, rec = play_and_record(args, sig)
    rec = rec.astype(np.int64)
    ref = out.astype(np.int64)
    ok = True
    for c, name in enumerate("LR"):
        lag = find_lag(ref[:, c].astype(float), rec[:, c].astype(float))
        a = ref[:len(ref) - max(lag, 0), c]
        b = rec[max(lag, 0):max(lag, 0) + len(a), c]
        m = min(len(a), len(b))
        a, b = a[:m], b[:m]
        diff = b - a
        exact = np.count_nonzero(diff) == 0
        ok &= exact
        resid = np.sqrt(np.mean(diff.astype(float) ** 2)) / fs_int
        resid_db = 20 * np.log10(resid) if resid > 0 else -np.inf
        print(f"mic{name}: lag {lag} samples ({1000 * lag / FS:.2f} ms), "
              f"{'BIT-EXACT' if exact else 'NOT exact'}, max err {np.abs(diff).max()} LSB, "
              f"residual {resid_db:.1f} dBFS")
    if not ok:
        print("hints: board 'preset passthru', exclusive mode, Windows volume 100 %, "
              "enhancements off, both endpoints set to 48 kHz / same bit depth")


def cmd_latency(args):
    x = log_sweep(100, 10000, 0.5, -6)
    sig = np.stack([x, x], axis=1).astype("float32")
    out, rec = play_and_record(args, sig)
    for c, name in enumerate("LR"):
        lag = find_lag(out[:, c], rec[:, c])
        print(f"mic{name}: round trip {lag} samples = {1000 * lag / FS:.2f} ms "
              f"(Windows audio stack + USB + firmware)")


def cmd_tf(args):
    chans = {"L": [0], "R": [1], "both": [0, 1]}[args.chan]

    if args.ref == "micL" and args.no_play:
        print(f"recording {args.seconds + 1.5:.1f} s from the on-board generator ...")
        rec = record_only(args, args.seconds + 1.5).astype(float)
        pairs = [(rec[:, 0], rec[:, 1], "micR / micL")]
    else:
        x = log_sweep(args.f1, args.f2, args.seconds, args.level)
        sig = np.zeros((len(x), 2))
        for c in chans:
            sig[:, c] = x
        out, rec = play_and_record(args, sig.astype("float32"))
        rec = rec.astype(float)
        if args.ref == "micL":
            pairs = [(rec[:, 0], rec[:, 1], "micR / micL")]
        else:
            pairs = []
            for c in chans:
                lag = find_lag(out[:, c], rec[:, c])
                y = np.roll(rec[:, c], -lag)            # remove bulk delay -> clean phase
                pairs.append((out[:, c].astype(float), y, f"mic{'LR'[c]} / played (lag {lag} smp)"))

    results = []
    for xr, yr, label in pairs:
        f, H = transfer_function(xr, yr)
        band = (f >= args.f1) & (f <= min(args.f2, FS / 2 * 0.95))
        mag = frac_octave_smooth(f[band], np.abs(H[band]), args.smooth)
        mag_db = 20 * np.log10(np.maximum(mag, 1e-12))
        phase = np.degrees(np.unwrap(np.angle(H[band])))
        ir = np.fft.irfft(H)
        results.append((label, f[band], mag_db, phase, ir))
        print(f"{label}: gain at 1 kHz {np.interp(1000, f[band], mag_db):+.2f} dB, "
              f"range {mag_db.min():+.2f} .. {mag_db.max():+.2f} dB over {args.f1:g}-{args.f2:g} Hz")

    base = args.out
    for i, (label, f, mag_db, phase, ir) in enumerate(results):
        tag = f"{base}_{i}" if len(results) > 1 else base
        np.savetxt(f"{tag}.csv", np.column_stack([f, mag_db, phase]), delimiter=",",
                   header="freq_hz,mag_db,phase_deg", comments="")
        print(f"  -> {tag}.csv")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not installed - CSV only)")
        return
    fig, ax = plt.subplots(3, 1, figsize=(10, 10))
    for label, f, mag_db, phase, ir in results:
        ax[0].semilogx(f, mag_db, label=label)
        ax[1].semilogx(f, phase, label=label)
        t_ms = np.arange(len(ir)) / FS * 1000
        show = min(len(ir), int(FS * args.ir_ms / 1000))
        ax[2].plot(t_ms[:show], ir[:show], label=label)
    ax[0].set_ylabel("magnitude [dB]")
    ax[1].set_ylabel("phase [deg]")
    ax[2].set_ylabel("impulse response")
    ax[2].set_xlabel("time [ms]")
    for a in ax[:2]:
        a.set_xlim(args.f1, args.f2)
        a.set_xlabel("frequency [Hz]")
    for a in ax:
        a.grid(True, which="both", alpha=0.3)
        a.legend()
    fig.tight_layout()
    fig.savefig(f"{base}.png", dpi=120)
    print(f"  -> {base}.png")


def _plot(path, panels):
    """panels: list of (xlabel, ylabel, [(x, y, label), ...])"""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not installed - CSV only)")
        return
    fig, ax = plt.subplots(len(panels), 1, figsize=(10, 4 * len(panels)), squeeze=False)
    for a, (xl, yl, lines) in zip(ax[:, 0], panels):
        for x, y, label in lines:
            a.plot(x, y, label=label)
        a.set_xlabel(xl)
        a.set_ylabel(yl)
        a.grid(True, alpha=0.3)
        a.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    print(f"  -> {path}")


def _envelope_db(x, f0):
    """Sine amplitude from the RMS over one period (centred). Unlike a Hilbert
    envelope it doesn't leak a loud segment into a following quiet one (the
    Hilbert kernel decays only as 1/t), so gain steps of 30-40 dB time correctly.
    Time resolution ~ one period."""
    k = max(2, int(round(FS / f0)))
    ms = np.convolve(x * x, np.ones(k) / k, mode="same")
    return 10 * np.log10(np.maximum(2 * ms, 1e-18))


def cmd_dyn(args):
    """Dynamics, A/B like tf --ref micL: micL = dry, micR = processed (board: preset abL)."""
    f0, chans = args.freq, {"L": [0], "R": [1], "both": [0, 1]}[args.chan]

    if args.mode == "curve":
        levels = np.arange(args.lo, args.hi + 1e-9, args.step)
        n_step = int(args.dwell * FS)
        t = np.arange(n_step * len(levels)) / FS
        amp = np.repeat(10 ** (levels / 20), n_step)
        x = amp * np.sin(2 * np.pi * f0 * t)
    else:
        n_lo, n_hi, n_end = int(1.0 * FS), int(args.dwell * FS), int((args.dwell + 0.5) * FS)
        amp = np.concatenate([np.full(n_lo, 10 ** (args.lo / 20)), np.full(n_hi, 10 ** (args.hi / 20)),
                              np.full(n_end, 10 ** (args.lo / 20))])
        x = amp * np.sin(2 * np.pi * f0 * np.arange(len(amp)) / FS)

    # Timing marker after the measurement: a tone correlates with itself every
    # period, so alignment (recording lag, processing latency) uses a short
    # broadband chirp instead. It comes after all measurement windows.
    n_meas = len(x)
    gap = np.zeros(int(0.3 * FS))
    chirp = log_sweep(300, 8000, 0.03, args.hi)
    x = np.concatenate([x, gap, chirp, np.zeros(int(0.1 * FS))])
    sig = np.zeros((len(x), 2))
    for c in chans:
        sig[:, c] = x
    out, rec = play_and_record(args, sig.astype("float32"))
    rec = rec.astype(float)
    dry, wet = rec[:, 0], rec[:, 1]
    pad = int(0.6 * FS)                                           # play_and_record's leading silence
    marker = np.zeros(len(out))
    m0 = pad + n_meas + len(gap)
    marker[m0:m0 + len(chirp)] = chirp
    lag = find_lag(marker, dry)                                   # recording latency
    start = pad + lag
    win = slice(max(start + m0 - pad - int(0.02 * FS), 0), start + m0 - pad + len(chirp) + int(0.02 * FS))
    skew = find_lag(dry[win], wet[win])                           # processing latency (e.g. lookahead)
    if 0 < skew < int(0.01 * FS):
        wet = np.roll(wet, -skew)
    else:
        skew = 0

    if args.mode == "curve":
        rows = []
        for k, lv in enumerate(levels):
            a = start + k * n_step + int(0.5 * n_step)
            b = start + k * n_step + int(0.95 * n_step)
            rd, rw = np.sqrt(np.mean(dry[a:b] ** 2)), np.sqrt(np.mean(wet[a:b] ** 2))
            pk = np.max(np.abs(wet[a:b]))
            lin = 20 * np.log10(max(rd, 1e-12) * np.sqrt(2))      # sine peak level, dBFS
            lout = 20 * np.log10(max(rw, 1e-12) * np.sqrt(2))
            rows.append((lin, lout, lout - lin, 20 * np.log10(max(pk, 1e-12))))
        rows = np.array(rows)
        print(f"{'in dBFS':>8} {'out dBFS':>9} {'gain dB':>8} {'out peak':>9}   (sine peak levels, {f0:g} Hz)")
        for r in rows:
            print(f"{r[0]:8.2f} {r[1]:9.2f} {r[2]:+8.2f} {r[3]:9.2f}")
        print(f"max output sample over the whole run: {20 * np.log10(np.max(np.abs(wet[start:start + n_meas])) + 1e-12):.2f} dBFS"
              + (f"   (processing latency {skew} samples)" if skew else ""))
        np.savetxt(f"{args.out}.csv", rows, delimiter=",",
                   header="in_dbfs,out_dbfs,gain_db,out_peak_dbfs", comments="")
        print(f"  -> {args.out}.csv")
        _plot(f"{args.out}.png", [
            ("input level [dBFS]", "output level [dBFS]",
             [(rows[:, 0], rows[:, 1], "measured"), (rows[:, 0], rows[:, 0], "1:1")]),
            ("input level [dBFS]", "gain change [dB]", [(rows[:, 0], rows[:, 2], "measured")]),
        ])
        return

    # burst: gain(t) = wet / dry envelope
    g = _envelope_db(wet, f0) - _envelope_db(dry, f0)
    t_up, t_dn = start + n_lo, start + n_lo + n_hi

    def steady(a, b):
        return float(np.median(g[a:b]))

    g0 = steady(t_up - int(0.3 * FS), t_up - int(0.02 * FS))
    g1 = steady(t_dn - int(0.2 * n_hi), t_dn - int(0.01 * FS))
    g2 = steady(t_dn + n_end - int(0.3 * FS), t_dn + n_end - int(0.02 * FS))

    def crossing(t0, ga, gb, frac, limit):
        target = ga + frac * (gb - ga)
        seg = g[t0:t0 + limit]
        hit = np.nonzero((seg - target) * np.sign(gb - ga) >= 0)[0]
        return 1000.0 * hit[0] / FS if len(hit) else float("nan")

    lim_up, lim_dn = n_hi - int(0.01 * FS), n_end - int(0.02 * FS)
    print(f"steady gain: before {g0:+.2f} dB, during burst {g1:+.2f} dB, after {g2:+.2f} dB")
    for name, t0, ga, gb, lim in (("step up  ", t_up, g0, g1, lim_up), ("step down", t_dn, g1, g2, lim_dn)):
        if abs(gb - ga) < 0.5:
            print(f"{name}: gain changes by {gb - ga:+.2f} dB - nothing to time")
            continue
        print(f"{name}: gain {ga:+.2f} -> {gb:+.2f} dB, 63 % after {crossing(t0, ga, gb, 0.632, lim):.2f} ms, "
              f"90 % after {crossing(t0, ga, gb, 0.9, lim):.2f} ms")
    print(f"max output sample: {20 * np.log10(np.max(np.abs(wet[start:start + n_meas])) + 1e-12):.2f} dBFS"
          + (f"   (processing latency {skew} samples)" if skew else ""))
    win = int(args.ir_ms * FS / 1000)
    tt = (np.arange(-int(0.005 * FS), win) / FS) * 1000
    _plot(f"{args.out}.png", [
        ("time after step up [ms]", "gain [dB]", [(tt, g[t_up - int(0.005 * FS):t_up + win], "gain")]),
        ("time after step down [ms]", "gain [dB]", [(tt, g[t_dn - int(0.005 * FS):t_dn + win], "gain")]),
    ])
    np.savetxt(f"{args.out}.csv", np.column_stack([np.arange(len(g)) / FS - start / FS, g]),
               delimiter=",", header="time_s,gain_db", comments="")
    print(f"  -> {args.out}.csv")


def cmd_record(args):
    from scipy.io import wavfile
    rec = record_only(args, args.seconds)
    wavfile.write(args.out if args.out.endswith(".wav") else args.out + ".wav", FS, rec)
    peak = 20 * np.log10(np.maximum(np.abs(rec).max(axis=0), 1e-12))
    print(f"saved, peak L {peak[0]:.1f} dBFS, R {peak[1]:.1f} dBFS")


# --------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["devices", "null", "latency", "tf", "dyn", "record"])
    p.add_argument("--device", default=None,
                   help=f"substring of the device name (default: tries {' / '.join(DEVICE_HINTS)})")
    p.add_argument("--hostapi", default=DEFAULT_HOSTAPI,
                   help="WDM-KS (default, bit-exact), WASAPI (exclusive; glitches via PortAudio), MME, ...")
    p.add_argument("--shared", action="store_true", help="with --hostapi WASAPI: shared instead of exclusive")
    p.add_argument("--bits", type=int, default=16, choices=[16, 24, 32], help="null test sample format")
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--ref", choices=["micL", "played"], default="micL")
    p.add_argument("--chan", choices=["L", "R", "both"], default="L", help="which speaker channel(s) get the sweep")
    p.add_argument("--no-play", action="store_true", help="tf: use the on-board generator, only record")
    p.add_argument("--f1", type=float, default=20.0)
    p.add_argument("--f2", type=float, default=20000.0)
    p.add_argument("--level", type=float, default=-12.0, help="sweep level dBFS")
    p.add_argument("--smooth", type=float, default=24, help="1/N octave smoothing, 0 = off")
    p.add_argument("--ir-ms", type=float, default=50.0, help="tf: impulse response length to plot; "
                   "dyn burst: ms shown after each step")
    p.add_argument("--out", default=None, help="output file stem (default: the command name)")
    g = p.add_argument_group("dyn (board: preset abL, dynamics module in s0)")
    g.add_argument("--mode", choices=["curve", "burst"], default="curve",
                   help="curve: stepped tone, level in vs out; burst: low->high->low, attack/release times")
    g.add_argument("--freq", type=float, default=1000.0, help="tone frequency")
    g.add_argument("--lo", type=float, default=None, help="curve: first level (-60); burst: low level (-40) dBFS")
    g.add_argument("--hi", type=float, default=None, help="curve: last level (0); burst: high level (-10) dBFS")
    g.add_argument("--step", type=float, default=2.0, help="curve: level step dB")
    g.add_argument("--dwell", type=float, default=None,
                   help="curve: seconds per level (0.4); burst: seconds high and low again (1.0)")
    args = p.parse_args()
    if args.out is None:
        args.out = args.command if args.command != "dyn" else f"dyn_{args.mode}"
    curve = args.mode == "curve"
    if args.lo is None:
        args.lo = -60.0 if curve else -40.0
    if args.hi is None:
        args.hi = 0.0 if curve else -10.0
    if args.dwell is None:
        args.dwell = 0.4 if curve else 1.0
    if args.command == "dyn" and args.hi > 0:
        sys.exit("--hi above 0 dBFS would clip on the way in")

    if sd is None:
        sys.exit("sounddevice / PortAudio not available: pip install sounddevice")
    {"devices": cmd_devices, "null": cmd_null, "latency": cmd_latency,
     "tf": cmd_tf, "dyn": cmd_dyn, "record": cmd_record}[args.command](args)


if __name__ == "__main__":
    main()
