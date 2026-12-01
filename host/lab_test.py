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


def cmd_record(args):
    from scipy.io import wavfile
    rec = record_only(args, args.seconds)
    wavfile.write(args.out if args.out.endswith(".wav") else args.out + ".wav", FS, rec)
    peak = 20 * np.log10(np.maximum(np.abs(rec).max(axis=0), 1e-12))
    print(f"saved, peak L {peak[0]:.1f} dBFS, R {peak[1]:.1f} dBFS")


# --------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["devices", "null", "latency", "tf", "record"])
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
    p.add_argument("--ir-ms", type=float, default=50.0, help="impulse response length to plot")
    p.add_argument("--out", default="tf")
    args = p.parse_args()

    if sd is None:
        sys.exit("sounddevice / PortAudio not available: pip install sounddevice")
    {"devices": cmd_devices, "null": cmd_null, "latency": cmd_latency,
     "tf": cmd_tf, "record": cmd_record}[args.command](args)


if __name__ == "__main__":
    main()
