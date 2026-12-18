#!/usr/bin/env python3
"""
fpga_plot.py  -  PC-side viewer for the MOSFET Curve Tracer / Bode Analyzer project.

This script only READS, SAVES, and PLOTS what the FPGA sends. It does no
measurement, fitting, or signal processing of its own. The only arithmetic it
does is unit conversion for display (uA -> mA, x1000 -> V/V, V/V -> dB).

UART protocol (115200 8N1, ASCII, one record per line):
    IV,<vgs_mV>,<id_uA>,<sat 0|1>
    FIT,<vt_mV>,<kn_uA_per_V2>
    BODE,<f_Hz>,<gain_x1000>,<phase_deg_x10>
    DONE
Any other line is treated as debug output and echoed to the terminal.

Usage
    Live from the board (needs:  pip install pyserial matplotlib):
        python fpga_plot.py --port COM5 --out team_b_run1
        python fpga_plot.py --port /dev/ttyUSB0 --out team_b_run1 --sweeps 2

    Re-plot a saved run without hardware:
        python fpga_plot.py --replay team_b_run1.log

    Overlay the team's locked predictions on the Bode plot:
        python fpga_plot.py --replay team_b_run1.log --predict Av=15,fL=200,fH=3000

Outputs (for --out NAME, or the replay file's name):
    NAME.log        every line received, exactly as sent (live mode only)
    NAME_iv.csv     vgs_V, id_mA, saturated
    NAME_bode.csv   f_Hz, gain_VV, gain_dB, phase_deg
    NAME_iv.png, NAME_bode.png
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path


# --------------------------------------------------------------------------- #
# Parsing
# --------------------------------------------------------------------------- #
class Run:
    """Everything received from the FPGA in one session."""

    def __init__(self):
        self.iv = []        # (vgs_V, id_mA, sat_bool)
        self.fit = None     # (vt_V, kn_mA_per_V2)
        self.bode = []      # (f_Hz, gain_VV, phase_deg)
        self.done_count = 0
        self.bad_lines = []  # (line_number, text, reason)


def parse_line(run, text, lineno):
    """Parse one received line into `run`. Returns a short label for echoing."""
    line = text.strip()
    if not line:
        return None
    fields = [f.strip() for f in line.split(",")]
    tag = fields[0].upper()

    def bad(reason):
        run.bad_lines.append((lineno, line, reason))
        return f"!! malformed ({reason})"

    def ints(n):
        if len(fields) != n + 1:
            raise ValueError(f"expected {n} values, got {len(fields) - 1}")
        return [int(f) for f in fields[1:]]  # integers only: the FPGA sends fixed point

    try:
        if tag == "IV":
            vgs_mV, id_uA, sat = ints(3)
            if sat not in (0, 1):
                return bad("sat flag must be 0 or 1")
            run.iv.append((vgs_mV / 1000.0, id_uA / 1000.0, bool(sat)))
            return "IV"
        if tag == "FIT":
            vt_mV, kn_uA = ints(2)
            run.fit = (vt_mV / 1000.0, kn_uA / 1000.0)
            return "FIT"
        if tag == "BODE":
            f_hz, gain_x1000, phase_x10 = ints(3)
            if f_hz <= 0:
                return bad("frequency must be positive")
            if gain_x1000 <= 0:
                return bad("gain must be positive (send magnitude; sign goes in phase)")
            run.bode.append((float(f_hz), gain_x1000 / 1000.0, phase_x10 / 10.0))
            return "BODE"
        if tag == "DONE":
            if len(fields) != 1:
                return bad("DONE takes no values")
            run.done_count += 1
            return "DONE"
    except ValueError as e:
        return bad(str(e))
    return "debug"


# --------------------------------------------------------------------------- #
# Input sources
# --------------------------------------------------------------------------- #
def read_live(port, baud, sweeps, log_path):
    try:
        import serial  # pyserial
    except ImportError:
        sys.exit("pyserial is not installed. Run:  pip install pyserial")

    run = Run()
    print(f"Listening on {port} at {baud} baud. Press a start button on the board.")
    print(f"Waiting for {sweeps} DONE line(s); Ctrl+C stops early.\n")
    lineno = 0
    with serial.Serial(port, baud, timeout=1) as ser, open(log_path, "w", newline="") as log:
        try:
            while run.done_count < sweeps:
                raw = ser.readline()
                if not raw:
                    continue
                text = raw.decode("ascii", errors="replace").rstrip("\r\n")
                lineno += 1
                log.write(text + "\n")
                log.flush()
                label = parse_line(run, text, lineno)
                if label:
                    print(f"{lineno:5d}  {text}" + (f"   {label}" if label.startswith("!!") else ""))
        except KeyboardInterrupt:
            print("\nStopped by user.")
    print(f"\nRaw log saved to {log_path}")
    return run


def read_replay(path):
    run = Run()
    with open(path, encoding="ascii", errors="replace") as f:
        for lineno, text in enumerate(f, start=1):
            parse_line(run, text, lineno)
    return run


# --------------------------------------------------------------------------- #
# Saving
# --------------------------------------------------------------------------- #
def save_csvs(run, stem):
    if run.iv:
        with open(f"{stem}_iv.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["vgs_V", "id_mA", "saturated"])
            for vgs, i_d, sat in run.iv:
                w.writerow([f"{vgs:.3f}", f"{i_d:.3f}", int(sat)])
            if run.fit:
                w.writerow([])
                w.writerow(["# FIT from FPGA", f"vt_V={run.fit[0]:.3f}", f"kn_mA_per_V2={run.fit[1]:.3f}"])
        print(f"Saved {stem}_iv.csv ({len(run.iv)} points)")
    if run.bode:
        with open(f"{stem}_bode.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["f_Hz", "gain_VV", "gain_dB", "phase_deg"])
            for f_hz, g, ph in sorted(run.bode):
                w.writerow([f"{f_hz:.0f}", f"{g:.3f}", f"{20 * math.log10(g):.2f}", f"{ph:.1f}"])
        print(f"Saved {stem}_bode.csv ({len(run.bode)} points)")


# --------------------------------------------------------------------------- #
# Plotting
# --------------------------------------------------------------------------- #
def parse_predictions(text):
    """'Av=15,fL=200,fH=3000' -> {'Av': 15.0, 'fL': 200.0, 'fH': 3000.0}"""
    if not text:
        return {}
    out = {}
    for item in text.split(","):
        key, _, val = item.partition("=")
        key = key.strip()
        if key not in ("Av", "fL", "fH"):
            sys.exit(f"--predict: unknown key '{key}'. Use Av, fL, fH.")
        out[key] = abs(float(val))
    return out


def plot_iv(run, stem, show):
    import matplotlib.pyplot as plt

    sat = [(v, i) for v, i, s in run.iv if s]
    lin = [(v, i) for v, i, s in run.iv if not s]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    title = "Curve trace"
    if run.fit:
        vt, kn = run.fit
        title += f"   |   FPGA fit: Vt = {vt:.3f} V,  Kn = {kn:.2f} mA/V²"
    fig.suptitle(title)

    for ax, transform, ylabel in (
        (ax1, lambda i: i, "I_D (mA)"),
        (ax2, lambda i: math.sqrt(max(i, 0.0)), "√I_D (√mA)"),
    ):
        if sat:
            ax.plot([v for v, _ in sat], [transform(i) for _, i in sat], "o",
                    color="C0", label="saturated")
        if lin:
            ax.plot([v for v, _ in lin], [transform(i) for _, i in lin], "o",
                    mfc="none", color="C1", label="not saturated")
        ax.set_xlabel("V_GS (V)")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)

    # Draw the FPGA's own fit line on the sqrt plot. This only draws the line
    # the FPGA reported; it does not fit anything.
    if run.fit and run.iv:
        vt, kn = run.fit
        vmax = max(v for v, _, _ in run.iv)
        if vmax > vt:
            xs = [vt + (vmax - vt) * k / 50 for k in range(51)]
            ax2.plot(xs, [math.sqrt(kn / 2) * (x - vt) for x in xs], "-",
                     color="C2", label="FPGA fit")
            ax2.axvline(vt, color="C2", ls=":", lw=1)

    ax1.legend(loc="upper left")
    ax2.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(f"{stem}_iv.png", dpi=150)
    print(f"Saved {stem}_iv.png")
    if not show:
        plt.close(fig)


def unwrap_deg(phases):
    """Display only: remove +/-360 deg jumps so an inverting amplifier's phase
    (which sits near +/-180 deg) draws as a continuous curve. The CSV keeps the
    values exactly as the FPGA sent them."""
    out = []
    offset = 0.0
    for k, p in enumerate(phases):
        if k:
            step = (p + offset) - out[-1]
            if step > 180:
                offset -= 360
            elif step < -180:
                offset += 360
        out.append(p + offset)
    return out


def plot_bode(run, stem, predictions, show):
    import matplotlib.pyplot as plt

    pts = sorted(run.bode)
    f = [p[0] for p in pts]
    db = [20 * math.log10(p[1]) for p in pts]
    ph = unwrap_deg([p[2] for p in pts])

    fig, (axm, axp) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    fig.suptitle("Bode plot (measured by FPGA)")

    axm.semilogx(f, db, "o-", color="C0", ms=4, label="measured")
    axm.set_ylabel("Gain (dB)")
    axm.grid(True, which="both", alpha=0.3)

    axp.semilogx(f, ph, "o-", color="C0", ms=4)
    axp.set_ylabel("Phase (deg)")
    axp.set_xlabel("Frequency (Hz)")
    axp.grid(True, which="both", alpha=0.3)

    # Locked predictions, drawn as reference lines only.
    if "Av" in predictions:
        mid_db = 20 * math.log10(predictions["Av"])
        axm.axhline(mid_db, color="C3", ls="--", lw=1, label=f"predicted |Av| = {predictions['Av']:g}")
        axm.axhline(mid_db - 3, color="C3", ls=":", lw=1, label="predicted −3 dB level")
    for key, name in (("fL", "f_L"), ("fH", "f_H")):
        if key in predictions:
            for ax in (axm, axp):
                ax.axvline(predictions[key], color="C3", ls="--", lw=1)
            axp.text(predictions[key], 0.97, f" predicted {name}\n {predictions[key]:g} Hz",
                     transform=axp.get_xaxis_transform(), color="C3", va="top", fontsize=8)
    axm.legend(loc="lower center")

    fig.tight_layout()
    fig.savefig(f"{stem}_bode.png", dpi=150)
    print(f"Saved {stem}_bode.png")
    if not show:
        plt.close(fig)


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(description="Viewer for the FPGA curve tracer / Bode analyzer.")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    src.add_argument("--replay", help="re-plot a saved .log file")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sweeps", type=int, default=1, help="number of DONE lines to wait for (live mode)")
    ap.add_argument("--out", help="output name stem (default: run_<timestamp>)")
    ap.add_argument("--predict", help="locked predictions to overlay, e.g. Av=15,fL=200,fH=3000")
    ap.add_argument("--no-show", action="store_true", help="save PNGs without opening windows")
    args = ap.parse_args()

    predictions = parse_predictions(args.predict)

    if args.port:
        stem = args.out or time.strftime("run_%Y%m%d_%H%M%S")
        run = read_live(args.port, args.baud, args.sweeps, f"{stem}.log")
    else:
        stem = args.out or str(Path(args.replay).with_suffix(""))
        run = read_replay(args.replay)

    print(f"\nReceived: {len(run.iv)} IV points, "
          f"{'a' if run.fit else 'no'} FIT line, {len(run.bode)} BODE points, "
          f"{run.done_count} DONE line(s).")
    if run.bad_lines:
        print(f"\nWARNING: {len(run.bad_lines)} malformed line(s). Check your UART formatter:")
        for lineno, text, reason in run.bad_lines[:10]:
            print(f"  line {lineno}: {text!r}  ->  {reason}")
        if len(run.bad_lines) > 10:
            print(f"  ... and {len(run.bad_lines) - 10} more")

    if not (run.iv or run.bode):
        sys.exit("\nNothing to plot.")

    save_csvs(run, stem)

    import matplotlib
    if args.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if run.iv:
        plot_iv(run, stem, not args.no_show)
    if run.bode:
        plot_bode(run, stem, predictions, not args.no_show)
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
