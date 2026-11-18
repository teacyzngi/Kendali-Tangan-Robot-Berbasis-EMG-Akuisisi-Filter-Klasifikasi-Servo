#!/usr/bin/env python3
"""
Tahap 2 - Filter digital EMG (kausal)
=====================================
Tugas Proyek UTS SIBC 2026.

Jenis keluaran sensor: MENTAH. Shield EKG/EMG mengeluarkan sinyal EMG yang sudah
dikuatkan, bernilai positif-negatif di sekitar offset ~511 ADC (bukan envelope),
sehingga rantai filter lengkap dikerjakan di PC.

Rantai filter (semuanya kausal: hanya memakai sampel sekarang & masa lalu):

  x[n] -> [1] band-pass 20-150 Hz -> [2] notch 50 Hz -> [2b] notch 100 Hz -> y[n] -> [3] |.| -> [4] LPF 3 Hz -> e[n]
          Butterworth orde 4         IIR orde 2, Q=4     IIR orde 2, Q=8            penyearah   Butterworth orde 2
          (2 biquad)                 (1 biquad)          (1 biquad)                 gel. penuh  (1 biquad)

Setiap biquad (second-order section) dihitung dengan persamaan beda:
    v[n] = b0*u[n] + b1*u[n-1] + b2*u[n-2] - a1*v[n-1] - a2*v[n-2]
(scipy.signal.sosfilt, state z dibawa antar-paket sehingga identik dengan memfilter
seluruh data sekaligus).

[1] Band-pass Butterworth N=2 per tepi (orde total 4), fc = 20 Hz dan 150 Hz.
    - di bawah 20 Hz: artefak gerak & drift elektroda (terukur di tahap 1: SNR < 12 dB
      di 0.5-10 Hz); di atas 150 Hz: hampir hanya noise kuantisasi ADC.
    - orde 4 dipilih karena delay grup maksimum di pita lolos 13.7 ms (< 20 ms);
      orde 6 sudah 24 ms.
[2] Notch: H(z) = (1 - 2cos(w0) z^-1 + z^-2) / (1 - 2r cos(w0) z^-1 + r^2 z^-2),
    w0 = 2*pi*50/fs, lebar -3 dB = f0/Q = 12.5 Hz (scipy.signal.iirnotch).
    - frekuensi dengung terukur 49.93-50.29 Hz; rantai dengan Q=4 tetap meredam
      >= 26 dB pada 49.7-50.3 Hz (Q=20 hanya ~12.6 dB bila meleset 0.3 Hz).
    - Q=5 membuat delay grup di tepi takik (45 Hz) 21 ms (> 20 ms); Q=4: maks 18.3 ms.
[2b] Notch 100 Hz (harmonik ke-2), Q=8: setelah 50 Hz dibuang, harmonik 100 Hz menjadi
    sisa gangguan terbesar saat rileks. Menaikkan rasio genggam/rileks rekaman 185012
    dari 12.1x ke 15.1x dengan tambahan delay grup hanya 0.3 ms.
[3] Penyearah gelombang penuh: r[n] = |y[n]|.
[4] Envelope: LPF Butterworth orde 2, fc = 3 Hz.
    - delay grup DC 75 ms (dilaporkan terpisah dari target < 20 ms rantai [1]+[2]);
      dipilih karena paling sedikit "lubang" saat genggam pada data nyata.

Cara pakai:
  python tahap2_filter.py --bode                       # respons frekuensi + delay grup
  python tahap2_filter.py                              # proses rekaman tahap 1 terbaik
  python tahap2_filter.py --csv data/tahap1_xxx.csv    # proses rekaman lain
  python tahap2_filter.py --env-fc 5                   # coba cutoff envelope lain

Keluaran di data/: tahap2_bode.png, tahap2_<rekaman>_sinyal.png,
tahap2_<rekaman>_spektrum.png, tahap2_<rekaman>_ringkasan.txt
"""

import argparse
import os
import warnings

import numpy as np
from scipy import signal
from matplotlib.figure import Figure
from matplotlib.patches import Patch

FS           = 500
MV_PER_COUNT = 5000.0 / 1024.0
BP_LO, BP_HI, BP_N = 20.0, 150.0, 2
NOTCH_F0, NOTCH_Q  = 50.0, 4.0
NOTCH2_F0, NOTCH2_Q = 100.0, 8.0     # harmonik ke-2 dengung
ENV_FC, ENV_N      = 3.0, 2
TRIM_S       = 1.0                  # transisi otot di awal segmen (sama dengan tahap 1)
GD_TARGET_MS = 20.0
ATT_TARGET_DB = 20.0
MAINS_RANGE  = (49.7, 50.3)         # rentang frekuensi dengung yang harus diredam

HERE     = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
DEFAULT_CSV = os.path.join(DATA_DIR, "tahap1_20261118_185012.csv")   # dengung 50 Hz jelas
COLORS   = {"rileks": "tab:blue", "genggam": "tab:red"}


# --------------------------------------------------------------------------
# Desain filter
# --------------------------------------------------------------------------
def design(env_fc=ENV_FC):
    bp = signal.butter(BP_N, [BP_LO, BP_HI], btype="bandpass", fs=FS, output="sos")
    notch = signal.tf2sos(*signal.iirnotch(NOTCH_F0, NOTCH_Q, FS))
    notch2 = signal.tf2sos(*signal.iirnotch(NOTCH2_F0, NOTCH2_Q, FS))
    env = signal.butter(ENV_N, env_fc, btype="lowpass", fs=FS, output="sos")
    return {"bp": bp, "notch": notch, "notch2": notch2,
            "chain": np.vstack([bp, notch, notch2]), "env": env}


class EMGFilter:
    """Filter kausal per-paket untuk dipakai real-time (tahap 4).

    f = EMGFilter(); y, e = f.process(paket_adc)   # y = EMG terfilter, e = envelope (ADC)
    """

    def __init__(self, env_fc=ENV_FC):
        self.sos = design(env_fc)
        self.zi_chain = None
        self.zi_env = np.zeros((self.sos["env"].shape[0], 2))

    def process(self, x):
        x = np.asarray(x, dtype=float)
        if self.zi_chain is None:
            # mulai dari kondisi tunak untuk input konstan x[0] -> tanpa lonjakan offset 511
            self.zi_chain = signal.sosfilt_zi(self.sos["chain"]) * x[0]
        y, self.zi_chain = signal.sosfilt(self.sos["chain"], x, zi=self.zi_chain)
        e, self.zi_env = signal.sosfilt(self.sos["env"], np.abs(y), zi=self.zi_env)
        return y, e


# --------------------------------------------------------------------------
# Analisis respons frekuensi
# --------------------------------------------------------------------------
def response(sos, f):
    _, h = signal.sosfreqz(sos, worN=f, fs=FS)
    return h


def group_delay_ms(sos, f):
    """Delay grup total = jumlah delay grup tiap biquad (ms)."""
    w = 2 * np.pi * f / FS
    total = np.zeros_like(f)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")      # titik singular tepat di nol notch
        for s in sos:
            _, g = signal.group_delay((s[:3], s[3:]), w=w)
            total += g
    return total / FS * 1000.0


def bode_report(sos, env_fc):
    f = np.linspace(0.2, 249.8, 12001)
    f = f[(np.abs(f - NOTCH_F0) > 1e-3) & (np.abs(f - NOTCH2_F0) > 1e-3)]   # titik singular
    hc = response(sos["chain"], f)
    mag = 20 * np.log10(np.abs(hc) + 1e-15)
    gd = group_delay_ms(sos["chain"], f)
    passband = mag >= -3.0
    att_mains = 20 * np.log10(np.abs(response(sos["chain"],
                                              np.linspace(*MAINS_RANGE, 61))) + 1e-15)
    env_gd = group_delay_ms(sos["env"], np.array([0.1]))[0]
    pts = [5, 10, 20, 30, 45, 55, 70, 90, 120, 150, 200]     # hindari 50 & 100 Hz (nol notch)
    mag_pts = 20 * np.log10(np.abs(response(sos["chain"], np.array(pts, float))))
    gd_pts = group_delay_ms(sos["chain"], np.array(pts, float))

    lines = [
        "Rantai filter: band-pass Butterworth "
        f"{BP_LO:.0f}-{BP_HI:.0f} Hz orde {2 * BP_N} + notch {NOTCH_F0:.0f} Hz Q={NOTCH_Q:g}"
        f" + notch {NOTCH2_F0:.0f} Hz Q={NOTCH2_Q:g}"
        f" | envelope: |y| -> LPF Butterworth orde {ENV_N} fc={env_fc:g} Hz",
        "",
        "| f (Hz) | " + " | ".join(f"{p}" for p in pts) + " |",
        "|---|" + "---|" * len(pts),
        "| |H| (dB) | " + " | ".join(f"{m:.1f}" for m in mag_pts) + " |",
        "| delay grup (ms) | " + " | ".join(f"{g:.1f}" for g in gd_pts) + " |",
        "",
        f"Redaman 50 Hz (rentang {MAINS_RANGE[0]}-{MAINS_RANGE[1]} Hz): "
        f"minimal {-att_mains.max():.1f} dB  (target >= {ATT_TARGET_DB:.0f} dB)",
        f"Delay grup rantai di pita lolos (|H| >= -3 dB, {f[passband].min():.0f}-"
        f"{f[passband].max():.0f} Hz): median {np.median(gd[passband]):.1f} ms, "
        f"maks {gd[passband].max():.1f} ms  (target < {GD_TARGET_MS:.0f} ms)",
        f"Delay grup puncak (di dalam takik notch, sinyal di sana dibuang): {gd.max():.1f} ms",
        f"Delay grup envelope LPF {env_fc:g} Hz (DC): {env_gd:.1f} ms",
    ]
    checks = {"att": -att_mains.max(), "gd_max": gd[passband].max(), "env_gd": env_gd}
    return f, mag, gd, passband, lines, checks


def save_bode(sos, env_fc, path):
    f, mag, gd, passband, _, _ = bode_report(sos, env_fc)
    fig = Figure(figsize=(11, 9))
    a1, a2, a3 = fig.subplots(3, 1, sharex=True)
    for key, label, style in (("bp", f"band-pass {BP_LO:.0f}-{BP_HI:.0f} Hz orde {2*BP_N}", "--"),
                              ("notch", f"notch {NOTCH_F0:.0f} Hz Q={NOTCH_Q:g}", ":"),
                              ("notch2", f"notch {NOTCH2_F0:.0f} Hz Q={NOTCH2_Q:g}", ":"),
                              ("env", f"LPF envelope {env_fc:g} Hz", "-.")):
        a1.plot(f, 20 * np.log10(np.abs(response(sos[key], f)) + 1e-15), style, lw=1, label=label)
    a1.plot(f, mag, "k", lw=1.6, label="rantai band-pass + notch 50 & 100 Hz")
    a1.axhline(-3, color="gray", lw=0.6)
    a1.axhline(-ATT_TARGET_DB, color="r", lw=0.6, ls="--")
    a1.axvspan(*MAINS_RANGE, color="r", alpha=0.15)
    a1.set_ylim(-60, 5)
    a1.set_ylabel("|H| (dB)")
    a1.legend(fontsize=8, loc="lower right")
    a2.plot(f, np.degrees(np.unwrap(np.angle(response(sos["chain"], f)))), "k", lw=1)
    a2.set_ylabel("fase rantai (derajat)")
    a3.plot(f, gd, "k", lw=1, label="rantai band-pass + notch 50 & 100 Hz")
    a3.plot(f, group_delay_ms(sos["env"], f), "-.", lw=1, label=f"LPF envelope {env_fc:g} Hz")
    a3.fill_between(f, 0, 1, where=passband, transform=a3.get_xaxis_transform(),
                    color="g", alpha=0.08, label="pita lolos (|H| >= -3 dB)")
    a3.axhline(GD_TARGET_MS, color="r", lw=0.8, ls="--", label=f"target {GD_TARGET_MS:.0f} ms")
    a3.set_ylim(0, 90)
    a3.set_ylabel("delay grup (ms)")
    a3.set_xlabel("frekuensi (Hz)")
    a3.legend(fontsize=8, loc="upper right")
    for a in (a1, a2, a3):
        a.grid(alpha=0.3)
    a3.set_xlim(0, 250)
    fig.suptitle("Tahap 2 - respons frekuensi rantai filter (fs = 500 Hz)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


# --------------------------------------------------------------------------
# Efek pada sinyal nyata
# --------------------------------------------------------------------------
def load_csv(path):
    import csv
    raw, lab = [], []
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            raw.append(float(row["raw"]))
            lab.append(row.get("label") or "")
    return np.array(raw), lab


def segments(labels):
    out, start = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[start]:
            out.append((start, i, labels[start]))
            start = i
    return out


def steady(sig, labels, name, trim_s=TRIM_S):
    t = int(trim_s * FS)
    parts = [sig[s + t:e] for s, e, l in segments(labels) if l == name and e - s - t > FS // 2]
    return np.concatenate(parts) if parts else np.array([])


def welch_db(x):
    f, p = signal.welch(x - x.mean(), FS, nperseg=1024)
    return f, 10 * np.log10(p + 1e-12)


def mains_drop_db(x_before, y_after):
    """Turunnya puncak 50 Hz pada data nyata: puncak PSD 49-51 Hz sebelum vs sesudah.

    Juga dikembalikan 'tonjolan' dengung di atas lantai noise sebelum filter
    (median PSD 40-60 Hz di luar 48-52 Hz). Bila tonjolan < target + 3 dB, penurunan
    yang terukur dibatasi lantai noise, bukan oleh filter."""
    f, pb = signal.welch(x_before - x_before.mean(), FS, nperseg=2048)
    _, pa = signal.welch(y_after - y_after.mean(), FS, nperseg=2048)
    m = (f >= 49) & (f <= 51)
    k = np.argmax(pb[m])
    floor = np.median(pb[((f >= 40) & (f < 48)) | ((f > 52) & (f <= 60))])
    return f[m][k], 10 * np.log10(pb[m][k] / pa[m][k]), 10 * np.log10(pb[m][k] / floor)


def analyse(path, env_fc):
    raw, lab = load_csv(path)
    filt = EMGFilter(env_fc)
    y, env = filt.process(raw)                    # kausal, sama seperti real-time
    x0 = raw - np.median(raw[:FS])                # mentah, offset dihapus (pembanding)

    name = os.path.splitext(os.path.basename(path))[0]
    base = os.path.join(DATA_DIR, f"tahap2_{name}")

    # --- angka ---
    out = [f"Rekaman: {os.path.relpath(path, HERE)}  ({len(raw) / FS:.1f} s)", ""]
    rows = ["| Sinyal | RMS rileks (ADC) | RMS genggam (ADC) | Rasio |", "|---|---|---|---|"]
    for title, sig in (("mentah (offset dihapus)", x0), ("band-pass + notch", y),
                       (f"envelope LPF {env_fc:g} Hz (rata-rata)", env)):
        r, g = steady(sig, lab, "rileks"), steady(sig, lab, "genggam")
        if "envelope" in title:
            vr, vg = r.mean(), g.mean()
        else:
            vr, vg = np.sqrt(np.mean((r - r.mean()) ** 2)), np.sqrt(np.mean((g - g.mean()) ** 2))
        rows.append(f"| {title} | {vr:.2f} | {vg:.2f} | {vg / vr:.1f}x |")
    out += ["Kondisi tunak (1 s transisi di awal segmen dibuang):"] + rows + [""]

    rel_raw, rel_y = steady(x0, lab, "rileks"), steady(y, lab, "rileks")
    f_hum, drop, prom = mains_drop_db(rel_raw, rel_y)
    out.append(f"Puncak dengung pada data nyata (segmen rileks): {f_hum:.2f} Hz, "
               f"turun {drop:.1f} dB setelah filter (target >= {ATT_TARGET_DB:.0f} dB)")
    note = ("cukup untuk mengukur penurunan >= 20 dB" if prom >= ATT_TARGET_DB + 3 else
            "TERLALU KECIL: penurunan yang terukur dibatasi lantai noise, bukan oleh filter; "
            "pakai rekaman dengan dengung lebih besar untuk bukti ini")
    out.append(f"Tonjolan dengung di atas lantai noise sebelum filter: {prom:.1f} dB ({note})")

    env_r = steady(env, lab, "rileks")
    thr = np.percentile(env_r, 99)
    hole_rows = []
    for i, (s, e, l) in enumerate([sg for sg in segments(lab) if sg[2] == "genggam"], 1):
        g = env[s + int(TRIM_S * FS):e]
        hole_rows.append(f"genggam {i}: {np.mean(g < thr) * 100:.1f}% (min {g.min():.2f})")
    out.append(f"Lubang envelope (sampel genggam-tunak di bawah P99 envelope rileks = "
               f"{thr:.2f} ADC): " + "; ".join(hole_rows))

    # --- plot sinyal 10 s terakhir ---
    n = 10 * FS
    t = np.arange(n) / FS
    seg10 = [(max(s - (len(raw) - n), 0), e - (len(raw) - n), l)
             for s, e, l in segments(lab) if e > len(raw) - n and l]
    fig = Figure(figsize=(11, 8))
    axs = fig.subplots(3, 1, sharex=True)
    axs[0].plot(t, x0[-n:] * MV_PER_COUNT, lw=0.5, color="tab:gray")
    axs[0].set_ylabel("mentah - offset (mV)")
    axs[1].plot(t, y[-n:] * MV_PER_COUNT, lw=0.5, color="k")
    axs[1].set_ylabel("band-pass + notch (mV)")
    axs[2].plot(t, np.abs(y[-n:]) * MV_PER_COUNT, lw=0.3, color="0.75", label="|y| (disearahkan)")
    axs[2].plot(t, env[-n:] * MV_PER_COUNT, lw=1.8, color="tab:orange",
                label=f"envelope LPF {env_fc:g} Hz")
    axs[2].axhline(thr * MV_PER_COUNT, color="tab:blue", ls="--", lw=0.8,
                   label="P99 envelope rileks")
    axs[2].set_ylabel("envelope (mV)")
    axs[2].set_xlabel("waktu (s)")
    axs[2].legend(fontsize=8, loc="upper right")
    lim = np.percentile(np.abs(x0[-n:]), 99.9) * MV_PER_COUNT * 1.2
    axs[0].set_ylim(-lim, lim)
    axs[1].set_ylim(-lim, lim)
    for a in axs:
        for s, e, l in seg10:
            a.axvspan(s / FS, e / FS, color=COLORS[l], alpha=0.10, lw=0)
        a.grid(alpha=0.3)
    axs[0].legend(handles=[Patch(color=c, alpha=0.3, label=k) for k, c in COLORS.items()],
                  fontsize=8, loc="upper right")
    fig.suptitle(f"Tahap 2 - mentah vs terfilter vs envelope ({name}, 10 s terakhir, kausal)")
    fig.tight_layout()
    fig.savefig(base + "_sinyal.png", dpi=150)

    # --- spektrum Welch sebelum / sesudah ---
    fig = Figure(figsize=(11, 5))
    a = fig.subplots(1, 1)
    for sig, lbl, st in ((steady(x0, lab, "rileks"), "rileks - sebelum", "--"),
                         (steady(y, lab, "rileks"), "rileks - sesudah", "-"),
                         (steady(x0, lab, "genggam"), "genggam - sebelum", "--"),
                         (steady(y, lab, "genggam"), "genggam - sesudah", "-")):
        f, p = welch_db(sig)
        a.plot(f, p, st, lw=1.0 if "sebelum" in lbl else 1.3, label=lbl,
               zorder=3 if "sebelum" in lbl else 2,          # garis putus-putus di atas
               color="tab:blue" if "rileks" in lbl else "tab:red")
    a.axvspan(BP_LO, BP_HI, color="g", alpha=0.06, label="pita lolos")
    a.axvline(NOTCH_F0, color="k", lw=0.6, ls=":")
    a.set_xlim(0, 250)
    a.set_xlabel("frekuensi (Hz)")
    a.set_ylabel("PSD (dB re ADC^2/Hz)")
    a.grid(alpha=0.3)
    a.legend(fontsize=8)
    fig.suptitle(f"Tahap 2 - spektrum Welch sebelum/sesudah filter ({name})")
    fig.tight_layout()
    fig.savefig(base + "_spektrum.png", dpi=150)

    return base, out


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Tahap 2: filter digital EMG kausal")
    ap.add_argument("--csv", default=DEFAULT_CSV, help="rekaman tahap 1 (CSV)")
    ap.add_argument("--bode", action="store_true", help="hanya buat plot Bode / delay grup")
    ap.add_argument("--env-fc", type=float, default=ENV_FC, help="cutoff LPF envelope (Hz)")
    args = ap.parse_args()

    os.makedirs(DATA_DIR, exist_ok=True)
    sos = design(args.env_fc)
    _, _, _, _, bode_lines, chk = bode_report(sos, args.env_fc)
    bode_path = os.path.join(DATA_DIR, "tahap2_bode.png")
    save_bode(sos, args.env_fc, bode_path)
    print("\n".join(bode_lines))
    print(f"\nPlot Bode: {bode_path}")
    if args.bode:
        return

    base, lines = analyse(args.csv, args.env_fc)

    def ok(c):
        return "LULUS" if c else "BELUM"
    drop_line = next(l for l in lines if l.startswith("Puncak dengung"))
    drop = float(drop_line.split("turun ")[1].split(" dB")[0])
    floor_limited = "TERLALU KECIL" in next(l for l in lines if l.startswith("Tonjolan"))
    holes = [float(p.split(": ")[1].split("%")[0]) for p in
             next(l for l in lines if l.startswith("Lubang")).split("ADC): ")[1].split("; ")]
    checks = ["", "Cek target minimum tahap 2:",
              f"  [{ok(chk['att'] >= ATT_TARGET_DB)}] komponen 50 Hz turun >= 20 dB "
              f"(desain, {MAINS_RANGE[0]}-{MAINS_RANGE[1]} Hz): {chk['att']:.1f} dB",
              (f"  [{ok(drop >= ATT_TARGET_DB)}] komponen 50 Hz turun >= 20 dB (data nyata): {drop:.1f} dB"
               if not floor_limited else
               f"  [n/a] komponen 50 Hz pada data nyata: dengung hampir setara noise, "
               f"penurunan terukur {drop:.1f} dB dibatasi lantai noise"),
              f"  [{ok(chk['gd_max'] < GD_TARGET_MS)}] delay grup rantai band-pass + notch < 20 ms "
              f"di pita lolos: maks {chk['gd_max']:.1f} ms",
              f"  [info] delay grup envelope LPF {args.env_fc:g} Hz: {chk['env_gd']:.1f} ms",
              f"  [{ok(max(holes) == 0)}] envelope tanpa lubang saat genggam "
              f"(maks {max(holes):.1f}% sampel di bawah level rileks)"]
    text = "\n".join(bode_lines + [""] + lines + checks)
    with open(base + "_ringkasan.txt", "w", encoding="utf-8") as fh:
        fh.write(text + "\n")
    print("\n" + "\n".join(lines + checks))
    print(f"\nTersimpan: {base}_sinyal.png, {base}_spektrum.png, {base}_ringkasan.txt")


if __name__ == "__main__":
    main()
