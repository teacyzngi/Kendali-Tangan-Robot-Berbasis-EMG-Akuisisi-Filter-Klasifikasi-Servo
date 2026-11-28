#!/usr/bin/env python3
"""
Membuat ulang gambar laporan pada UKURAN CETAK (lebar kolom A4 = 6,6 in) supaya label
tetap +-8 pt di PDF. Sumber data sama dengan gambar tahap 1-4 di folder data/.

    python laporan/buat_gambar.py        -> laporan/gambar/*.png (300 dpi)
"""
import csv
import os
import re
import sys

import numpy as np
from matplotlib import rcParams
from matplotlib.figure import Figure
from matplotlib.patches import Patch
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import tahap2_filter as T2          # noqa: E402
import tahap3_learning as T3        # noqa: E402
import tahap4_control as T4         # noqa: E402

OUT = os.path.join(HERE, "gambar")
DATA = os.path.join(ROOT, "data")
FULL, HALF = 6.8, 3.35              # inci: selebar teks / setengah lebar teks
WARNA = {"rileks": "tab:blue", "genggam": "tab:red"}

rcParams.update({"font.size": 8, "axes.labelsize": 8, "axes.titlesize": 8.5,
                 "legend.fontsize": 7, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
                 "lines.linewidth": 0.8, "axes.grid": True, "grid.alpha": 0.3,
                 "legend.framealpha": 0.85})


def simpan(fig, nama):
    fig.tight_layout(pad=0.3)
    fig.savefig(os.path.join(OUT, nama), dpi=300)
    print("tersimpan:", nama)


def arsir(ax, lab, n0=0, n=None):
    """Arsir segmen rileks/genggam pada rentang sampel [n0, n0+n)."""
    n = len(lab) - n0 if n is None else n
    for s, e, l in T2.segments(lab):
        if l in WARNA and e > n0 and s < n0 + n:
            ax.axvspan((max(s, n0) - n0) / T2.FS, (min(e, n0 + n) - n0) / T2.FS,
                       color=WARNA[l], alpha=0.10, lw=0)


def legenda_kelas(ax, loc="upper right"):
    ax.legend(handles=[Patch(color=c, alpha=0.3, label=k) for k, c in WARNA.items()],
              loc=loc, ncol=2)


# ---------------------------------------------------------------- tahap 1
def gambar_tahap1():
    raw, lab = T2.load_csv(os.path.join(DATA, "tahap1_20261118_184733.csv"))
    x = raw - np.median(raw)
    b, a = signal.iirnotch(50, 20, T2.FS)
    xn = signal.lfilter(b, a, x)
    n = 10 * T2.FS
    n0 = len(raw) - n
    t = np.arange(n) / T2.FS
    fig = Figure(figsize=(FULL, 2.15))
    a1, a2 = fig.subplots(2, 1, sharex=True)
    a1.plot(t, raw[n0:], color="tab:blue", lw=0.6)
    for v in (0, 1023):
        a1.axhline(v, color="r", ls="--", lw=0.7)
    a1.set_ylim(-40, 1063)
    a1.set_ylabel("ADC mentah")
    a2.plot(t, xn[n0:] * T2.MV_PER_COUNT, color="k", lw=0.5)
    a2.set_ylabel("setelah notch\n50 Hz (mV di A0)")
    a2.set_xlabel("waktu (s)")
    for ax in (a1, a2):
        arsir(ax, lab, n0, n)
    legenda_kelas(a1, "center right")
    simpan(fig, "tahap1_10s.png")


# ---------------------------------------------------------------- tahap 2
def gambar_bode():
    sos = T2.design()
    f, mag, gd, passband, _, _ = T2.bode_report(sos, T2.ENV_FC)
    fig = Figure(figsize=(HALF, 2.75))
    a1, a2 = fig.subplots(2, 1, sharex=True)
    a1.plot(f, mag, "k", lw=1.0, label="rantai band-pass + notch")
    a1.axhline(-20, color="r", ls="--", lw=0.7, label="target -20 dB")
    a1.axvspan(*T2.MAINS_RANGE, color="r", alpha=0.2)
    a1.set_ylim(-60, 5)
    a1.set_ylabel("magnitudo (dB)")
    a1.legend(loc="lower right")
    a2.plot(f, gd, "k", lw=1.0, label="rantai band-pass + notch")
    a2.plot(f, T2.group_delay_ms(sos["env"], f), "-.", color="tab:orange", lw=1.0,
            label=f"LPF envelope {T2.ENV_FC:g} Hz")
    a2.fill_between(f, 0, 1, where=passband, transform=a2.get_xaxis_transform(),
                    color="g", alpha=0.10, label="pita lolos")
    a2.axhline(20, color="r", ls="--", lw=0.7, label="target 20 ms")
    a2.set_ylim(0, 90)
    a2.set_ylabel("tunda grup (ms)")
    a2.set_xlabel("frekuensi (Hz)")
    a2.set_xlim(0, 250)
    a2.legend(loc="upper right")
    simpan(fig, "tahap2_bode.png")


def gambar_tahap2_sinyal_spektrum():
    raw, lab = T2.load_csv(os.path.join(DATA, "tahap1_20261118_185012.csv"))
    x0 = raw - np.median(raw)
    y, env = T2.EMGFilter().process(raw)
    mv = T2.MV_PER_COUNT

    # spektrum Welch
    fig = Figure(figsize=(HALF, 2.75))
    ax = fig.subplots(1, 1)
    for sig, lbl, st in ((T2.steady(x0, lab, "rileks"), "rileks, sebelum", "--"),
                         (T2.steady(y, lab, "rileks"), "rileks, sesudah", "-"),
                         (T2.steady(x0, lab, "genggam"), "genggam, sebelum", "--"),
                         (T2.steady(y, lab, "genggam"), "genggam, sesudah", "-")):
        fr, p = T2.welch_db(sig)
        ax.plot(fr, p, st, lw=0.8 if "sebelum" in lbl else 1.1, label=lbl,
                color=WARNA["rileks" if "rileks" in lbl else "genggam"])
    ax.axvspan(T2.BP_LO, T2.BP_HI, color="g", alpha=0.06, label="pita lolos")
    ax.set_xlim(0, 250)
    ax.set_xlabel("frekuensi (Hz)")
    ax.set_ylabel("PSD (dB re ADC$^2$/Hz)")
    ax.legend(loc="upper right")
    simpan(fig, "tahap2_spektrum.png")

    # mentah vs terfilter vs envelope, 10 s terakhir
    n = 10 * T2.FS
    n0 = len(raw) - n
    t = np.arange(n) / T2.FS
    fig = Figure(figsize=(FULL, 2.7))
    axs = fig.subplots(3, 1, sharex=True)
    axs[0].plot(t, x0[n0:] * mv, color="0.45", lw=0.4)
    axs[0].set_ylabel("mentah\n(mV)")
    axs[1].plot(t, y[n0:] * mv, color="k", lw=0.4)
    axs[1].set_ylabel("terfilter\n(mV)")
    lim = np.percentile(np.abs(x0[n0:]), 99.9) * mv * 1.15
    axs[0].set_ylim(-lim, lim)
    axs[1].set_ylim(-lim, lim)
    axs[2].plot(t, np.abs(y[n0:]) * mv, color="0.75", lw=0.3, label="|y|")
    axs[2].plot(t, env[n0:] * mv, color="tab:orange", lw=1.4, label="envelope (LPF 3 Hz)")
    axs[2].set_ylabel("envelope\n(mV)")
    axs[2].set_xlabel("waktu (s)")
    axs[2].legend(loc="upper right")
    for a in axs:
        arsir(a, lab, n0, n)
    legenda_kelas(axs[0])
    simpan(fig, "tahap2_sinyal.png")


# ---------------------------------------------------------------- tahap 3
def gambar_tahap3():
    W, Y, G, S, SUBJ, SRC, info, recs = T3.load_dataset(os.path.join(DATA, "tahap3"))
    tr = S == 1
    thr = T3.zc_threshold(W[tr], Y[tr])
    F = T3.features(W, thr)
    fig = Figure(figsize=(4.1, 2.55))
    axs = fig.subplots(2, 2).ravel()
    for i, name in enumerate(T3.FEATS):
        a = axs[i]
        lo, hi = np.percentile(F[:, i], [0.5, 99.5])
        bins = np.linspace(lo, hi, 35)
        for cls, kelas in ((0, "rileks"), (1, "genggam")):
            for ses, ls in ((1, "-"), (2, "--")):
                m = (Y == cls) & (S == ses)
                a.hist(F[m, i], bins=bins, histtype="step", lw=1.0, ls=ls, color=WARNA[kelas],
                       density=True, label=f"{kelas} sesi {ses}")
        a.set_title(name)
        a.set_yticks([])
    axs[1].legend(loc="upper right", fontsize=6.5)
    simpan(fig, "tahap3_fitur.png")

    teks = open(os.path.join(DATA, "tahap3_ringkasan.txt"), encoding="utf-8").read()
    mats = [np.array(eval(m)) for m in re.findall(r"confusion[^=]*= (\[\[.*?\]\])", teks)]
    fig = Figure(figsize=(2.65, 2.55))
    axs = fig.subplots(2, 1)
    for a, cm, judul in zip(axs, mats, ("validasi silang (sesi 1)", "sesi 2 (elektroda dipasang ulang)")):
        a.imshow(cm, cmap="Blues")
        a.grid(False)
        for r in range(2):
            for c in range(2):
                pct = f"{100 * cm[r, c] / cm[r].sum():.1f}".replace(".", ",")
                a.text(c, r, f"{cm[r, c]}\n{pct} %", ha="center", va="center",
                       fontsize=7, color="white" if cm[r, c] > cm.max() / 2 else "black")
        a.set_xticks([0, 1], ["rileks", "genggam"], fontsize=6.5)
        a.set_yticks([0, 1], ["rileks", "genggam"], fontsize=6.5)
        a.set_ylabel("sebenarnya")
        a.set_title(judul)
    axs[1].set_xlabel("prediksi")
    simpan(fig, "tahap3_confusion.png")


# ---------------------------------------------------------------- tahap 4
def gambar_tahap4():
    base = os.path.join(DATA, "tahap4", "kontrol_20261123_140541")
    raw, log, _ = T4.load_logs(base)
    y = np.array([float(r["y"]) for r in raw])
    cues = [r["cue"] for r in raw]
    t_arr = np.array([float(r["t_arr"]) for r in raw])
    n_dec = np.array([int(r["n"]) for r in log])
    t_dec = np.array([float(r["t_pc"]) for r in log])
    state = np.array([int(r["state"]) for r in log])
    P = np.array([float(r["P"]) for r in log])
    trans = [(i, state[i]) for i in range(1, len(state)) if state[i] != state[i - 1]]
    segs = [sg for sg in T4.cue_segments(cues) if sg[2] in ("rileks", "genggam")]
    lat = []                                  # sama persis dengan tahap4_control.analyze()
    for s, e, l in segs:
        if l != "genggam":
            continue
        on = T4.onset_index(y, s, e)
        if on is None:
            continue
        cand = [i for i, st in trans if st == 1 and on <= n_dec[i] <= e + T4.LATE_S * 500]
        if cand:
            i = cand[0]
            lat.append(((n_dec[i] - on) / 500.0 + (t_dec[i] - t_arr[n_dec[i]])) * 1000
                       + T4.SERVO_PWM_MS)
    lat = np.array(lat)
    print(f"tahap 4: n={len(lat)}, median {np.median(lat):.0f} ms, p95 {np.percentile(lat, 95):.0f} ms")

    t = np.arange(len(y)) / 500.0
    fig = Figure(figsize=(FULL, 3.0))
    a1, a2, a3 = fig.subplots(3, 1, gridspec_kw={"height_ratios": [1.6, 1.6, 1.2]})
    for s, e, l in segs:
        for a in (a1, a2):
            a.axvspan(s / 500, e / 500, color=WARNA[l], alpha=0.10, lw=0)
    a1.plot(t, y, color="k", lw=0.3)
    a1.set_ylabel("EMG terfilter\n(ADC)")
    a1.set_xticklabels([])
    a2.plot(n_dec / 500, P, color="0.45", lw=0.6, label="P(genggam)")
    a2.step(n_dec / 500, state, where="post", color="tab:red", lw=1.1, label="keadaan servo")
    a2.axhline(0.6, ls="--", lw=0.6, color="tab:red")
    a2.axhline(0.4, ls="--", lw=0.6, color="tab:blue")
    a2.set_ylabel("P / keadaan")
    a2.set_xlabel("waktu (s)")
    a2.set_xlim(a1.get_xlim())
    a2.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, frameon=False)
    a3.hist(lat, bins=np.arange(80, 420, 10), color="tab:orange")
    a3.axvline(np.median(lat), color="k", lw=1, label=f"median {np.median(lat):.0f} ms")
    a3.axvline(np.percentile(lat, 95), color="r", ls="--", lw=1,
               label=f"p95 {np.percentile(lat, 95):.0f} ms")
    a3.axvline(T4.LAT_TARGET_MS, color="r", ls=":", lw=1, label="target 400 ms")
    a3.set_xlabel("latensi onset EMG $\\rightarrow$ jari mulai bergerak (ms)")
    a3.set_ylabel("jumlah")
    a3.legend(loc="upper right")
    simpan(fig, "tahap4_latensi.png")


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    gambar_tahap1()
    gambar_bode()
    gambar_tahap2_sinyal_spektrum()
    gambar_tahap3()
    gambar_tahap4()
