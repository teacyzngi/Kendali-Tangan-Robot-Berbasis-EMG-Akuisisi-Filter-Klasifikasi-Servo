#!/usr/bin/env python3
"""
Tahap 3 - Persamaan & learning (rileks vs genggam)
===================================================
Tugas Proyek UTS SIBC 2026.

Dataset: data/tahap3/<subjek>_sesi<k>_<tanggal>_<jam>.csv, direkam dengan
    python tahap1_realtime_plot.py --protocol 6 --relax 5 --grip 5 --name tahap3/<subjek>_sesi1
(sesi 2: lepas lalu pasang ulang elektroda, rekam dengan --name tahap3/<subjek>_sesi2).
Satu subjek boleh punya beberapa file per sesi; semuanya digabung.

Alur:
  raw ADC --> EMGFilter tahap 2 (band-pass 20-150 Hz + notch 50/100 Hz, kausal) --> y[n]
  jendela N = 100 sampel (200 ms), geser 25 sampel (50 ms); hanya jendela yang seluruhnya
  berada di kondisi tunak segmen berlabel (1 s awal tiap segmen dibuang).

Persamaan fitur (ditulis sendiri, numpy):
  MAV = (1/N) * sum |y[n]|
  RMS = sqrt( (1/N) * sum y[n]^2 )
  WL  = sum_{n=1}^{N-1} |y[n] - y[n-1]|
  ZC  = banyaknya n dengan y[n]*y[n-1] < 0  dan  |y[n] - y[n-1]| > thr
        thr = 3 * std(y[n]-y[n-1]) pada jendela RILEKS data latih (ambang noise)

Persamaan keputusan (regresi logistik pada fitur terstandardisasi):
  z = b0 + w1*(MAV-mu1)/s1 + w2*(RMS-mu2)/s2 + w3*(WL-mu3)/s3 + w4*(ZC-mu4)/s4
  P(genggam) = 1 / (1 + e^(-z))
  tahap 4: genggam jika P > 0.6 -> S70; rileks jika P < 0.4 -> S45; di antaranya tetap.
  mu, s = rata-rata & simpangan baku fitur pada data latih; b0, w dilatih dengan
  scikit-learn LogisticRegression (L2, C=1). Prediksi dihitung ulang manual dengan
  persamaan di atas dan dicek sama dengan scikit-learn.

Validasi:
  1) validasi silang 5-fold BERKELOMPOK per segmen pada data sesi 1 semua subjek
     (jendela yang tumpang-tindih dari satu segmen tidak pernah terpisah ke latih & uji);
  2) latih di seluruh sesi 1 -> uji di sesi 2 (elektroda dipasang ulang);
  3) pembanding: ambang tunggal MAV (ambang terbaik pada data latih).

Cara pakai:
  python tahap3_learning.py                      # data/tahap3
  python tahap3_learning.py --data-dir <folder>

Keluaran: data/tahap3_model.json (untuk tahap 4), data/tahap3_fitur.png,
data/tahap3_confusion.png, data/tahap3_probabilitas.png, data/tahap3_ringkasan.txt
"""

import argparse
import glob
import json
import os
import re
from collections import defaultdict

import numpy as np
from matplotlib.figure import Figure
from sklearn.linear_model import LogisticRegression
from sklearn.model_selection import GroupKFold

import tahap2_filter as T2

FS        = T2.FS
WIN       = 100                 # 200 ms
STEP      = 25                  # 50 ms
TRIM      = int(1.0 * FS)       # transisi otot dibuang
ZC_K      = 3.0                 # thr = ZC_K * std(diff) rileks
P_GRIP, P_RELAX = 0.6, 0.4      # histeresis tahap 4
FEATS     = ["MAV", "RMS", "WL", "ZC"]
CLASSES   = ["rileks", "genggam"]
CV_TARGET, S2_TARGET = 0.95, 0.85
MIN_STEADY_S = 20.0             # instruksi: >= 20 s per kelas per subjek per sesi

HERE     = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
NAME_RE  = re.compile(r"^(?P<subj>.+)_sesi(?P<ses>\d+)_\d{8}_\d{6}\.csv$")


# --------------------------------------------------------------------------
# Fitur (persamaan ditulis sendiri)
# --------------------------------------------------------------------------
def features(win, thr):
    """win: matriks (jumlah_jendela, N). Kembalikan matriks (jumlah_jendela, 4)."""
    d = np.diff(win, axis=1)
    mav = np.mean(np.abs(win), axis=1)
    rms = np.sqrt(np.mean(win ** 2, axis=1))
    wl = np.sum(np.abs(d), axis=1)
    zc = np.sum((win[:, 1:] * win[:, :-1] < 0) & (np.abs(d) > thr), axis=1)
    return np.column_stack([mav, rms, wl, zc]).astype(float)


def zc_threshold(win, y):
    """Ambang ZC dari jendela RILEKS (y == 0) data latih."""
    return ZC_K * float(np.std(np.diff(win[y == 0], axis=1)))


# --------------------------------------------------------------------------
# Regresi logistik: latih (scikit-learn) + persamaan manual
# --------------------------------------------------------------------------
class Model:
    def fit(self, F, y):
        self.mu = F.mean(axis=0)
        self.sd = F.std(axis=0)
        self.sd[self.sd == 0] = 1.0
        Z = (F - self.mu) / self.sd
        self.clf = LogisticRegression(C=1.0, max_iter=1000).fit(Z, y)
        self.b0 = float(self.clf.intercept_[0])
        self.w = self.clf.coef_[0].astype(float)
        return self

    def proba(self, F):
        """P(genggam) dengan persamaan manual: z = b0 + sum w_i (f_i - mu_i)/s_i."""
        z = self.b0 + ((F - self.mu) / self.sd) @ self.w
        return 1.0 / (1.0 + np.exp(-z))

    def check_against_sklearn(self, F):
        p_sk = self.clf.predict_proba((F - self.mu) / self.sd)[:, 1]
        return float(np.max(np.abs(p_sk - self.proba(F))))


def best_mav_threshold(mav, y):
    """Ambang tunggal MAV dengan akurasi terbaik pada data latih."""
    v = np.sort(np.unique(mav))
    cand = (v[:-1] + v[1:]) / 2 if len(v) > 1 else v
    acc = [np.mean((mav > c) == y) for c in cand]
    return float(cand[int(np.argmax(acc))])


def confusion(y, yhat):
    """[[rileks->rileks, rileks->genggam], [genggam->rileks, genggam->genggam]]"""
    return np.array([[np.sum((y == 0) & (yhat == 0)), np.sum((y == 0) & (yhat == 1))],
                     [np.sum((y == 1) & (yhat == 0)), np.sum((y == 1) & (yhat == 1))]])


# --------------------------------------------------------------------------
# Dataset
# --------------------------------------------------------------------------
def load_dataset(data_dir):
    files = sorted(glob.glob(os.path.join(data_dir, "*.csv")))
    W, Y, G, S, SUBJ, SRC = [], [], [], [], [], []
    info = defaultdict(lambda: {"files": 0, "rileks": 0.0, "genggam": 0.0})
    recs = []
    for path in files:
        m = NAME_RE.match(os.path.basename(path))
        if not m:
            print(f"  (dilewati, nama tidak sesuai pola <subjek>_sesi<k>_...): {path}")
            continue
        subj, ses = m["subj"], int(m["ses"])
        raw, lab = T2.load_csv(path)
        y, _ = T2.EMGFilter().process(raw)
        recs.append((path, subj, ses, raw, lab, y))
        key = (subj, ses)
        info[key]["files"] += 1
        for k, (s, e, l) in enumerate(T2.segments(lab)):
            if l not in CLASSES or e - s - TRIM < WIN:
                continue
            info[key][l] += (e - s - TRIM) / FS
            for w0 in range(s + TRIM, e - WIN + 1, STEP):
                W.append(y[w0:w0 + WIN])
                Y.append(CLASSES.index(l))
                G.append(f"{os.path.basename(path)}#{k}")
                S.append(ses)
                SUBJ.append(subj)
                SRC.append(path)
    if not W:
        raise SystemExit(f"Tidak ada data berlabel di {data_dir}. Lihat cara rekam di atas file ini.")
    return (np.array(W), np.array(Y), np.array(G), np.array(S), np.array(SUBJ),
            np.array(SRC), dict(info), recs)


# --------------------------------------------------------------------------
# Plot
# --------------------------------------------------------------------------
def plot_features(F, Y, S, path):
    fig = Figure(figsize=(11, 7))
    axs = fig.subplots(2, 2).ravel()
    for i, name in enumerate(FEATS):
        a = axs[i]
        lo, hi = np.percentile(F[:, i], [0.5, 99.5])
        bins = np.linspace(lo, hi, 40)
        for cls, col in ((0, "tab:blue"), (1, "tab:red")):
            for ses, ls in ((1, "-"), (2, "--")):
                m = (Y == cls) & (S == ses)
                if m.any():
                    a.hist(F[m, i], bins=bins, histtype="step", lw=1.3, ls=ls, color=col,
                           density=True, label=f"{CLASSES[cls]} sesi {ses}")
        a.set_title(name)
        a.grid(alpha=0.3)
    axs[0].legend(fontsize=8)
    fig.suptitle("Tahap 3 - sebaran fitur per kelas (garis penuh = sesi 1, putus-putus = sesi 2)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


def plot_confusions(mats, path):
    fig = Figure(figsize=(4 * len(mats), 3.8))
    axs = np.atleast_1d(fig.subplots(1, len(mats)))
    for a, (title, cm) in zip(axs, mats):
        a.imshow(cm, cmap="Blues")
        for r in range(2):
            for c in range(2):
                a.text(c, r, f"{cm[r, c]}\n({cm[r, c] / max(cm[r].sum(), 1):.0%})",
                       ha="center", va="center",
                       color="white" if cm[r, c] > cm.max() / 2 else "black", fontsize=9)
        a.set_xticks([0, 1], ["rileks", "genggam"])
        a.set_yticks([0, 1], ["rileks", "genggam"])
        a.set_xlabel("prediksi")
        a.set_ylabel("sebenarnya")
        a.set_title(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=150)


def plot_probability(model, thr, rec, path):
    """P(genggam) tiap 50 ms sepanjang satu rekaman (termasuk transisi), seperti tahap 4."""
    p, subj, ses, raw, lab, y = rec
    starts = np.arange(0, len(y) - WIN + 1, STEP)
    win = np.stack([y[s:s + WIN] for s in starts])
    P = model.proba(features(win, thr))
    t = (starts + WIN) / FS                       # waktu keputusan = akhir jendela
    fig = Figure(figsize=(11, 4.5))
    a = fig.subplots(1, 1)
    for s, e, l in T2.segments(lab):
        if l in CLASSES:
            a.axvspan(s / FS, e / FS, color=T2.COLORS[l], alpha=0.10, lw=0)
    a.plot(t, P, "k", lw=1)
    a.axhline(P_GRIP, color="tab:red", ls="--", lw=0.8, label=f"genggam jika P > {P_GRIP}")
    a.axhline(P_RELAX, color="tab:blue", ls="--", lw=0.8, label=f"rileks jika P < {P_RELAX}")
    a.set_ylim(-0.05, 1.05)
    a.set_xlabel("waktu (s)")
    a.set_ylabel("P(genggam)")
    a.legend(fontsize=8, loc="center right")
    a.grid(alpha=0.3)
    fig.suptitle(f"Tahap 3 - P(genggam) per 50 ms: {subj} sesi {ses} ({os.path.basename(p)})")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Tahap 3: fitur + regresi logistik")
    ap.add_argument("--data-dir", default=os.path.join(DATA_DIR, "tahap3"))
    ap.add_argument("--out", default=os.path.join(DATA_DIR, "tahap3"),
                    help="awalan file keluaran (default data/tahap3_*)")
    args = ap.parse_args()

    W, Y, G, S, SUBJ, SRC, info, recs = load_dataset(args.data_dir)
    out = [f"Data: {os.path.relpath(args.data_dir, HERE)}   jendela {WIN / FS * 1000:.0f} ms, "
           f"geser {STEP / FS * 1000:.0f} ms, 1 s transisi dibuang", "",
           "| Subjek | Sesi | File | Rileks tunak (s) | Genggam tunak (s) | Jendela |",
           "|---|---|---|---|---|---|"]
    for (subj, ses), d in sorted(info.items()):
        n = int(np.sum((SUBJ == subj) & (S == ses)))
        out.append(f"| {subj} | {ses} | {d['files']} | {d['rileks']:.1f} | {d['genggam']:.1f} | {n} |")
    subjects = sorted(set(SUBJ))
    req_ok = (len(subjects) >= 2 and all(
        all((s, k) in info and min(info[(s, k)]["rileks"], info[(s, k)]["genggam"]) >= MIN_STEADY_S
            for k in (1, 2)) for s in subjects))
    out.append("")

    tr = S == 1
    if not tr.any():
        raise SystemExit("Belum ada data sesi 1.")

    # ---------- 1) validasi silang berkelompok (sesi 1) ----------
    groups = G[tr]
    n_splits = min(5, len(set(groups)))
    gkf = GroupKFold(n_splits=n_splits)
    Wtr, Ytr = W[tr], Y[tr]
    pred_cv = np.zeros(len(Ytr), int)
    pred_mav = np.zeros(len(Ytr), int)
    fold_acc = []
    for itr, ite in gkf.split(Wtr, Ytr, groups):
        thr = zc_threshold(Wtr[itr], Ytr[itr])
        Fa, Fb = features(Wtr[itr], thr), features(Wtr[ite], thr)
        m = Model().fit(Fa, Ytr[itr])
        pred_cv[ite] = (m.proba(Fb) > 0.5).astype(int)
        pred_mav[ite] = (Fb[:, 0] > best_mav_threshold(Fa[:, 0], Ytr[itr])).astype(int)
        fold_acc.append(np.mean(pred_cv[ite] == Ytr[ite]))
    acc_cv, acc_cv_mav = np.mean(pred_cv == Ytr), np.mean(pred_mav == Ytr)
    cm_cv = confusion(Ytr, pred_cv)

    # ---------- model akhir: seluruh sesi 1 ----------
    thr = zc_threshold(Wtr, Ytr)
    Ftr = features(Wtr, thr)
    model = Model().fit(Ftr, Ytr)
    mav_thr = best_mav_threshold(Ftr[:, 0], Ytr)
    diff_sk = model.check_against_sklearn(Ftr)

    # ---------- 2) uji sesi 2 ----------
    te = S == 2
    acc_s2 = acc_s2_mav = None
    cm_s2 = None
    per_subj = []
    F_all = features(W, thr)
    if te.any():
        P2 = model.proba(F_all[te])
        yhat2 = (P2 > 0.5).astype(int)
        acc_s2 = np.mean(yhat2 == Y[te])
        acc_s2_mav = np.mean((F_all[te, 0] > mav_thr) == Y[te])
        cm_s2 = confusion(Y[te], yhat2)
        unsure = np.mean((P2 > P_RELAX) & (P2 < P_GRIP))
        for subj in subjects:
            mm = te & (SUBJ == subj)
            if mm.any():
                per_subj.append(f"{subj}: {np.mean((model.proba(F_all[mm]) > 0.5) == Y[mm]):.1%}")

    # ---------- persamaan dengan angka ----------
    terms = " ".join(f"{w:+.3f}*({n}-{mu:.3f})/{sd:.3f}"
                     for w, n, mu, sd in zip(model.w, FEATS, model.mu, model.sd))
    out += ["Persamaan hasil latih (seluruh data sesi 1, satuan fitur: ADC; ZC: jumlah):",
            f"  thr ZC = {ZC_K:g} x std(diff) rileks = {thr:.3f} ADC",
            f"  z = {model.b0:+.3f} {terms}",
            "  P(genggam) = 1 / (1 + e^(-z))",
            f"  (selisih maks dengan scikit-learn: {diff_sk:.1e})", "",
            "| Fitur | mu | s | w (terstandar) | Cohen d genggam vs rileks |",
            "|---|---|---|---|---|"]
    for i, n in enumerate(FEATS):
        a, b = Ftr[Ytr == 0, i], Ftr[Ytr == 1, i]
        d = (b.mean() - a.mean()) / np.sqrt((a.var() + b.var()) / 2)
        out.append(f"| {n} | {model.mu[i]:.3f} | {model.sd[i]:.3f} | {model.w[i]:+.3f} | {d:.1f} |")
    corr = np.corrcoef(Ftr.T)
    out += ["", "Korelasi antar-fitur (sesi 1):",
            "      " + " ".join(f"{n:>6}" for n in FEATS)]
    out += [f"{n:>5} " + " ".join(f"{c:6.2f}" for c in corr[i]) for i, n in enumerate(FEATS)]

    out += ["", f"Validasi silang {n_splits}-fold berkelompok per segmen (sesi 1): "
                f"akurasi {acc_cv:.1%} (per fold {', '.join(f'{a:.0%}' for a in fold_acc)})",
            f"  confusion [[rileks->rileks, rileks->genggam], [genggam->rileks, genggam->genggam]] "
            f"= {cm_cv.tolist()}",
            f"  pembanding ambang tunggal MAV: {acc_cv_mav:.1%}"]
    if acc_s2 is not None:
        out += [f"Sesi 2 (elektroda dipasang ulang, model dari sesi 1): akurasi {acc_s2:.1%}  "
                f"[{'; '.join(per_subj)}]",
                f"  confusion = {cm_s2.tolist()}",
                f"  pembanding ambang tunggal MAV ({mav_thr:.3f} ADC): {acc_s2_mav:.1%}",
                f"  jendela dengan 0.4 < P < 0.6 (zona histeresis): {unsure:.1%}"]
    else:
        out.append("Sesi 2: BELUM ADA DATA (rekam ulang setelah elektroda dilepas-pasang).")

    def ok(c):
        return "LULUS" if c else "BELUM"
    out += ["", "Cek target minimum tahap 3:",
            f"  [{ok(req_ok)}] data >= 2 subjek x {MIN_STEADY_S:.0f} s tunak per kelas x 2 sesi "
            f"(subjek: {', '.join(subjects)})",
            f"  [{ok(acc_cv >= CV_TARGET)}] akurasi CV >= {CV_TARGET:.0%}: {acc_cv:.1%}",
            f"  [{ok(acc_s2 is not None and acc_s2 >= S2_TARGET)}] akurasi sesi kedua >= "
            f"{S2_TARGET:.0%}: " + (f"{acc_s2:.1%}" if acc_s2 is not None else "belum ada data")]

    # ---------- simpan ----------
    model_json = {
        "fs": FS, "window": WIN, "step": STEP, "features": FEATS, "zc_thr": thr,
        "mu": model.mu.tolist(), "sd": model.sd.tolist(), "w": model.w.tolist(), "b0": model.b0,
        "p_grip": P_GRIP, "p_relax": P_RELAX, "mav_threshold": mav_thr,
        "filter": {"bandpass_hz": [T2.BP_LO, T2.BP_HI], "bandpass_order": 2 * T2.BP_N,
                   "notch": [[T2.NOTCH_F0, T2.NOTCH_Q], [T2.NOTCH2_F0, T2.NOTCH2_Q]]},
        "trained_on": sorted({os.path.basename(p) for p in SRC[tr]}),
    }
    with open(args.out + "_model.json", "w", encoding="utf-8") as fh:
        json.dump(model_json, fh, indent=2)
    plot_features(F_all, Y, S, args.out + "_fitur.png")
    mats = [(f"CV sesi 1 ({acc_cv:.1%})", cm_cv)]
    if cm_s2 is not None:
        mats.append((f"latih sesi 1 -> uji sesi 2 ({acc_s2:.1%})", cm_s2))
    plot_confusions(mats, args.out + "_confusion.png")
    rec2 = [r for r in recs if r[2] == 2] or recs
    plot_probability(model, thr, rec2[0], args.out + "_probabilitas.png")

    text = "\n".join(out)
    with open(args.out + "_ringkasan.txt", "w", encoding="utf-8") as fh:
        fh.write(text + "\n")
    print(text)
    print(f"\nTersimpan: {args.out}_model.json, _fitur.png, _confusion.png, "
          f"_probabilitas.png, _ringkasan.txt")


if __name__ == "__main__":
    main()
