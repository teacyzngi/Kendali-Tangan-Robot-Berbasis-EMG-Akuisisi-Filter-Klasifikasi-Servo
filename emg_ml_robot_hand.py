#!/usr/bin/env python3
"""
EMG -> Machine Learning -> Tangan Robot (Arduino + Python)
===========================================================
Contoh program untuk kuliah Sistem Instrumentasi Biomedis Cerdas (SIBC).

Alur kerja (3 tahap):
  1) record : rekam data EMG berlabel dari Arduino ke file CSV
  2) train  : ekstraksi fitur time-domain + latih classifier (Random Forest)
  3) run    : klasifikasi real-time dan kirim sudut servo ke Arduino

Contoh penggunaan:
  pip install pyserial numpy pandas scikit-learn joblib

  python emg_ml_robot_hand.py record --port COM3 --label relax --duration 20
  python emg_ml_robot_hand.py record --port COM3 --label grip  --duration 20
  python emg_ml_robot_hand.py train
  python emg_ml_robot_hand.py run --port COM3

Ganti COM3 dengan /dev/ttyACM0 atau /dev/ttyUSB0 di Linux/Mac.
Label bisa ditambah (mis. "open", "pinch") lalu petakan sudutnya lewat --angles.

Protokol serial (harus sama dengan sketch emg_robot_hand.ino):
  Arduino -> PC : "raw,avg,clip\\n" pada 500 Hz (raw = rata-rata 16 bacaan ADC, 2 desimal)
  PC -> Arduino : "S<sudut>\\n" contoh "S70\\n"
"""

import argparse
import glob
import os
import sys
import time
from collections import Counter, deque
from datetime import datetime

import numpy as np
import pandas as pd

# --------------------------------------------------------------------------
# Parameter umum
# --------------------------------------------------------------------------
BAUD        = 115200
FS          = 500          # Hz, sama dengan SAMPLE_US di Arduino
WIN_SAMPLES = 100          # 200 ms jendela analisis
STEP        = 50           # 100 ms geser jendela (overlap 50 %)
DATA_DIR    = "data"
MODEL_PATH  = "emg_model.joblib"
DEFAULT_ANGLES = {"relax": 45, "grip": 70}   # label -> sudut servo

FEATURE_NAMES = ["MAV", "RMS", "WL", "ZC", "SSC", "WAMP", "VAR", "MAX"]


# --------------------------------------------------------------------------
# Komunikasi serial
# --------------------------------------------------------------------------
def open_serial(port):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial belum terpasang: pip install pyserial")
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2.0)             # tunggu Arduino reset setelah port dibuka
    ser.reset_input_buffer()
    return ser


def read_sample(ser):
    """Kembalikan (raw, avg) atau None jika baris tidak valid.
    raw bisa desimal (firmware oversampling "511.25,511,0") atau bulat (firmware lama)."""
    line = ser.readline().decode("ascii", errors="ignore").strip()
    if not line:
        return None
    parts = line.split(",")
    try:
        return float(parts[0]), float(parts[1])
    except (ValueError, IndexError):
        return None


def send_angle(ser, angle):
    ser.write(f"S{int(angle)}\n".encode("ascii"))


# --------------------------------------------------------------------------
# Ekstraksi fitur time-domain (fitur EMG klasik: Hudgins dkk.)
# --------------------------------------------------------------------------
def extract_features(x, zc_thr=5.0, wamp_thr=20.0):
    x = np.asarray(x, dtype=float)
    x = x - x.mean()                            # hilangkan offset DC
    dx = np.diff(x)

    mav  = np.mean(np.abs(x))                                  # Mean Absolute Value
    rms  = np.sqrt(np.mean(x ** 2))                            # Root Mean Square
    wl   = np.sum(np.abs(dx))                                  # Waveform Length
    zc   = np.sum((x[:-1] * x[1:] < 0) &                       # Zero Crossing
                  (np.abs(x[:-1] - x[1:]) > zc_thr))
    ssc  = np.sum(((x[1:-1] - x[:-2]) * (x[1:-1] - x[2:]) > 0) &   # Slope Sign Change
                  (np.abs(x[1:-1] - x[:-2]) > zc_thr))
    wamp = np.sum(np.abs(dx) > wamp_thr)                       # Willison Amplitude
    var  = np.var(x)
    mx   = np.max(np.abs(x))
    return np.array([mav, rms, wl, zc, ssc, wamp, var, mx])


def windows_from_signal(sig, win=WIN_SAMPLES, step=STEP):
    """Potong sinyal 1-D menjadi jendela overlap -> matriks fitur."""
    feats = []
    for start in range(0, len(sig) - win + 1, step):
        feats.append(extract_features(sig[start:start + win]))
    return np.array(feats)


# --------------------------------------------------------------------------
# Tahap 1: rekam data berlabel
# --------------------------------------------------------------------------
def cmd_record(args):
    os.makedirs(DATA_DIR, exist_ok=True)
    ser = open_serial(args.port)
    n_target = int(args.duration * FS)
    print(f"Siapkan gerakan '{args.label}'. Mulai dalam 3 detik...")
    time.sleep(3)
    ser.reset_input_buffer()
    print(f"Merekam {args.duration} s ({n_target} sampel)...")

    rows = []
    t0 = time.time()
    while len(rows) < n_target:
        s = read_sample(ser)
        if s is None:
            continue
        rows.append((time.time() - t0, s[0], s[1], args.label))
        if len(rows) % FS == 0:
            print(f"  {len(rows) // FS} s  raw={s[0]:7.2f}", end="\r")
    ser.close()

    fname = os.path.join(DATA_DIR,
                         f"{args.label}_{datetime.now():%Y%m%d_%H%M%S}.csv")
    pd.DataFrame(rows, columns=["t", "raw", "avg", "label"]).to_csv(fname, index=False)
    print(f"\nTersimpan: {fname}")


# --------------------------------------------------------------------------
# Tahap 2: latih model
# --------------------------------------------------------------------------
def cmd_train(args):
    from joblib import dump
    from sklearn.ensemble import RandomForestClassifier
    from sklearn.metrics import classification_report, confusion_matrix
    from sklearn.model_selection import StratifiedKFold, cross_val_predict
    from sklearn.pipeline import make_pipeline
    from sklearn.preprocessing import StandardScaler

    files = sorted(glob.glob(os.path.join(DATA_DIR, "*.csv")))
    if not files:
        sys.exit(f"Tidak ada CSV di folder '{DATA_DIR}'. Jalankan mode record dulu.")

    X, y = [], []
    for f in files:
        df = pd.read_csv(f)
        label = str(df["label"].iloc[0])
        F = windows_from_signal(df["raw"].values)
        X.append(F)
        y += [label] * len(F)
        print(f"{os.path.basename(f):40s} label={label:8s} jendela={len(F)}")
    X = np.vstack(X)
    y = np.array(y)
    print(f"\nTotal jendela: {len(y)}  fitur: {X.shape[1]}  kelas: {sorted(set(y))}")

    model = make_pipeline(
        StandardScaler(),
        RandomForestClassifier(n_estimators=200, random_state=0)
    )

    # Validasi silang 5-fold sebelum melatih model final
    cv = StratifiedKFold(n_splits=5, shuffle=True, random_state=0)
    y_pred = cross_val_predict(model, X, y, cv=cv)
    print("\n=== Hasil validasi silang (5-fold) ===")
    print(classification_report(y, y_pred, digits=3))
    print("Confusion matrix (baris = label sebenarnya):")
    print(confusion_matrix(y, y_pred, labels=sorted(set(y))))

    model.fit(X, y)
    rf = model.named_steps["randomforestclassifier"]
    print("\nPentingnya fitur:")
    for name, imp in sorted(zip(FEATURE_NAMES, rf.feature_importances_),
                            key=lambda p: -p[1]):
        print(f"  {name:5s} {imp:.3f}")

    dump({"model": model, "fs": FS, "win": WIN_SAMPLES, "step": STEP,
          "features": FEATURE_NAMES}, MODEL_PATH)
    print(f"\nModel tersimpan: {MODEL_PATH}")


# --------------------------------------------------------------------------
# Tahap 3: kontrol tangan robot real-time
# --------------------------------------------------------------------------
def parse_angles(s):
    angles = dict(DEFAULT_ANGLES)
    if s:
        for item in s.split(","):
            k, v = item.split("=")
            angles[k.strip()] = int(v)
    return angles


def cmd_run(args):
    from joblib import load

    bundle = load(MODEL_PATH)
    model  = bundle["model"]
    win, step = bundle["win"], bundle["step"]
    angles = parse_angles(args.angles)
    print(f"Peta label -> sudut: {angles}")

    ser = open_serial(args.port)
    buf   = deque(maxlen=win)          # buffer sinyal terbaru
    votes = deque(maxlen=args.smooth)  # mayoritas beberapa prediksi terakhir
    new_samples = 0
    last_label = None
    print("Mulai kontrol real-time. Tekan Ctrl+C untuk berhenti.")

    try:
        while True:
            s = read_sample(ser)
            if s is None:
                continue
            buf.append(s[0])
            new_samples += 1

            if len(buf) == win and new_samples >= step:
                new_samples = 0
                feat  = extract_features(np.array(buf)).reshape(1, -1)
                proba = model.predict_proba(feat)[0]
                pred  = model.classes_[np.argmax(proba)]
                votes.append(pred)
                label = Counter(votes).most_common(1)[0][0]

                angle = angles.get(label, DEFAULT_ANGLES["relax"])
                send_angle(ser, angle)     # kirim tiap jendela: juga "heartbeat" ke Arduino

                if label != last_label:
                    print(f"[{time.strftime('%H:%M:%S')}] {label:8s} "
                          f"(p={proba.max():.2f}) -> servo {angle}°")
                    last_label = label
    except KeyboardInterrupt:
        pass
    finally:
        send_angle(ser, DEFAULT_ANGLES["relax"])
        ser.close()
        print("\nSelesai.")


# --------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("record", help="rekam data EMG berlabel ke CSV")
    r.add_argument("--port", required=True)
    r.add_argument("--label", required=True, help="mis. relax / grip / open")
    r.add_argument("--duration", type=float, default=20, help="detik")
    r.set_defaults(func=cmd_record)

    t = sub.add_parser("train", help="latih model dari CSV di folder data/")
    t.set_defaults(func=cmd_train)

    u = sub.add_parser("run", help="klasifikasi real-time & kontrol servo")
    u.add_argument("--port", required=True)
    u.add_argument("--angles", default="",
                   help='peta label ke sudut, mis. "relax=45,grip=70,open=20"')
    u.add_argument("--smooth", type=int, default=3,
                   help="jumlah prediksi untuk voting mayoritas")
    u.set_defaults(func=cmd_run)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
