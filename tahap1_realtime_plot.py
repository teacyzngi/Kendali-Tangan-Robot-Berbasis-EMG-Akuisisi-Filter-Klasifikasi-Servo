#!/usr/bin/env python3
"""
Tahap 1 - Baca sinyal EMG real-time
===================================
Tugas Proyek UTS SIBC 2026 (Tangan Robot Terintegrasi EMG).

Yang dilakukan program ini:
  * membaca "nilai,avg3,clip" dari Arduino (firmware emg_robot_hand.ino: 500 Hz,
    oversampling 16x, 115200 baud); firmware lama "raw,avg" juga masih terbaca
  * menampilkan 3 s terakhir secara real-time:
      - atas  : nilai ADC mentah 0..1023 + garis batas saturasi (0 dan 1023)
      - bawah : sinyal setelah offset otomatis dihapus, dalam mV di pin A0
  * menghitung laju sampel yang benar-benar diterima PC (target >= 490 sampel/s)
  * menghitung jumlah sampel saturasi (nilai tepat 0 atau 1023)
  * merekam data berlabel (rileks / genggam) lalu membuat tabel RMS + rasio
  * notch 50 Hz kausal (default ON, matikan dengan --no-notch): grafik bawah,
    RMS live, dan tabel kedua di ringkasan memakai sinyal setelah notch;
    grafik atas & cek saturasi tetap memakai ADC mentah

Cara pakai:
  python tahap1_realtime_plot.py                  # cari port Arduino otomatis
  python tahap1_realtime_plot.py --port COM3
  python tahap1_realtime_plot.py --demo           # tanpa Arduino (sinyal sintetis)

Tombol (klik dulu jendela plot supaya aktif):
  r = sekarang RILEKS      g = sekarang GENGGAM      n = tanpa label
  s = simpan screenshot 10 s terakhir (PNG)
  q = selesai -> simpan CSV + PNG 10 s terakhir + ringkasan (tabel RMS)

Protokol bukti laporan (screenshot 10 s rileks-genggam-rileks):
  tekan r, rileks ~3 s -> tekan g, genggam kuat ~4 s -> tekan r, rileks ~3 s -> tekan s
  Ulangi beberapa kali untuk tabel RMS yang lebih andal, lalu tekan q.

Catatan perhitungan:
  * Offset otomatis  : median 2 s terakhir (tahan terhadap lonjakan EMG).
  * Skala mV          : V_A0 = raw * 5000 / 1024 mV (ADC 10-bit, Vref 5 V).
                        Ini tegangan di pin A0 (setelah penguatan shield),
                        bukan tegangan di kulit.
  * RMS per kondisi   : tiap segmen dikurangi rata-ratanya sendiri (hapus DC),
                        1 s awal tiap segmen dibuang (waktu transisi otot,
                        ubah dengan --trim), sehingga yang diukur kondisi tunak,
                        lalu digabung: RMS = sqrt(sum(x^2) / N).
"""

import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np
from scipy import signal
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.figure import Figure
from matplotlib.patches import Patch

# --------------------------------------------------------------------------
# Parameter
# --------------------------------------------------------------------------
BAUD         = 115200
FS           = 500                 # Hz, sama dengan SAMPLE_US 2000 di Arduino
ADC_MAX      = 1023
MV_PER_COUNT = 5000.0 / 1024.0     # Arduino Uno, Vref 5 V
WINDOW_S     = 3                   # lebar tampilan real-time
SNAP_S       = 10                  # panjang screenshot bukti
OFFSET_S     = 2                   # panjang jendela estimasi offset
TRIM_S       = 1.0                 # buang awal tiap segmen berlabel (transisi otot);
                                   # terukur: otot butuh ~1 s untuk benar-benar lemas
RATE_TARGET  = 490
RATIO_TARGET = 5.0
NOTCH_F0     = 50.0                # Hz, frekuensi jala-jala PLN
NOTCH_Q      = 20.0                # lebar takik = f0/Q = 2.5 Hz

HERE     = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")

KEY_LABELS = {"r": "rileks", "g": "genggam", "n": ""}
COLORS     = {"rileks": "tab:blue", "genggam": "tab:red"}


# --------------------------------------------------------------------------
# Buffer data bersama (diisi thread pembaca, dibaca oleh plot)
# --------------------------------------------------------------------------
def make_notch(f0=NOTCH_F0, q=NOTCH_Q, fs=FS):
    """IIR notch orde-2 (scipy.signal.iirnotch) dalam bentuk SOS."""
    b, a = signal.iirnotch(f0, q, fs)
    return signal.tf2sos(b, a)


class Buffer:
    def __init__(self, notch_sos=None):
        self.lock = threading.Lock()
        self.raw, self.t, self.lab = [], [], []
        self.clip = []             # jumlah bacaan ADC mentok per sampel
        self.filt = []             # sinyal setelah notch (kausal, per sampel)
        self.sos = notch_sos       # None = tanpa notch
        self.zi = None             # state filter, dibawa antar-paket data
        self.label = ""            # label aktif (diubah oleh tombol)
        self.manual = False        # True setelah pengguna menekan r/g/n
        self.bad = 0               # baris serial yang tidak valid
        self.error = None          # pesan error dari thread pembaca

    def add(self, vals, t, labels=None, clips=None):
        """clips: jumlah bacaan ADC mentok 0/1023 per sampel (dari firmware oversampling).
        Bila None (firmware lama / demo), saturasi = nilai sampel itu sendiri 0 atau 1023."""
        if clips is None:
            clips = [int(v <= 0 or v >= ADC_MAX) for v in vals]
        with self.lock:
            self.raw.extend(vals)
            self.clip.extend(clips)
            self.t.extend([t] * len(vals))
            if labels is None or self.manual:
                self.lab.extend([self.label] * len(vals))
            else:
                self.lab.extend(labels)
            if self.sos is not None:
                v = np.asarray(vals, dtype=float)
                if self.zi is None:      # mulai dari kondisi tunak -> tanpa lonjakan awal
                    self.zi = signal.sosfilt_zi(self.sos) * v[0]
                out, self.zi = signal.sosfilt(self.sos, v, zi=self.zi)
                self.filt.extend(out.tolist())

    def _pack(self, sl):
        raw = np.array(self.raw[sl], dtype=float)
        filt = np.array(self.filt[sl], dtype=float) if self.sos is not None else raw
        return (raw, filt, np.array(self.t[sl], dtype=float), list(self.lab[sl]),
                np.array(self.clip[sl], dtype=int))

    def tail(self, n):
        """(raw, filt, t, label, clip) n sampel terakhir; filt = raw bila tanpa notch."""
        with self.lock:
            return self._pack(slice(-n, None))

    def copy_all(self):
        with self.lock:
            return self._pack(slice(None))


# --------------------------------------------------------------------------
# Sumber data: Arduino atau demo
# --------------------------------------------------------------------------
def find_port():
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        info = f"{p.description} {p.manufacturer} {p.hwid}".lower()
        if any(k in info for k in ("ch340", "arduino", "usb-serial", "1a86", "2341")):
            return p.device
    if len(ports) == 1:
        return ports[0].device
    names = ", ".join(p.device for p in ports) or "(tidak ada)"
    sys.exit(f"Port Arduino tidak ditemukan otomatis. Port tersedia: {names}. "
             f"Pakai --port COMx.")


def parse_lines(lines, buf):
    """Baris "nilai,avg3[,clip]" -> (daftar nilai, daftar clip atau None).
    nilai boleh desimal (firmware oversampling) atau bulat (firmware lama)."""
    vals, clips, has_clip = [], [], True
    for ln in lines:
        s = ln.strip()
        if not s:
            continue
        parts = s.split(b",")
        try:
            v = float(parts[0])
            c = int(parts[2]) if len(parts) >= 3 else None
        except (ValueError, IndexError):
            buf.bad += 1
            continue
        if not 0 <= v <= ADC_MAX:
            buf.bad += 1
            continue
        vals.append(v)
        if c is None:
            has_clip = False
        clips.append(c)
    return vals, (clips if has_clip else None)


def serial_reader(buf, port, baud, stop):
    import serial
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        buf.error = (f"Gagal membuka {port}: {e}\n"
                     f"Tutup Serial Monitor/Plotter Arduino IDE, cek kabel & port.")
        return
    time.sleep(2.0)                 # Arduino reset saat port dibuka
    ser.reset_input_buffer()
    ser.readline()                  # buang baris pertama (mungkin terpotong)
    pending = b""
    try:
        while not stop.is_set():
            data = ser.read(ser.in_waiting or 1)
            if not data:
                continue
            pending += data
            *lines, pending = pending.split(b"\n")
            vals, clips = parse_lines(lines, buf)
            if vals:
                buf.add(vals, time.perf_counter(), clips=clips)
    except serial.SerialException as e:
        buf.error = f"Koneksi serial terputus: {e}"
    finally:
        ser.close()


def demo_reader(buf, stop):
    """Sinyal sintetis: siklus 10 s = rileks 3 s, genggam 4 s, rileks 3 s."""
    rng = np.random.default_rng(0)
    t0, n = time.perf_counter(), 0
    while not stop.is_set():
        target = int((time.perf_counter() - t0) * FS)
        k = target - n
        if k < 10:
            time.sleep(0.005)
            continue
        idx = np.arange(n, n + k)
        ts = idx / FS
        grip = (ts % 10.0 >= 3.0) & (ts % 10.0 < 7.0)
        x = (470
             + 5 * np.sin(2 * np.pi * 0.2 * ts)          # drift pelan
             + 4 * np.sin(2 * np.pi * 50 * ts)           # dengung 50 Hz
             + np.where(grip, 60.0, 4.0) * rng.standard_normal(k))
        x = np.clip(np.round(x), 0, ADC_MAX).astype(int)
        labels = ["genggam" if g else "rileks" for g in grip]
        buf.add(list(x), time.perf_counter(), labels)
        n = target


# --------------------------------------------------------------------------
# Analisis
# --------------------------------------------------------------------------
def segments(labels):
    """Kelompokkan label berurutan -> [(awal, akhir, label), ...]."""
    out, start = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[start]:
            out.append((start, i, labels[start]))
            start = i
    return out


def rms_by_label(raw, labels, trim_s=TRIM_S):
    trim = int(trim_s * FS)
    result = {}
    for name in ("rileks", "genggam"):
        sq, cnt, nseg, lo, hi = 0.0, 0, 0, ADC_MAX, 0
        for s, e, lab in segments(labels):
            if lab != name:
                continue
            x = raw[s + trim:e]
            if len(x) < FS // 2:            # segmen < 0.5 s diabaikan
                continue
            lo, hi = min(lo, x.min()), max(hi, x.max())
            x = x - x.mean()
            sq += float(np.sum(x ** 2))
            cnt += len(x)
            nseg += 1
        if cnt:
            r = np.sqrt(sq / cnt)
            result[name] = dict(seg=nseg, dur=cnt / FS, rms_adc=r,
                                rms_mv=r * MV_PER_COUNT, lo=int(lo), hi=int(hi))
    return result


def rate_stats(t):
    if len(t) < 2 or t[-1] <= t[0]:
        return 0.0, 0.0
    mean = (len(t) - 1) / (t[-1] - t[0])
    counts = np.bincount(np.floor(t - t[0]).astype(int))
    full = counts[1:-1] if len(counts) > 2 else counts   # buang detik pertama/terakhir
    return mean, float(full.min())


def sat_flags(raw, clip=None):
    """True untuk sampel yang mengandung bacaan ADC 0/1023."""
    if clip is not None and len(clip) == len(raw):
        return clip > 0
    return (raw <= 0) | (raw >= ADC_MAX)


def save_snapshot(raw, labels, path, seconds=SNAP_S, filt=None, clip=None):
    """Atas: ADC mentah. Bawah: sinyal - offset (setelah notch bila filt diberikan)."""
    n = int(seconds * FS)
    nsat = int(np.sum(sat_flags(raw, clip)[-n:]))
    raw, labels = raw[-n:], labels[-n:]
    sig = raw if filt is None else filt[-n:]
    x = np.arange(len(raw)) / FS
    off = np.median(sig)

    fig = Figure(figsize=(11, 6.5))
    a1, a2 = fig.subplots(2, 1, sharex=True)
    a1.plot(x, raw, lw=0.6)
    for lim in (0, ADC_MAX):
        a1.axhline(lim, color="r", ls="--", lw=0.8)
    a1.set_ylim(-30, ADC_MAX + 30)
    a1.set_ylabel("ADC mentah (0-1023)")
    a2.plot(x, (sig - off) * MV_PER_COUNT, lw=0.6, color="k")
    a2.set_ylabel("EMG - offset (mV di A0)" if filt is None
                  else f"EMG notch {NOTCH_F0:.0f} Hz (mV)")
    a2.set_xlabel("Waktu (s)")
    for s, e, lab in segments(labels):
        if lab:
            for a in (a1, a2):
                a.axvspan(s / FS, e / FS, color=COLORS[lab], alpha=0.12, lw=0)
    a1.legend(handles=[Patch(color=c, alpha=0.3, label=l) for l, c in COLORS.items()],
              loc="upper right", fontsize=8)
    fig.suptitle(f"Sinyal EMG {len(raw) / FS:.1f} s terakhir  |  "
                 f"offset = {off:.0f} ADC  |  sampel saturasi = {nsat}")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    return path


def rms_table(sig, labels, title, trim_s=TRIM_S):
    """Tabel RMS rileks/genggam -> (baris teks, rasio atau None)."""
    table = rms_by_label(sig, labels, trim_s)
    out = [title,
           "| Kondisi | Segmen | Durasi (s) | RMS (ADC) | RMS (mV di A0) | Min-maks |",
           "|---|---|---|---|---|---|"]
    for name in ("rileks", "genggam"):
        if name in table:
            r = table[name]
            out.append(f"| {name} | {r['seg']} | {r['dur']:.1f} | {r['rms_adc']:.2f} | "
                       f"{r['rms_mv']:.2f} | {r['lo']}-{r['hi']} |")
        else:
            out.append(f"| {name} | 0 | - | - | - | - |")
    ratio = None
    if "rileks" in table and "genggam" in table and table["rileks"]["rms_adc"] > 0:
        ratio = table["genggam"]["rms_adc"] / table["rileks"]["rms_adc"]
        out.append(f"Rasio RMS genggam / rileks = {ratio:.1f}x")
    return out, ratio


def summary_text(raw, t, labels, bad, source, filt=None, clip=None, trim_s=TRIM_S):
    mean_rate, min_rate = rate_stats(t)
    nsat = int(np.sum(sat_flags(raw, clip)))
    sat_detail = (f"{int(clip.sum())} bacaan ADC mentok 0/1023 (firmware oversampling)"
                  if clip is not None and len(clip) == len(raw)
                  else f"{int(np.sum(raw <= 0))} sampel = 0, {int(np.sum(raw >= ADC_MAX))} sampel = 1023")

    out = [f"Sumber data        : {source}",
           f"Jumlah sampel      : {len(raw)}  ({(t[-1] - t[0]):.1f} s)",
           f"Baris tidak valid  : {bad}",
           f"Laju rata-rata     : {mean_rate:.1f} sampel/s",
           f"Laju minimum/detik : {min_rate:.0f} sampel/s",
           f"Saturasi           : {nsat} sampel  ({sat_detail})",
           f"Rentang ADC        : {raw.min():.2f} .. {raw.max():.2f}",
           f"Transisi dibuang   : {trim_s:.2f} s di awal tiap segmen rileks/genggam "
           f"(RMS kondisi tunak)",
           ""]
    rows, ratio = rms_table(raw, labels, "RMS sinyal MENTAH (offset dihapus):", trim_s)
    out += rows
    ratio_n = None
    if filt is not None:
        rows, ratio_n = rms_table(filt, labels,
                                  f"RMS setelah NOTCH {NOTCH_F0:.0f} Hz "
                                  f"(IIR orde-2 kausal, Q={NOTCH_Q:.0f}):", trim_s)
        out += [""] + rows

    def ok(cond):
        return "LULUS" if cond else "BELUM"

    def ratio_line(r, what):
        return (f"  [{ok(r is not None and r >= RATIO_TARGET)}] "
                f"RMS genggam / RMS rileks >= {RATIO_TARGET:.0f}x ({what})"
                + ("" if r is not None else "  (rekam segmen r dan g dulu)"))
    out += ["",
            "Cek target minimum tahap 1:",
            f"  [{ok(nsat == 0)}] Tanpa saturasi (0/1023)",
            ratio_line(ratio, "mentah")]
    if filt is not None:
        out.append(ratio_line(ratio_n, f"setelah notch {NOTCH_F0:.0f} Hz"))
    out += [f"  [{ok(mean_rate >= RATE_TARGET)}] "
            f">= {RATE_TARGET} sampel/s diterima (rata-rata; minimum per detik "
            f"hanya info, bisa turun +-10 karena data datang per paket)"]
    return "\n".join(out)


PROTO_READY_S, PROTO_RELAX_S, PROTO_GRIP_S = 5.0, 3.0, 4.0


def protocol_plan(cycles, relax_s=PROTO_RELAX_S, grip_s=PROTO_GRIP_S):
    """Daftar (detik_mulai, detik_akhir, label) relatif terhadap data pertama."""
    plan, t = [(0.0, PROTO_READY_S, "")], PROTO_READY_S
    for _ in range(cycles):
        plan.append((t, t + relax_s, "rileks"))
        t += relax_s
        plan.append((t, t + grip_s, "genggam"))
        t += grip_s
    plan.append((t, t + relax_s, "rileks"))
    return plan


def protocol_step(plan, elapsed):
    """Kembalikan (label, sisa_detik) atau None jika protokol selesai."""
    for start, end, lab in plan:
        if start <= elapsed < end:
            return lab, end - elapsed
    return None


# --------------------------------------------------------------------------
# Program utama
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Tahap 1: plot EMG real-time")
    ap.add_argument("--port", help="port serial, mis. COM3 (default: otomatis)")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--demo", action="store_true", help="pakai sinyal sintetis")
    ap.add_argument("--duration", type=float, default=0,
                    help="berhenti otomatis setelah N detik (0 = manual, tekan q)")
    ap.add_argument("--protocol", type=int, default=0, metavar="N",
                    help="protokol terpandu: N siklus (rileks 3 s, genggam 4 s), "
                         "diakhiri rileks 3 s; label diisi otomatis lalu selesai sendiri")
    ap.add_argument("--relax", type=float, default=PROTO_RELAX_S,
                    help="durasi RILEKS per siklus protokol (s)")
    ap.add_argument("--grip", type=float, default=PROTO_GRIP_S,
                    help="durasi GENGGAM per siklus protokol (s)")
    ap.add_argument("--name", default="tahap1",
                    help="awalan nama file di data/, mis. tahap3/budi_sesi1 "
                         "-> data/tahap3/budi_sesi1_<tanggal>_<jam>.csv")
    ap.add_argument("--trim", type=float, default=TRIM_S,
                    help="detik transisi yang dibuang di awal tiap segmen untuk tabel RMS")
    ap.add_argument("--no-notch", action="store_true",
                    help=f"matikan notch {NOTCH_F0:.0f} Hz (tampilkan sinyal mentah saja)")
    args = ap.parse_args()
    plan = (protocol_plan(args.protocol, args.relax, args.grip)
            if args.protocol > 0 else None)

    use_notch = not args.no_notch
    buf, stop = Buffer(make_notch() if use_notch else None), threading.Event()
    if args.demo:
        source = "demo (sinyal sintetis)"
        reader = threading.Thread(target=demo_reader, args=(buf, stop), daemon=True)
    else:
        try:
            import serial  # noqa: F401
        except ImportError:
            sys.exit("pyserial belum terpasang: pip install pyserial")
        port = args.port or find_port()
        source = f"{port} @ {args.baud} baud"
        reader = threading.Thread(target=serial_reader,
                                  args=(buf, port, args.baud, stop), daemon=True)
    print(f"Membaca dari {source} ... (r=rileks, g=genggam, n=tanpa label, "
          f"s=screenshot, q=selesai)")
    reader.start()

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"{args.name}_{stamp}")
    os.makedirs(os.path.dirname(base), exist_ok=True)

    # Lepaskan tombol bawaan matplotlib yang bentrok (s=save, g=grid, r=home, q=quit)
    for name in list(plt.rcParams):
        if name.startswith("keymap."):
            plt.rcParams[name] = [k for k in plt.rcParams[name]
                                  if k not in ("r", "g", "n", "s", "q")]

    n_win = WINDOW_S * FS
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    fig.canvas.manager.set_window_title("Tahap 1 - EMG real-time")
    line1, = ax1.plot([], [], lw=0.7)
    for lim in (0, ADC_MAX):
        ax1.axhline(lim, color="r", ls="--", lw=0.8)
    ax1.set_ylim(-30, ADC_MAX + 30)
    ax1.set_ylabel("ADC mentah (0-1023)")
    line2, = ax2.plot([], [], lw=0.7, color="k")
    ax2.set_xlim(-WINDOW_S, 0)
    ax2.set_ylabel(f"EMG notch {NOTCH_F0:.0f} Hz (mV)" if use_notch
                   else "EMG - offset (mV di A0)")
    ax2.set_xlabel("Waktu relatif (s)  [0 = sekarang]")
    info = fig.text(0.01, 0.99, "", va="top", family="monospace", fontsize=9)
    cue = fig.text(0.5, 0.80, "", ha="center", va="center", fontsize=34,
                   weight="bold", alpha=0.85, zorder=10)
    fig.tight_layout(rect=(0, 0, 1, 0.93))

    state = {"t_start": time.perf_counter(), "shots": 0, "ylim": 20.0, "t_data": None}

    def update(_):
        if buf.error:
            info.set_text("ERROR: " + buf.error)
            info.set_color("red")
            return
        raw, filt, t, lab, clip = buf.tail(n_win)
        elapsed = time.perf_counter() - state["t_start"]
        if args.duration and elapsed > args.duration:
            plt.close(fig)
            return
        if len(raw) < 10:
            if elapsed > 5:
                info.set_text("Belum ada data. Pastikan firmware emg_robot_hand.ino "
                              "(115200 baud) sudah di-upload dan port benar.")
                info.set_color("red")
            return

        if plan:
            if state["t_data"] is None:
                state["t_data"] = time.perf_counter()
            step = protocol_step(plan, time.perf_counter() - state["t_data"])
            if step is None:
                plt.close(fig)
                return
            lab_now, left = step
            buf.manual, buf.label = True, lab_now
            cue.set_text(f"{(lab_now or 'SIAP').upper()}  {left:3.1f}")
            cue.set_color(COLORS.get(lab_now, "gray"))

        offset = np.median(filt[-OFFSET_S * FS:])
        y = (filt - offset) * MV_PER_COUNT
        x = (np.arange(len(raw)) - (len(raw) - 1)) / FS
        line1.set_data(x, raw)
        line2.set_data(x, y)

        # skala otomatis: cepat naik, turun pelan supaya tidak berkedip
        peak = max(float(np.max(np.abs(y))) * 1.15, 20.0)
        state["ylim"] = peak if peak > state["ylim"] else 0.97 * state["ylim"] + 0.03 * peak
        ax2.set_ylim(-state["ylim"], state["ylim"])

        now = time.perf_counter()
        span = min(2.0, now - t[0])
        rate = np.sum(t > now - span) / span if span > 0.5 else 0.0
        nsat = int(np.sum(sat_flags(raw, clip)))
        seg = filt[-FS // 2:]
        rms = np.sqrt(np.mean((seg - seg.mean()) ** 2)) * MV_PER_COUNT
        label = (lab[-1] if lab else "") or "-"
        info.set_text(
            f"{source}   label: {label.upper():8s}  laju: {rate:4.0f} sampel/s "
            f"(target >= {RATE_TARGET})   saturasi 3 s: {nsat}   "
            f"notch {NOTCH_F0:.0f} Hz: {'ON' if use_notch else 'OFF'}\n"
            f"offset: {offset:5.0f} ADC   min/maks 3 s: {int(raw.min())}/{int(raw.max())}"
            f"   RMS 0.5 s: {rms:6.1f} mV   |  r=rileks g=genggam n=- s=simpan q=selesai")
        info.set_color("red" if nsat or (span >= 2.0 and rate < RATE_TARGET) else "black")

    def on_key(ev):
        k = (ev.key or "").lower()
        if k in KEY_LABELS:
            buf.manual = True
            buf.label = KEY_LABELS[k]
            print(f"label -> {buf.label or '(tanpa label)'}")
        elif k == "s":
            raw, filt, _, lab, clip = buf.copy_all()
            if len(raw):
                state["shots"] += 1
                path = save_snapshot(raw, lab, f"{base}_shot{state['shots']}.png",
                                     filt=filt if use_notch else None, clip=clip)
                print(f"Screenshot 10 s disimpan: {path}")
        elif k == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841
    plt.show()

    # ---- selesai: simpan data + ringkasan ----
    stop.set()
    reader.join(timeout=2)
    raw, filt, t, lab, clip = buf.copy_all()
    if buf.error:
        print("ERROR:", buf.error)
    if len(raw) < FS:
        sys.exit("Data terlalu sedikit, tidak ada yang disimpan.")

    with open(f"{base}.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sampel", "t_pc_s", "raw", "notch50", "clip", "label"])
        for i, (ti, ri, fi, ci, li) in enumerate(zip(t - t[0], raw, filt, clip, lab)):
            w.writerow([i, f"{ti:.4f}", f"{ri:.2f}", f"{fi:.2f}", int(ci), li])
    save_snapshot(raw, lab, f"{base}_10s.png", filt=filt if use_notch else None, clip=clip)
    text = summary_text(raw, t, lab, buf.bad, source,
                        filt=filt if use_notch else None, clip=clip, trim_s=args.trim)
    with open(f"{base}_ringkasan.txt", "w", encoding="utf-8") as f:
        f.write(text + "\n")
    print("\n" + text)
    print(f"\nTersimpan: {base}.csv, {base}_10s.png, {base}_ringkasan.txt")


if __name__ == "__main__":
    main()
