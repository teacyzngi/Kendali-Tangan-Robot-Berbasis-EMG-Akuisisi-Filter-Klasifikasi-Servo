#!/usr/bin/env python3
"""
Tahap 4 - Keputusan -> servo (real-time)
========================================
Tugas Proyek UTS SIBC 2026.

Jalur real-time (numpy saja; scipy hanya dipakai SEKALI saat start untuk menghitung
koefisien filter tahap 2):
  serial "nilai,avg3,clip,fb" 500 Hz
    -> filter kausal tahap 2 (band-pass 20-150 Hz + notch 50/100 Hz), biquad numpy DF-II-T
    -> tiap 10 sampel (20 ms): jendela 100 sampel (200 ms) -> MAV, RMS, WL, ZC
    -> z = b0 + sum w_i (f_i - mu_i)/s_i ;  P = 1/(1+e^-z)      (model tahap 3, data/tahap3_model.json)
    -> histeresis : h = 1 bila P > 0.6, h = 0 bila P < 0.4, selain itu h tetap
    -> voting asimetris (anti-getar):
         rileks -> genggam bila VOTE_ON keputusan h terakhir semuanya 1   (default 1: cepat)
         genggam -> rileks bila VOTE_OFF keputusan h terakhir semuanya 0  (default 50 = 1000 ms)
         servo minimal menutup HOLD_GRIP (300 ms); setelah membuka dikunci HOLD_RELAX (800 ms)
         karena membuka tangan secara aktif juga memunculkan lonjakan EMG
       Alasan: sinyal genggam meluruh setelah ~1 s walau tangan masih mengepal, dan membuka
       tangan secara aktif juga memunculkan EMG. Uji live pertama (lepas 300 ms) -> 41 gerakan
       salah/2 menit; replay data yang sama dengan lepas 1000 ms -> 1.9/2 menit, p95 tetap
       171 ms. Konsekuensi: tangan robot membuka ~1 s setelah otot dilepas.
    -> kirim "S<sudut>" saat keadaan berubah + keep-alive tiap 250 ms
       (Arduino kembali ke fallback ambang miliknya bila tidak ada perintah > 1 s)

Servo nomor 2: rileks 100 derajat, genggam 120 derajat (firmware membatasi 80..120).
(18 Nov: 120 = menutup; 23 Nov sempat dicoba 80 lalu dikembalikan ke 120; ubah dengan --grip-angle.)

Cara pakai:
  python tahap4_control.py --servo-test             # gerakkan servo pelan 100->120->100 (cek arah)
  python tahap4_control.py                          # kontrol bebas + uji benda (tombol 1/2/3, y/t)
  python tahap4_control.py --protocol 20            # 20 kontraksi terpandu (rileks 3 s, genggam 3 s)
  python tahap4_control.py --protocol 20 --grip-s 2 --relax-s 4   # genggam lebih singkat
                                                    #   -> latensi median/p95 + gerakan salah per 2 menit
  python tahap4_control.py --replay data/tahap3/subjek1_sesi2_*.csv   # uji tanpa Arduino
  python tahap4_control.py --analyze data/tahap4/kontrol_<waktu>       # analisis ulang log

Tombol (jendela aktif): 1/2/3 pilih benda, y = genggam berhasil, t = gagal, q = selesai.

Keluaran di data/tahap4/: kontrol_<waktu>_log.csv (per keputusan), _raw.csv (per sampel),
_benda.csv (uji benda), _ringkasan.txt, _latensi.png
"""

import argparse
import csv
import json
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np

HERE       = os.path.dirname(os.path.abspath(__file__))
DATA_DIR   = os.path.join(HERE, "data")
OUT_DIR    = os.path.join(DATA_DIR, "tahap4")
MODEL_PATH = os.path.join(DATA_DIR, "tahap3_model.json")

BAUD         = 115200
RELAX_ANGLE  = 100
GRIP_ANGLE   = 120      # arah genggam servo nomor 2 (18 Nov: 120 = menutup); ubah dengan --grip-angle
KEEPALIVE_S  = 0.25
DEC_STEP     = 10       # keputusan tiap 10 sampel = 20 ms
MIN_HOLD_S   = 2.0      # uji benda: berhasil bila servo menutup >= 2 s dan benda tidak jatuh
                        # (23 Nov 15:05 diubah dari 3 s atas keputusan kelompok; --min-hold)
WARMUP_S     = 4.0      # Arduino reset saat port dibuka; sinyal beberapa detik pertama belum stabil
                        # (135039: servo menutup di t = 0-2 s; 135940: masih di t = 2.3 s)
                        # -> servo ditahan rileks 4 s (masih di dalam fase SIAP 5 s)
VOTE_ON      = 1
VOTE_OFF_MS  = 1000     # uji live 205941: 300 ms -> 41 gerakan salah/2 mnt; 1000 ms -> 1.9
HOLD_GRIP_MS  = 300    # servo minimal menutup sekian ms
HOLD_RELAX_MS = 800    # setelah membuka, dikunci sekian ms (lonjakan EMG saat membuka tangan);
                       # uji live 210922: 300 ms -> 5.6 gerakan salah/2 mnt, 800 ms -> 0
READY_S      = 5.0
PROTO_RELAX_S, PROTO_GRIP_S = 3.0, 3.0
LATE_S       = 1.0      # toleransi otot terlambat lemas / reaksi terlambat (gerakan salah)
LAT_TARGET_MS, SUCCESS_TARGET, FALSE_TARGET = 400.0, 0.80, 3
SERVO_PWM_MS = 20.0     # pulsa servo diperbarui tiap 20 ms -> jari mulai bergerak <= 20 ms setelah perintah


# --------------------------------------------------------------------------
# Komponen real-time (numpy saja)
# --------------------------------------------------------------------------
class BiquadCascade:
    """Rangkaian biquad Direct Form II transposed:
        y = b0*v + z0 ;  z0 = b1*v - a1*y + z1 ;  z1 = b2*v - a2*y
    """

    def __init__(self, sos, zi_unit):
        self.sos = np.asarray(sos, float)
        self.zi_unit = np.asarray(zi_unit, float)
        self.z = None

    def process(self, x):
        x = np.asarray(x, float)
        if self.z is None:                   # kondisi tunak untuk input konstan x[0]
            self.z = self.zi_unit * x[0]
        out = np.empty_like(x)
        sos, z = self.sos, self.z
        for n, v in enumerate(x):
            for j in range(sos.shape[0]):
                b0, b1, b2, _, a1, a2 = sos[j]
                y = b0 * v + z[j, 0]
                z[j, 0] = b1 * v - a1 * y + z[j, 1]
                z[j, 1] = b2 * v - a2 * y
                v = y
            out[n] = v
        return out


def make_filter():
    """Koefisien rantai tahap 2 (scipy hanya di sini, sekali saat start)."""
    from scipy import signal
    import tahap2_filter as T2
    sos = T2.design()["chain"]
    return BiquadCascade(sos, signal.sosfilt_zi(sos))


class Decider:
    def __init__(self, model, vote_on=VOTE_ON, vote_off_ms=VOTE_OFF_MS,
                 hold_grip_ms=HOLD_GRIP_MS, hold_relax_ms=HOLD_RELAX_MS, dec_ms=DEC_STEP * 2):
        self.mu, self.sd = np.array(model["mu"]), np.array(model["sd"])
        self.w, self.b0 = np.array(model["w"]), float(model["b0"])
        self.thr = float(model["zc_thr"])
        self.p_grip, self.p_relax = model["p_grip"], model["p_relax"]
        self.vote_on = max(1, int(vote_on))
        self.vote_off = max(1, round(vote_off_ms / dec_ms))
        self.hold_grip = round(hold_grip_ms / dec_ms)
        self.hold_relax = round(hold_relax_ms / dec_ms)
        self.c_on = self.c_off = 0
        self.since_switch = 10 ** 9
        self.h = 0
        self.state = 0

    def features(self, win):
        d = np.diff(win)
        return np.array([np.mean(np.abs(win)),                       # MAV
                         np.sqrt(np.mean(win ** 2)),                 # RMS
                         np.sum(np.abs(d)),                          # WL
                         np.sum((win[1:] * win[:-1] < 0) & (np.abs(d) > self.thr))])  # ZC

    def step(self, win):
        f = self.features(win)
        z = self.b0 + ((f - self.mu) / self.sd) @ self.w
        p = 1.0 / (1.0 + np.exp(-z))
        if p > self.p_grip:                      # histeresis
            self.h = 1
        elif p < self.p_relax:
            self.h = 0
        self.c_on = self.c_on + 1 if self.h == 1 else 0     # suara berturut-turut
        self.c_off = self.c_off + 1 if self.h == 0 else 0
        self.since_switch += 1
        if self.state == 0 and self.since_switch >= self.hold_relax and self.c_on >= self.vote_on:
            self.state, self.since_switch = 1, 0
        elif self.state == 1 and self.since_switch >= self.hold_grip and self.c_off >= self.vote_off:
            self.state, self.since_switch = 0, 0
        return p, f


def protocol_status(t, cycles):
    """(label, sisa_detik, nomor_kontraksi) untuk tampilan hitung mundur."""
    if t < READY_S:
        return "siap", READY_S - t, 0
    k = t - READY_S
    period = PROTO_RELAX_S + PROTO_GRIP_S
    idx = int(k // period)
    if idx >= cycles:
        return "rileks", max(0.0, cycles * period + PROTO_RELAX_S - k), cycles
    r = k - idx * period
    if r < PROTO_RELAX_S:
        return "rileks", PROTO_RELAX_S - r, idx + 1
    return "genggam", period - r, idx + 1


def protocol_cue(t, cycles):
    """Label instruksi pada waktu t (detik sejak sampel pertama)."""
    if t < READY_S:
        return ""
    k = t - READY_S
    period = PROTO_RELAX_S + PROTO_GRIP_S
    if k >= cycles * period:
        return "rileks" if k < cycles * period + PROTO_RELAX_S else None
    return "rileks" if (k % period) < PROTO_RELAX_S else "genggam"


# --------------------------------------------------------------------------
# Loop kendali (thread terpisah dari tampilan)
# --------------------------------------------------------------------------
class Controller:
    def __init__(self, model, args):
        self.model, self.args = model, args
        self.win, self.step = int(model["window"]), DEC_STEP
        self.filt = make_filter()
        self.dec = Decider(model, args.vote_on, args.vote_off_ms, args.hold_grip_ms,
                           args.hold_relax_ms)
        self.ybuf = deque(maxlen=self.win)
        self.n = 0
        self.since = 0
        self.raw_rows, self.log_rows, self.benda_rows = [], [], []
        self.n_close = 0               # jumlah servo menutup
        self.last_close_s = 0.0        # lama servo menutup pada genggaman terakhir (s)
        self.close_t0 = None
        # uji benda otomatis: tiap episode servo menutup -> 1 percobaan
        self.auto_benda = bool(getattr(args, "uji_benda", False))
        self.benda_names = [b.strip() for b in args.benda.split(",") if b.strip()][:3]
        self.trials_per = int(getattr(args, "uji_per", 10))
        self.until_ok = int(getattr(args, "sampai_berhasil", 0))   # 0 = jumlah uji tetap
        self.max_per = int(getattr(args, "maks_uji", 30))
        self.benda_done = False
        self.ser = None
        self.last_send = 0.0
        self.angle = RELAX_ANGLE
        self.cue = ""
        self.done = False
        self.error = None
        self.lock = threading.Lock()
        self.view_y = deque(maxlen=5 * 500)
        self.view_p = deque(maxlen=5 * 500 // DEC_STEP)
        self.t0 = None
        self.replay = bool(args.replay)     # replay: waktu keputusan = waktu sampel
        self.silent = bool(getattr(args, "uji_fallback", False))
        self.last_fb = -1

    def current_index(self):
        """Indeks benda yang sedang diuji (== jumlah benda bila semua selesai).
        Mode tetap: tiap benda trials_per percobaan.
        Mode --sampai-berhasil N: pindah benda setelah N berhasil (atau maks_uji percobaan);
        SEMUA percobaan tetap dicatat sehingga persentase = berhasil / percobaan."""
        rows = self.benda_rows
        if not self.until_ok:
            return min(len(rows) // self.trials_per, len(self.benda_names))
        idx = 0
        for name in self.benda_names:
            ok = sum(1 for r in rows if r[1] == name and r[2] == "berhasil")
            tried = sum(1 for r in rows if r[1] == name)
            if ok >= self.until_ok or tried >= self.max_per:
                idx += 1
            else:
                break
        return idx

    def add_trial(self, now):
        """Catat 1 percobaan saat servo membuka. Otomatis 'berhasil' bila servo menutup
        >= MIN_HOLD_S; pengamat menandai GAGAL bila benda jatuh/lolos (tombol)."""
        idx = self.current_index()
        if idx >= len(self.benda_names):
            return
        benda = self.benda_names[idx]
        hold = self.last_close_s
        ok = hold >= MIN_HOLD_S
        self.benda_rows.append([f"{now - self.t0:.2f}", benda, "berhasil" if ok else "gagal",
                                f"{hold:.1f}",
                                f"otomatis: servo menutup {'>=' if ok else '<'} {MIN_HOLD_S:g} s"])
        done = sum(1 for r in self.benda_rows if r[1] == benda)
        ok_n = sum(1 for r in self.benda_rows if r[1] == benda and r[2] == "berhasil")
        print(f"{benda}: uji ke-{done} {self.benda_rows[-1][2]} (servo menutup {hold:.2f} s) "
              f"[{ok_n} berhasil dari {done}]", flush=True)
        if self.current_index() >= len(self.benda_names):
            self.benda_done = True

    # ---- serial ----
    def send(self, angle, now):
        if self.silent:                         # uji fallback: PC tidak mengirim perintah servo
            self.last_send = now
            return
        if self.ser is not None and self.error is None:
            try:
                self.ser.write(f"S{int(angle)}\n".encode("ascii"))
            except Exception as e:                  # USB terputus / Arduino reset
                self.error = (f"Koneksi serial terputus pada t = {now - (self.t0 or now):.1f} s "
                              f"({e}). Cek daya servo (harus dari baterai), GND, kabel USB.")
                self.done = True
        self.last_send = now

    def feed(self, vals, fbs, t_arr, labels=None):
        """Proses satu paket sampel. labels: label dari CSV (mode replay)."""
        y = self.filt.process(vals)
        for i, (v, yy) in enumerate(zip(vals, y)):
            t_s = self.n / 500.0
            cue = labels[i] if labels is not None else (
                protocol_cue(t_s, self.args.protocol) if self.args.protocol else "")
            if cue is None:
                self.done = True
                return
            self.cue = cue
            fb = fbs[i] if fbs is not None else -1
            self.last_fb = fb
            ta = self.n / 500.0 if self.replay else t_arr   # replay: waktu tiba = waktu sampel
            self.raw_rows.append((self.n, ta, v, yy, cue, fb))
            self.ybuf.append(yy)
            self.view_y.append(yy)
            self.n += 1
            self.since += 1
            if self.since >= self.step and len(self.ybuf) == self.win:
                self.since = 0
                prev = self.dec.state
                p, f = self.dec.step(np.fromiter(self.ybuf, float, self.win))
                if self.n < WARMUP_S * 500:            # penguat shield masih menetap setelah reset
                    self.dec.state, self.dec.c_on = 0, 0
                now = time.perf_counter()
                sent = 0
                if self.dec.state != prev:                      # catat episode menutup
                    if self.dec.state == 1:
                        self.n_close += 1
                        self.close_t0 = now
                    elif self.close_t0 is not None:
                        self.last_close_s = now - self.close_t0
                        if self.auto_benda:
                            self.add_trial(now)
                if self.dec.state != prev or now - self.last_send >= KEEPALIVE_S:
                    self.angle = self.args.grip_angle if self.dec.state else RELAX_ANGLE
                    self.send(self.angle, now)
                    sent = 1 if self.dec.state != prev else 2   # 1 = perubahan, 2 = keep-alive
                t_log = (self.n - 1) / 500.0 if self.replay else now - self.t0
                self.log_rows.append((t_log, self.n - 1, ta, p, self.dec.h,
                                      self.dec.state, self.angle, sent, cue, fb, *f))
                self.view_p.append((p, self.dec.state))

    def run_serial(self, port, stop):
        import serial
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.05)
        except serial.SerialException as e:
            self.error = f"Gagal membuka {port}: {e}"
            return
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.ser.readline()
        self.t0 = time.perf_counter()
        self.send(RELAX_ANGLE, self.t0)
        pending = b""
        try:
            while not stop.is_set() and not self.done:
                try:
                    data = self.ser.read(self.ser.in_waiting or 1)
                except Exception as e:                # USB terputus saat membaca
                    self.error = self.error or f"Koneksi serial terputus ({e})."
                    break
                if not data:
                    continue
                t_arr = time.perf_counter() - self.t0
                pending += data
                *lines, pending = pending.split(b"\n")
                vals, fbs = [], []
                for ln in lines:
                    parts = ln.strip().split(b",")
                    try:
                        vals.append(float(parts[0]))
                        fbs.append(int(parts[3]) if len(parts) >= 4 else -1)
                    except (ValueError, IndexError):
                        continue
                if vals:
                    with self.lock:
                        self.feed(vals, fbs, t_arr)
        except Exception as e:                        # jangan sampai thread mati diam-diam
            import traceback
            traceback.print_exc()
            self.error = self.error or f"Error di thread kendali: {e!r}"
        finally:
            self.send(RELAX_ANGLE, time.perf_counter())      # kembalikan ke rileks
            try:
                self.ser.close()
            except Exception:
                pass

    def run_replay(self, path, stop, realtime=True):
        import tahap2_filter as T2
        raw, lab = T2.load_csv(path)
        self.t0 = time.perf_counter()
        for s in range(0, len(raw), 10):
            if stop.is_set() or self.done:
                break
            t_arr = (s + 9) / 500.0               # waktu sampel terakhir paket
            with self.lock:
                self.feed(list(raw[s:s + 10]), None, t_arr, labels=lab[s:s + 10])
            if realtime:
                time.sleep(max(0.0, self.t0 + (s + 10) / 500.0 - time.perf_counter()))
        self.done = True


# --------------------------------------------------------------------------
# Analisis: latensi, gerakan salah, uji benda
# --------------------------------------------------------------------------
def load_logs(base):
    with open(base + "_raw.csv", newline="") as fh:
        raw = list(csv.DictReader(fh))
    with open(base + "_log.csv", newline="") as fh:
        log = list(csv.DictReader(fh))
    benda = []
    if os.path.exists(base + "_benda.csv"):
        with open(base + "_benda.csv", newline="") as fh:
            benda = list(csv.DictReader(fh))
    return raw, log, benda


def cue_segments(cues):
    out, s = [], 0
    for i in range(1, len(cues) + 1):
        if i == len(cues) or cues[i] != cues[s]:
            out.append((s, i, cues[s]))
            s = i
    return out


def onset_index(y, s_cue, e_cue, fs=500):
    """Onset kontraksi: envelope RMS 25 ms melewati baseline + 5 sd (1 s sebelum instruksi)
    selama >= 25 ms. Dicari dari 0.5 s sebelum instruksi sampai akhir segmen genggam."""
    k = 12
    env = np.sqrt(np.convolve(y ** 2, np.ones(2 * k + 1) / (2 * k + 1), mode="same"))
    b0 = max(0, s_cue - fs)
    base = env[b0:max(b0 + 10, s_cue - fs // 10)]
    thr = np.median(base) + 5 * np.std(base)
    lo = max(0, s_cue - fs // 2)
    above = env[lo:e_cue] > thr
    run = 0
    for i, a in enumerate(above):
        run = run + 1 if a else 0
        if run >= fs // 40:                      # 25 ms
            return lo + i - run + 1
    return None


def analyze(base, use_fb=False):
    """use_fb=True: nilai keadaan servo dari detektor FALLBACK Arduino (kolom fb, per sampel),
    dipakai pada uji fallback (PC tidak mengirim perintah)."""
    raw, log, benda = load_logs(base)
    y = np.array([float(r["y"]) for r in raw])
    cues = [r["cue"] for r in raw]
    t_arr = np.array([float(r["t_arr"]) for r in raw])
    if use_fb:
        n_dec = np.array([int(r["n"]) for r in raw])
        t_dec = t_arr                                   # keputusan di Arduino, tanpa jeda PC
        state = np.array([max(int(r["fb"]), 0) for r in raw])
        log = [{"P": "nan"} for _ in raw]
    else:
        n_dec = np.array([int(r["n"]) for r in log])
        t_dec = np.array([float(r["t_pc"]) for r in log])
        state = np.array([int(r["state"]) for r in log])
    trans = [(i, state[i]) for i in range(1, len(state)) if state[i] != state[i - 1]]
    out = [f"Log: {os.path.relpath(base, HERE)}  ({len(raw) / 500:.1f} s, "
           f"{'SUMBER: fallback Arduino (kolom fb), PC tidak mengirim perintah' if use_fb else f'{len(log)} keputusan'}, "
           f"{len(trans)} perubahan keadaan servo)"]

    segs = [sg for sg in cue_segments(cues) if sg[2] in ("rileks", "genggam")]
    lat, png_rows = [], None
    if segs:
        # ---- latensi per kontraksi ----
        for s, e, l in segs:
            if l != "genggam":
                continue
            on = onset_index(y, s, e)
            if on is None:
                continue
            cand = [i for i, st in trans if st == 1 and n_dec[i] >= on
                    and n_dec[i] <= e + LATE_S * 500]
            if not cand:
                continue
            i = cand[0]
            # waktu sampel onset di jam PC = waktu tiba sampel tsb (konservatif: transport ikut terhitung)
            lat.append(((n_dec[i] - on) / 500.0 + (t_dec[i] - t_arr[n_dec[i]])) * 1000 + SERVO_PWM_MS)
        # ---- gerakan salah ----
        ok_idx, wrong = set(), []
        for s, e, l in segs:
            want = 1 if l == "genggam" else 0
            inside = [i for i, st in trans if s <= n_dec[i] < e + LATE_S * 500 and st == want]
            if inside:
                ok_idx.add(inside[0])
        wrong = [i for i, _ in trans if i not in ok_idx]
        dur_min = len(raw) / 500 / 60
        n_grip = sum(1 for sg in segs if sg[2] == "genggam")
        out += [f"Kontraksi terpandu: {n_grip}; latensi terukur: {len(lat)}",
                "Latensi onset EMG -> jari mulai bergerak (termasuk transport serial & "
                f"pembaruan PWM servo {SERVO_PWM_MS:.0f} ms):"]
        if lat:
            la = np.array(lat)
            out.append(f"  median {np.median(la):.0f} ms, p95 {np.percentile(la, 95):.0f} ms, "
                       f"min {la.min():.0f}, maks {la.max():.0f} ms")
        out.append(f"Gerakan salah: {len(wrong)} dalam {dur_min:.1f} menit "
                   f"(= {len(wrong) / dur_min * 2:.1f} per 2 menit); kontraksi tanpa respons: "
                   f"{n_grip - len(ok_idx & {i for i, st in trans if st == 1})}")
        png_rows = (y, cues, n_dec, np.array([float(r["P"]) for r in log]), state, lat)

    # ---- uji benda ----
    succ = None
    if benda:
        out += ["", "| Benda | Uji | Berhasil | Persentase |", "|---|---|---|---|"]
        tot = ok = 0
        for name in sorted({b["benda"] for b in benda}):
            rows = [b for b in benda if b["benda"] == name]
            k = sum(b["hasil"] == "berhasil" for b in rows)
            out.append(f"| {name} | {len(rows)} | {k} | {k / len(rows):.0%} |")
            tot += len(rows)
            ok += k
        succ = ok / tot
        out.append(f"| total | {tot} | {ok} | {succ:.0%} |")

    def ok_(c):
        return "LULUS" if c else "BELUM"
    out += ["", "Cek target minimum tahap 4:"]
    if lat:
        out.append(f"  [{ok_(np.percentile(lat, 95) < LAT_TARGET_MS)}] latensi p95 < 400 ms: "
                   f"{np.percentile(lat, 95):.0f} ms (n = {len(lat)}; target n = 20)")
    if segs:
        rate = len(wrong) / (len(raw) / 500 / 60) * 2
        out.append(f"  [{ok_(rate <= FALSE_TARGET)}] gerakan salah <= 3 per 2 menit: {rate:.1f}")
    if succ is not None:
        out.append(f"  [{ok_(succ >= SUCCESS_TARGET)}] keberhasilan genggam >= 80 %: {succ:.0%}")
    out.append("  [manual] fallback Arduino saat PC diputus: lihat kolom fb di _raw.csv / video")
    text = "\n".join(out)
    with open(base + "_ringkasan.txt", "w", encoding="utf-8") as fh:
        fh.write(text + "\n")
    if png_rows:
        plot_timeline(base + "_latensi.png", *png_rows)
    return text


def plot_timeline(path, y, cues, n_dec, P, state, lat):
    from matplotlib.figure import Figure
    t = np.arange(len(y)) / 500.0
    fig = Figure(figsize=(12, 7))
    a1, a2, a3 = fig.subplots(3, 1, gridspec_kw={"height_ratios": [2, 2, 1.4]})
    for s, e, l in cue_segments(cues):
        if l in ("rileks", "genggam"):
            for a in (a1, a2):
                a.axvspan(s / 500, e / 500, color="tab:red" if l == "genggam" else "tab:blue",
                          alpha=0.08, lw=0)
    a1.plot(t, y, lw=0.4, color="k")
    a1.set_ylabel("EMG terfilter (ADC)")
    a2.plot(n_dec / 500, P, lw=0.8, color="0.4", label="P(genggam)")
    a2.step(n_dec / 500, state, where="post", lw=1.4, color="tab:red", label="keadaan servo")
    a2.axhline(0.6, ls="--", lw=0.6, color="tab:red")
    a2.axhline(0.4, ls="--", lw=0.6, color="tab:blue")
    a2.set_ylabel("P / keadaan")
    a2.set_xlabel("waktu (s)")
    a2.legend(fontsize=8, loc="upper right")
    a2.sharex(a1)
    if lat:
        a3.hist(lat, bins=15, color="tab:orange")
        a3.axvline(np.median(lat), color="k", lw=1, label=f"median {np.median(lat):.0f} ms")
        a3.axvline(np.percentile(lat, 95), color="r", lw=1, ls="--",
                   label=f"p95 {np.percentile(lat, 95):.0f} ms")
        a3.axvline(LAT_TARGET_MS, color="r", lw=0.6, ls=":", label="target 400 ms")
        a3.set_xlabel("latensi onset EMG -> jari mulai bergerak (ms)")
        a3.legend(fontsize=8)
    fig.suptitle("Tahap 4 - kontrol real-time")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


# --------------------------------------------------------------------------
def save_logs(ctrl, base):
    with open(base + "_raw.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["n", "t_arr", "raw", "y", "cue", "fb"])
        for r in ctrl.raw_rows:
            w.writerow([r[0], f"{r[1]:.4f}", f"{r[2]:.2f}", f"{r[3]:.4f}", r[4], r[5]])
    with open(base + "_log.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_pc", "n", "t_arr", "P", "h", "state", "angle", "sent", "cue", "fb",
                    "MAV", "RMS", "WL", "ZC"])
        for r in ctrl.log_rows:
            w.writerow([f"{r[0]:.4f}", r[1], f"{r[2]:.4f}", f"{r[3]:.4f}", *r[4:10],
                        *(f"{v:.4f}" for v in r[10:])])
    if ctrl.benda_rows:
        with open(base + "_benda.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t_pc", "benda", "hasil", "servo_menutup_s", "keterangan"])
            w.writerows(ctrl.benda_rows)


def servo_test(port, grip):
    import serial
    ser = serial.Serial(port, BAUD, timeout=0.1)
    time.sleep(2.0)
    print(f"Servo ke {RELAX_ANGLE} (rileks) lalu pelan ke {grip} dan kembali. "
          "Amati: jari MENUTUP atau MEMBUKA?")
    step = 5 if grip > RELAX_ANGLE else -5
    seq = ([RELAX_ANGLE] * 3 + list(range(RELAX_ANGLE, grip + step, step)) + [grip, grip]
           + list(range(grip, RELAX_ANGLE - step, -step)) + [RELAX_ANGLE])
    for a in seq:
        ser.write(f"S{a}\n".encode())
        print(f"  S{a}")
        time.sleep(0.8)
    ser.close()


def main():
    global PROTO_RELAX_S, PROTO_GRIP_S, MIN_HOLD_S    # bisa diubah lewat opsi
    ap = argparse.ArgumentParser(description="Tahap 4: keputusan -> servo")
    ap.add_argument("--port", help="port serial (default: otomatis)")
    ap.add_argument("--model", default=MODEL_PATH)
    ap.add_argument("--protocol", type=int, default=0, metavar="N",
                    help="N kontraksi terpandu (default rileks 3 s, genggam 3 s)")
    ap.add_argument("--grip-s", type=float, default=PROTO_GRIP_S,
                    help="lama fase GENGGAM tiap kontraksi pada protokol (s)")
    ap.add_argument("--relax-s", type=float, default=PROTO_RELAX_S,
                    help="lama fase RILEKS tiap kontraksi pada protokol (s)")
    ap.add_argument("--replay", help="CSV rekaman tahap 1/3 (tanpa Arduino)")
    ap.add_argument("--fast", action="store_true", help="replay secepat mungkin")
    ap.add_argument("--analyze", help="analisis ulang log (awalan file, tanpa _log.csv)")
    ap.add_argument("--servo-test", action="store_true")
    ap.add_argument("--uji-fallback", action="store_true",
                    help="PC TIDAK mengirim perintah servo (Arduino masuk fallback); keadaan "
                         "fallback (kolom fb) direkam dan dianalisis seperti uji protokol")
    ap.add_argument("--grip-angle", type=int, default=GRIP_ANGLE, choices=range(80, 121),
                    metavar="80..120", help="sudut servo saat genggam (rileks = 100)")
    ap.add_argument("--vote-on", type=int, default=VOTE_ON,
                    help="suara berturut-turut untuk masuk GENGGAM (1 suara = 20 ms)")
    ap.add_argument("--vote-off-ms", type=float, default=VOTE_OFF_MS,
                    help="lama semua suara rileks sebelum servo dilepas (ms)")
    ap.add_argument("--hold-grip-ms", type=float, default=HOLD_GRIP_MS,
                    help="servo minimal menutup sekian ms")
    ap.add_argument("--hold-relax-ms", type=float, default=HOLD_RELAX_MS,
                    help="setelah membuka, servo dikunci sekian ms sebelum boleh menutup lagi")
    ap.add_argument("--benda", default="benda1,benda2,benda3", help="nama 3 benda uji")
    ap.add_argument("--uji-benda", action="store_true",
                    help="uji benda otomatis: tiap servo menutup->membuka = 1 percobaan; berhasil "
                         "bila servo menutup >= 3 s, pengamat klik GAGAL bila benda jatuh")
    ap.add_argument("--uji-per", type=int, default=10, help="percobaan per benda")
    ap.add_argument("--sampai-berhasil", type=int, default=0, metavar="N",
                    help="pindah benda setelah N percobaan berhasil (0 = jumlah uji tetap); "
                         "semua percobaan tetap dicatat, persentase = berhasil/percobaan")
    ap.add_argument("--maks-uji", type=int, default=30,
                    help="batas percobaan per benda pada mode --sampai-berhasil")
    ap.add_argument("--min-hold", type=float, default=MIN_HOLD_S,
                    help="uji benda: berhasil bila servo menutup minimal sekian detik")
    ap.add_argument("--no-gui", action="store_true")
    args = ap.parse_args()
    PROTO_RELAX_S, PROTO_GRIP_S = args.relax_s, args.grip_s   # dipakai protocol_cue / _status
    MIN_HOLD_S = args.min_hold

    if args.analyze:
        print(analyze(args.analyze, use_fb=args.uji_fallback))
        return
    port = args.port
    if not args.replay and not port:
        import tahap1_realtime_plot as T1
        port = T1.find_port()
    if args.servo_test:
        servo_test(port, args.grip_angle)
        return

    with open(args.model, encoding="utf-8") as fh:
        model = json.load(fh)
    ctrl = Controller(model, args)
    stop = threading.Event()
    if args.replay:
        th = threading.Thread(target=ctrl.run_replay, args=(args.replay, stop, not args.fast),
                              daemon=True)
    else:
        th = threading.Thread(target=ctrl.run_serial, args=(port, stop), daemon=True)
    os.makedirs(OUT_DIR, exist_ok=True)
    tag = "replay" if args.replay else "kontrol"
    base = os.path.join(OUT_DIR, f"{tag}_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    th.start()


    if args.no_gui or args.fast:
        while th.is_alive():
            time.sleep(0.1)
    else:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        for name in list(plt.rcParams):
            if name.startswith("keymap."):
                plt.rcParams[name] = [k for k in plt.rcParams[name]
                                      if k not in ("1", "2", "3", "y", "t", "q")]
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6))
        fig.canvas.manager.set_window_title("Tahap 4 - kontrol servo")
        l1, = a1.plot([], [], lw=0.6, color="k")
        a1.set_xlim(-5, 0)
        a1.set_ylabel("EMG terfilter (ADC)")
        l2, = a2.plot([], [], lw=1, color="0.4")
        l3, = a2.step([], [], where="post", lw=1.6, color="tab:red")
        a2.axhline(0.6, ls="--", lw=0.6, color="tab:red")
        a2.axhline(0.4, ls="--", lw=0.6, color="tab:blue")
        a2.set_xlim(-5, 0)
        a2.set_ylim(-0.05, 1.05)
        a2.set_ylabel("P(genggam) / keadaan")
        big = fig.text(0.5, 0.94, "", ha="center", fontsize=30, weight="bold")
        servo_txt = fig.text(0.5, 0.895, "", ha="center", fontsize=13)
        benda_mode = ctrl.auto_benda
        info = fig.text(0.01, 0.185 if benda_mode else 0.005, "", fontsize=9, family="monospace")
        fig.tight_layout(rect=(0, 0.21 if benda_mode else 0.03, 1, 0.88))

        widgets = []                                   # simpan referensi agar tombol tetap hidup
        if benda_mode:                                 # tombol mouse: tidak butuh fokus keyboard
            from matplotlib.widgets import Button

            def mark_fail(_):
                """Pengamat: benda jatuh/lolos pada percobaan terakhir."""
                if not ctrl.benda_rows:
                    print("[GAGAL] belum ada percobaan", flush=True)
                    return
                r = ctrl.benda_rows[-1]
                r[2], r[4] = "gagal", "ditandai pengamat: benda jatuh/lolos"
                ctrl.benda_done = ctrl.current_index() >= len(ctrl.benda_names)
                print(f"{r[1]}: percobaan terakhir ditandai GAGAL oleh pengamat", flush=True)

            b_ng = Button(fig.add_axes([0.25, 0.03, 0.45, 0.12]),
                          "GAGAL (benda jatuh pada percobaan terakhir)",
                          color="#f5c6c6", hovercolor="#e49a9a")
            b_q = Button(fig.add_axes([0.76, 0.03, 0.2, 0.12]), "SELESAI")
            b_ng.on_clicked(mark_fail)

            def finish(_):
                print("[tutup] tombol SELESAI", flush=True)
                plt.close(fig)
            b_q.on_clicked(finish)
            widgets += [b_ng, b_q]

        def update(_):
            if ctrl.error:
                big.set_text("ERROR")
                info.set_text(ctrl.error)
                return
            if ctrl.done or not th.is_alive() or ctrl.benda_done:
                print(f"[tutup] otomatis: selesai={ctrl.done}, uji_benda_selesai={ctrl.benda_done}, "
                      f"thread_hidup={th.is_alive()}, error={ctrl.error}, "
                      f"data={ctrl.n / 500:.1f} s", flush=True)
                plt.close(fig)
                return
            with ctrl.lock:
                yv = np.array(ctrl.view_y)
                pv = np.array(ctrl.view_p)
            if len(yv):
                l1.set_data((np.arange(len(yv)) - len(yv)) / 500, yv)
                lim = max(2.0, np.percentile(np.abs(yv), 99.5) * 1.3)
                a1.set_ylim(-lim, lim)
            if len(pv):
                tt = (np.arange(len(pv)) - len(pv)) * DEC_STEP / 500
                l2.set_data(tt, pv[:, 0])
                l3.set_data(tt, pv[:, 1])
            st = "MENUTUP" if ctrl.dec.state else "terbuka"
            if args.protocol:                     # instruksi besar + hitung mundur
                cue, left, k = protocol_status(ctrl.n / 500.0, args.protocol)
                nxt = {"siap": "rileks", "rileks": "genggam", "genggam": "rileks"}[cue]
                big.set_text(f"SEKARANG: {cue.upper()}")
                servo_txt.set_text(f"sisa {left:3.1f} s  ->  berikutnya: {nxt}     "
                                   f"(kontraksi {k}/{args.protocol})" +
                                   (f"   |  PC DIAM - servo oleh fallback Arduino: "
                                    f"{'MENUTUP' if ctrl.last_fb == 1 else 'terbuka'}"
                                    if ctrl.silent else ""))
                big.set_color({"genggam": "tab:red", "rileks": "tab:blue"}.get(cue, "gray"))
            elif benda_mode:
                cur = ctrl.benda_names[min(ctrl.current_index(), len(ctrl.benda_names) - 1)]
                tried = sum(1 for r in ctrl.benda_rows if r[1] == cur)
                ok_n = sum(1 for r in ctrl.benda_rows if r[1] == cur and r[2] == "berhasil")
                held = (time.perf_counter() - ctrl.close_t0
                        if ctrl.dec.state == 1 and ctrl.close_t0 else 0.0)
                if ctrl.until_ok:
                    big.set_text(f"{cur.upper()}  -  berhasil {ok_n}/{ctrl.until_ok} "
                                 f"(percobaan ke-{tried + 1})")
                else:
                    big.set_text(f"{cur.upper()}  -  percobaan {tried + 1}/{ctrl.trials_per}")
                big.set_color("tab:red" if ctrl.dec.state else "tab:blue")
                servo_txt.set_text(f"servo {st}" + (f"  {held:3.1f} s (berhasil bila >= "
                                                   f"{MIN_HOLD_S:.0f} s)" if ctrl.dec.state else ""))
            else:
                big.set_text(f"servo {st}")
                big.set_color("tab:red" if ctrl.dec.state else "tab:blue")
                servo_txt.set_text(f"servo: {st} ({ctrl.angle}°)   P(genggam) = "
                                   f"{pv[-1, 0] if len(pv) else 0:.2f}")
            if benda_mode:
                nb = {b: [0, 0] for b in ctrl.benda_names}
                for _, b, h, *_ in ctrl.benda_rows:
                    nb[b][0] += 1
                    nb[b][1] += h == "berhasil"
                last = ctrl.benda_rows[-1] if ctrl.benda_rows else None
                info.set_text("  ".join(f"{b}: {s}/{n}" for b, (n, s) in nb.items()) +
                              (f"   | terakhir: {last[1]} {last[2]} ({last[3]} s)" if last else ""))

        def on_key(ev):
            print(f"[tombol] {ev.key!r} pada data {ctrl.n / 500:.1f} s", flush=True)
            k = (ev.key or "").lower()
            if k == "q":
                print("[tutup] tombol q", flush=True)
                plt.close(fig)

        fig.canvas.mpl_connect("key_press_event", on_key)
        fig.canvas.mpl_connect("close_event", lambda ev: print(
            f"[tutup] jendela tertutup (close_event) pada data {ctrl.n / 500:.1f} s", flush=True))
        anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841
        plt.show()

    stop.set()
    th.join(timeout=3)
    if ctrl.error:
        print("ERROR: " + ctrl.error)
    if not ctrl.raw_rows:
        sys.exit("Tidak ada data.")
    save_logs(ctrl, base)
    print(analyze(base, use_fb=args.uji_fallback))
    print(f"\nTersimpan: {base}_log.csv (kontrol log), _raw.csv, "
          f"{'_benda.csv, ' if ctrl.benda_rows else ''}_ringkasan.txt, _latensi.png")


if __name__ == "__main__":
    main()
