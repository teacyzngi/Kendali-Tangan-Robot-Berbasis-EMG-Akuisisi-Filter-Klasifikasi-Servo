# Tangan Robot Terintegrasi EMG — Proyek UTS SIBC 2026

Rantai lengkap otot → aktuator: sinyal EMG lengan bawah dibaca Arduino, ditampilkan
real-time di Python, difilter, diubah menjadi fitur, diklasifikasi (rileks / genggam),
lalu menggerakkan jari tangan robot (1 servo: 45° = terbuka, 70° = menggenggam).

| Tahap | File | Status |
|---|---|---|
| 1. Baca sinyal EMG real-time | `tahap1_realtime_plot.py`, `emg_robot_hand/emg_robot_hand.ino` | selesai |
| 2. Filter digital | `tahap2_filter.py` | selesai |
| 3. Persamaan & learning | `tahap3_learning.py` | selesai |
| 4. Keputusan → servo | `tahap4_control.py`, `.ino` | belum |

## Struktur folder

```
emg_robot_hand/emg_robot_hand.ino   firmware Arduino (sampling 500 Hz + oversampling 8x, servo)
tahap1_realtime_plot.py             tahap 1: plot real-time, rekam berlabel, tabel RMS
tahap2_filter.py                    tahap 2: rantai filter kausal, Bode, spektrum, envelope
tahap3_learning.py                  tahap 3: fitur MAV/RMS/WL/ZC + regresi logistik, validasi
emg_ml_robot_hand.py                program acuan ML (record / train / run)
tes_serial_plotter/                 sketch tes Serial Plotter dari modul (9600 baud)
data/                               rekaman: CSV, screenshot 10 s (PNG), ringkasan (TXT)
LOGBOOK.md                          catatan kerja harian
```

## Kebutuhan

- Arduino Uno + Biofeedback EKG/EMG Shield, 3 elektroda, tangan robot 1 servo, baterai 4×AA
- Python 3.10+:

```
pip install pyserial numpy scipy matplotlib
pip install pandas scikit-learn joblib      # untuk emg_ml_robot_hand.py
```

## Rangkaian

| Komponen | Sambungan |
|---|---|
| Shield EMG | ditumpuk di atas Arduino; output ke **A0** (jumper ANI_SEL = 1) |
| Jumper shield | REF_E terpasang, 3.3V/5V di 5V, D4/D9 di D9, ANI_SEL di 1 |
| Elektroda | merah: pusat otot fleksor lengan bawah; hijau: ujung otot dekat pergelangan; kuning: lengan atas (referensi) |
| Servo data | pin digital **9** (servo nomor 2: posisi awal 100°, dibatasi 80–120° di firmware) |
| Servo VCC / GND | + / − baterai 4×AA (bukan 5V Arduino) |
| GND Arduino | disatukan dengan − baterai |

Servo jangan digerakkan lebih dari ±20° dari posisi awalnya (tabel di modul).

## Upload firmware

Arduino IDE: buka `emg_robot_hand/emg_robot_hand.ino`, pilih board **Arduino Uno** dan port, klik Upload.

Atau dengan arduino-cli bawaan Arduino IDE (Windows):

```
"%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --upload -p COM4 --fqbn arduino:avr:uno --libraries "%LOCALAPPDATA%\Arduino15\libraries" emg_robot_hand
```

### Protokol serial (115200 baud)

Arduino → PC, 500 baris per detik:

```
511.25,511,0
```

| Kolom | Arti |
|---|---|
| 1 | rata-rata 8 bacaan ADC dalam periode 2 ms (oversampling), satuan ADC 0–1023, 2 desimal |
| 2 | moving average 3 sampel (bulat), dipakai fallback threshold di Arduino |
| 3 | jumlah bacaan ADC yang mentok 0 atau 1023 dalam periode itu (deteksi saturasi) |

PC → Arduino: `S<sudut>\n`, mis. `S70`. Jika PC diam > 1 s, Arduino kembali ke kontrol threshold.

Oversampling 16× dicoba tetapi terlalu lambat (hanya 409 sampel/s), sehingga dipakai 8×
(499,5 sampel/s, resolusi 0,125 LSB).

## Tahap 1 — menjalankan

Tutup Serial Monitor/Plotter Arduino IDE dulu (port hanya bisa dipakai satu program).

```
python tahap1_realtime_plot.py                     # tampilan live, port dicari otomatis
python tahap1_realtime_plot.py --port COM4 --protocol 3
python tahap1_realtime_plot.py --demo              # tanpa Arduino (sinyal sintetis)
```

`--protocol 3` menampilkan instruksi SIAP → RILEKS (3 s) → GENGGAM (4 s) … sebanyak 3 siklus,
label terisi otomatis, lalu selesai sendiri.

| Tombol (mode live) | Fungsi |
|---|---|
| `r` / `g` / `n` | label rileks / genggam / tanpa label |
| `s` | simpan screenshot 10 s terakhir |
| `q` | selesai: simpan CSV, PNG 10 s, dan ringkasan |

| Opsi | Arti |
|---|---|
| `--port COMx` | port serial |
| `--protocol N`, `--relax S`, `--grip S` | protokol terpandu N siklus dan durasinya |
| `--trim S` | detik transisi yang dibuang di awal tiap segmen untuk tabel RMS (default 1,0) |
| `--no-notch` | matikan notch 50 Hz |
| `--duration S` | berhenti otomatis setelah S detik |

Tampilan: grafik atas = ADC mentah (garis merah = batas saturasi 0/1023); grafik bawah = sinyal
setelah notch 50 Hz kausal (IIR orde-2, Q = 20) dikurangi offset otomatis (median 2 s), dalam mV di A0.

Keluaran di `data/tahap1_<tanggal>_<jam>`: `.csv` (sampel, waktu, raw, notch50, clip, label),
`_10s.png` (screenshot bukti), `_ringkasan.txt` (laju, saturasi, tabel RMS rileks vs genggam,
cek target).

### Tips pengukuran

- **Cabut charger laptop** saat merekam (dengung 50 Hz naik ~10–300×).
- Elektroda baru, kulit digosok alkohol, tunggu 1–2 menit sebelum merekam.
- Kabel elektroda dipilin dan diselotip; lengan diam di meja.
- Saat genggam: kepal sekali dengan kuat lalu tahan; jangan buka-tutup.

### Hasil tahap 1

Rekaman `data/tahap1_20261118_184733` (ringkasan: `..._ringkasan_trim1s.txt`):

| Target | Hasil |
|---|---|
| Tanpa saturasi | 0 bacaan mentok |
| ≥ 490 sampel/s | 499,5 sampel/s |
| RMS genggam / rileks ≥ 5× | 5,2× (mentah), 5,7× (setelah notch) |

Konfirmasi `data/tahap1_20261118_185012`: 6,0× setelah notch (mentah 1,0× karena dengung 50 Hz
lebih besar saat itu). RMS dihitung pada kondisi tunak (1 s transisi di awal tiap segmen dibuang).
Trimmer biru di shield tidak mengubah gain; gain yang dipakai adalah gain bawaan shield.

## Tahap 2 — filter digital

Keluaran sensor: **mentah** (EMG dikuatkan, berayun di sekitar offset ~511 ADC). Rantai kausal:

```
x -> band-pass Butterworth 20-150 Hz orde 4 -> notch 50 Hz (Q=4) -> notch 100 Hz (Q=8) -> y
y -> |y| -> LPF Butterworth orde 2, 3 Hz -> envelope
```

```
python tahap2_filter.py --bode                              # respons frekuensi & delay grup
python tahap2_filter.py                                     # rekaman default (185012)
python tahap2_filter.py --csv data/tahap1_xxx.csv           # rekaman lain
python tahap2_filter.py --env-fc 5                          # coba cutoff envelope lain
```

Kelas `EMGFilter` (per-paket, state dibawa antar-paket) siap dipakai real-time di tahap 4.
Keluaran: `data/tahap2_bode.png`, `data/tahap2_<rekaman>_sinyal.png` (mentah vs terfilter vs
envelope), `_spektrum.png` (Welch sebelum/sesudah), `_ringkasan.txt`.

### Hasil tahap 2 (rekaman 185012)

| Target | Hasil |
|---|---|
| Komponen 50 Hz turun ≥ 20 dB | desain ≥ 26,4 dB di 49,7–50,3 Hz; data nyata 35,2 dB |
| Delay grup < 20 ms | rantai band-pass + notch: maks 18,6 ms di pita lolos (median 6,8 ms) |
| Envelope halus tanpa lubang | 0 % sampel genggam di bawah level rileks |

Rasio RMS genggam/rileks naik dari 1,0× (mentah) menjadi 15,1× (terfilter). Delay grup LPF
envelope 3 Hz = 75 ms, dilaporkan terpisah (envelope sengaja dihaluskan; jauh di bawah batas
latensi tahap 4 < 400 ms).

## Tahap 3 — persamaan & learning

### Merekam data (≥ 2 anggota × ≥ 20 s per kelas × 2 sesi)

Pakai kode subjek (mis. `subjek1`), bukan nama asli. Setiap subjek mengisi formulir persetujuan.

```
python tahap1_realtime_plot.py --protocol 6 --relax 5 --grip 5 --name tahap3/subjek1_sesi1
# lepas ketiga elektroda, pasang elektroda baru di posisi yang sama, tunggu 1-2 menit
python tahap1_realtime_plot.py --protocol 6 --relax 5 --grip 5 --name tahap3/subjek1_sesi2
# ulangi untuk subjek2
```

Protokol ini: 6 × (rileks 5 s + genggam 5 s) + rileks 5 s = 70 s, memberi 24 s genggam dan
28 s rileks kondisi tunak per sesi (1 s transisi tiap segmen dibuang).

### Melatih & memvalidasi

```
python tahap3_learning.py
```

Fitur dihitung pada sinyal tahap 2 (band-pass + notch, kausal), jendela 200 ms geser 50 ms:

```
MAV = (1/N) Σ|y[n]|        RMS = √((1/N) Σ y[n]²)        WL = Σ|y[n] − y[n−1]|
ZC  = #{n : y[n]·y[n−1] < 0 dan |y[n] − y[n−1]| > thr},  thr = 3·std(Δy) rileks data latih
z   = b0 + Σ wi·(fi − μi)/σi          P(genggam) = 1 / (1 + e^(−z))
```

Validasi: (1) 5-fold berkelompok per segmen pada sesi 1 (jendela yang tumpang-tindih dari satu
segmen tidak terpisah ke latih & uji), (2) latih sesi 1 → uji sesi 2, (3) pembanding ambang
tunggal MAV. Keluaran: `data/tahap3_model.json` (dipakai tahap 4), `data/tahap3_fitur.png`,
`_confusion.png`, `_probabilitas.png`, `_ringkasan.txt`.

### Hasil tahap 3 (2 subjek × 2 sesi, `data/tahap3_ringkasan.txt`)

| Target | Hasil |
|---|---|
| Akurasi CV ≥ 95 % | 99,3 % (5-fold berkelompok per segmen, sesi 1, 1.989 jendela) |
| Akurasi sesi kedua ≥ 85 % | 97,9 % (subjek1 98,3 %, subjek2 97,6 %) |
| Pembanding ambang tunggal MAV | CV 99,4 %, sesi 2 97,8 % |

```
thr ZC = 0,911 ADC
z = +1,097 + 1,928·(MAV−1,704)/1,791 + 2,084·(RMS−2,167)/2,279
           + 2,322·(WL−99,179)/98,550 + 3,356·(ZC−8,015)/8,239
P(genggam) = 1 / (1 + e^(−z))
```
