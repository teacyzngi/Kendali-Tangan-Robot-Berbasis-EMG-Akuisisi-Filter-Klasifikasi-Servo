# Logbook Proyek UTS SIBC 2026

Format: tanggal, siapa, apa yang dikerjakan, hasil/angka, masalah, langkah berikutnya.

---

## 2026-11-18 — Tahap 1: baca sinyal EMG real-time

**Dikerjakan oleh:** (isi nama/NIM)
**Alat bantu:** Claude Code (asisten AI) untuk penulisan kode dan analisis data.

### Perangkat & koneksi
- Arduino clone CH340 di laptop sendiri: COM3 terdeteksi tetapi tidak bisa dibuka
  ("A device attached to the system is not functioning"). Sudah dicoba ganti kabel, driver
  CH340 3.9 → 4.0, lepas shield: tetap gagal. Board yang sama bisa di-upload di laptop lain.
- Dipakai Arduino Uno asli (COM4) → koneksi normal.

### Firmware
- Firmware acuan dikembalikan: sampling 500 Hz, kirim `raw,avg`, terima `S<sudut>`.
- Ditambah oversampling: 16× terlalu lambat (409 sampel/s) → 8× (499,5 sampel/s,
  resolusi 0,125 LSB). Format serial baru `nilai,avg3,clip` (clip = jumlah bacaan 0/1023).
- `emg_ml_robot_hand.py` disesuaikan agar membaca nilai desimal.

### Program tahap 1 (`tahap1_realtime_plot.py`)
- Plot 3 s terakhir (ADC mentah + sinyal dikurangi offset median 2 s, satuan mV di A0).
- Laju sampel & saturasi dihitung langsung; protokol terpandu `--protocol N` (label otomatis).
- Notch 50 Hz kausal (IIR orde-2, Q = 20, `scipy.signal.iirnotch`, state dibawa antar-paket).
- RMS kondisi tunak: 1 s transisi di awal tiap segmen dibuang (otot terukur butuh ~1 s
  untuk benar-benar lemas setelah genggam).

### Temuan pengukuran
| Rekaman | Kondisi | Rasio RMS genggam/rileks |
|---|---|---|
| 173419 | elektroda kontak buruk, dengung 50 Hz 47 ADC | 1,2× |
| 173832 | elektroda dibenahi, dengung 0,9 ADC, sinyal otot ~1,4 ADC | 1,7× |
| 182015 | sesi putar trimmer: dengung konstan ±430 ADC → trimmer tidak mengubah gain | – |
| 182320 | charger tercolok → dengung besar, artefak gerak sampai saturasi | 1,7× |
| 183426 | posisi modul + notch, bersih; sinyal otot hanya di 10–90 Hz | 2,6× (notch) |
| 184356 | oversampling 8×, elektroda lama (kering) → noise rileks naik | 1,3× |
| 184608 | elektroda baru | 2,3× (siklus 2: 5,3×) |
| **184733** | elektroda baru mengendap, trim 1 s | **5,2× mentah, 5,7× notch** |
| 185012 | konfirmasi | 6,0× notch (mentah 1,0×, dengung naik lagi) |

### Kesimpulan
- Tahap 1 lulus di rekaman 184733: tanpa saturasi, 499,5 sampel/s, rasio ≥ 5×.
- Faktor terbesar: charger dicabut, elektroda baru + kulit bersih, lengan & kabel diam,
  genggam ditahan, RMS kondisi tunak.
- Gain shield tetap (trimmer biru tidak berpengaruh); amplitudo EMG di A0 hanya beberapa LSB.

### Berikutnya
- Tahap 2: band-pass + notch + envelope kausal, Bode, spektrum Welch, delay grup < 20 ms.
- Rekam data dari anggota kelompok kedua (dengan formulir persetujuan).
