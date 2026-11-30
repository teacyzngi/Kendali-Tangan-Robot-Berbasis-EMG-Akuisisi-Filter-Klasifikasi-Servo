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

---

## 2026-11-18 — Tahap 2: filter digital

**Dikerjakan oleh:** (isi nama/NIM)
**Alat bantu:** Claude Code (asisten AI) untuk penulisan kode dan analisis data.

### Dasar desain (dari data tahap 1)
- Spektrum: sinyal otot ~15–120 Hz (SNR 17–26 dB); < 10 Hz gerak/drift; > 150 Hz noise ADC.
- Frekuensi dengung terukur 49,93–50,29 Hz → notch harus tetap ≥ 20 dB pada ±0,3 Hz.

### Pilihan yang dicoba
| Pilihan | Hasil | Keputusan |
|---|---|---|
| notch Q=20 (tahap 1) | hanya 12,6 dB bila meleset 0,3 Hz | ditolak |
| notch Q=5 | 24,4 dB, tapi delay grup tepi takik 21,2 ms | ditolak |
| notch Q=4 + band-pass orde 4 | 26,4 dB, delay maks 18,3 ms | dipakai |
| band-pass orde 6 | delay di 20 Hz 24 ms | ditolak |
| envelope LPF 3/5/8/10 Hz, RMS 100/200 ms | LPF 3 Hz paling sedikit lubang | LPF 3 Hz |
| + notch 100 Hz Q=8 | rasio 12,1× → 15,1×, delay +0,3 ms | dipakai |

### Hasil (rekaman 185012)
- 50 Hz: desain ≥ 26,4 dB; data nyata turun 35,2 dB.
- Delay grup rantai di pita lolos: maks 18,6 ms, median 6,8 ms. Envelope LPF 3 Hz: 75 ms.
- Envelope: 0 % lubang. Rasio RMS genggam/rileks: mentah 1,0× → terfilter 15,1×.
- Rekaman 184733: dengung terlalu kecil (13,8 dB di atas noise) untuk membuktikan turun 20 dB;
  genggam ke-2 melemah sehingga envelope 2,5 % di bawah level rileks.

### Berikutnya
- Tahap 3: fitur MAV/RMS/WL/ZC + regresi logistik; rekam ≥ 2 anggota × 20 s × 2 sesi.
- Rekam data dari anggota kelompok kedua (dengan formulir persetujuan).

---

## 2026-11-18 — Persiapan tahap 4: servo

**Dikerjakan oleh:** (isi nama/NIM)

- Servo pada arm robot: Magic-Q QDS-15RO **nomor 2** → posisi awal 100° (tabel modul),
  rentang aman 80–120° (maks ±20°).
- Sudut instruksi (45° terbuka / 70° genggam) berada 55°/30° dari posisi awal → tidak aman untuk
  servo nomor 2. Perlu dikonfirmasi ke asisten; firmware memakai 100° (rileks) dan 120° (genggam,
  sementara).
- Firmware: semua perintah `S<sudut>` dibatasi ke 80–120°; servo di-set ke 100° sebelum `attach`
  (pulsa pertama sudah aman); fallback threshold lama (salah skala, selalu "genggam")
  dinonaktifkan sementara → PC diam = servo ke 100°.
- Belum: tes arah genggam (80° atau 120°), fallback ambang yang benar di Arduino (tahap 4).

---

## 2026-11-18 — Tahap 3: rekaman data

**Dikerjakan oleh:** (isi nama/NIM)

Protokol: `tahap1_realtime_plot.py --protocol 6 --relax 5 --grip 5`, charger dicabut, elektroda baru.

| File | Catatan | Rasio terfilter (tahap 2) |
|---|---|---|
| subjek1_sesi1_191259 | 6 genggam konsisten 2,5–4,7 ADC | 20,9× |
| subjek1_sesi2_191629 | elektroda dilepas-pasang; noise < 10 Hz di rileks, dibuang band-pass | 7,5× |
| subjek2_sesi1_200954 | **diulang** (dipindah ke `data/tahap3_ulang/`): genggam ke-5 melemah (1,78 ADC), dengung 50 Hz 7,7 ADC | 5,0× |
| subjek2_sesi1_201232 | rekaman ulang: semua genggam 4,8–6,3 ADC, dengung 1,5 ADC | 8,1× |

Alasan mengulang subjek2 sesi 1: protokol tidak terpenuhi (genggam tidak ditahan sama kuat) dan
dengung besar. Rekaman lama tidak dihapus. Dengan rekaman lama: CV 96,2 %; dengan rekaman ulang:
CV 99,3 % (sesi 2 subjek1: 98,3 %).

Belum: subjek2 sesi 2.
- subjek2_sesi2_201458: elektroda dilepas-pasang; genggam 3,1–6,2 ADC; satu segmen rileks
  berisik (2,11 ADC); rasio terfilter 5,7×.

### Hasil tahap 3 (data lengkap 2 subjek × 2 sesi)
- CV 5-fold berkelompok per segmen (sesi 1): 99,3 % — confusion [[1066, 7], [7, 909]].
- Latih sesi 1 → uji sesi 2: 97,9 % (subjek1 98,3 %, subjek2 97,6 %) — [[1049, 26], [15, 902]].
- Ambang tunggal MAV: CV 99,4 %, sesi 2 97,8 % → hampir sama; regresi logistik sedikit lebih
  tahan pada sesi 2.
- Bobot: semua positif (keempat fitur naik saat kontraksi); ZC terbesar (3,36; Cohen d 6,1)
  karena saat rileks hampir tidak ada perpotongan nol di atas ambang noise; MAV/RMS/WL saling
  berkorelasi 0,99–1,00 sehingga regularisasi L2 membagi bobotnya hampir rata.
- Grafik P(genggam): ada lonjakan/penurunan sesaat → perlu histeresis + voting di tahap 4.
- Tes arah servo (`tahap4_control.py --servo-test`, 100° → 120° → 100°): **120° = jari menutup**,
  100° = terbuka → ANGLE_ACTIVE = SERVO_MAX (120°) sudah benar. Servo diberi daya baterai 4×AA,
  GND baterai disatukan dengan GND Arduino.

---

## 2026-11-18 — Tahap 4: uji live protokol 20 kontraksi

**Dikerjakan oleh:** (isi nama/NIM)

| Sesi | Pengaturan anti-getar | Durasi | Latensi median / p95 | Gerakan salah | Catatan |
|---|---|---|---|---|---|
| 205726, 205823, 210307, 210550, 210628, 210823 | bervariasi | 7–39 s | – | – | berhenti di tengah (jendela ditutup / instruksi membingungkan / USB putus sekali) |
| 205941 | lepas 300 ms, kunci 300 ms | 128 s | 115 / 171 ms | 44 | sinyal genggam meluruh → servo membuka di tengah genggam |
| 210922 | lepas 1000 ms, kunci 300 ms | 128 s | 97 / 150 ms | 6 | lonjakan EMG saat membuka tangan → servo menutup lagi |
| 211516 | lepas 1000 ms, kunci 800 ms (final) | 128 s | 121 / 192 ms | 16 | sinyal buruk: rileks RMS 0,5–2,0, genggam 1,4–2,9 (elektroda > 1 jam, otot lelah) |

- Replay 205941 & 210922 dengan pengaturan final: 40 perpindahan, 0 gerakan salah, p95 178/267 ms.
- Memperpanjang waktu lepas (1,5–2 s) menurunkan gerakan salah 211516 tetapi p95 naik ke
  421–1022 ms → pengaturan final dipertahankan.
- Tampilan instruksi diperbaiki ("SEKARANG: …", sisa waktu, instruksi berikutnya) setelah subjek
  sempat mengepal pada fase yang salah.

Belum: sesi live dengan elektroda baru, uji benda 3 × 10 (spidol, breadboard, botol 4 cm),
uji fallback (PC diputus).

---

## 2026-11-23 — Tahap 4: servo, diagnosis, protokol genggam 2 s

**Dikerjakan oleh:** (isi nama/NIM)

- Servo sempat tidak bergerak (lampu servo mati) → masalah daya servo, diperbaiki oleh subjek.
- Sudut genggam sempat dicoba 80°, dikembalikan ke 120° (sesuai tes 18 Nov); opsi `--grip-angle`.
- "Jendela tertutup sendiri": catatan diagnosis menunjukkan penutupan lewat tombol × / Windows
  (`close_event`), bukan oleh program.
- Servo bergerak sendiri tanpa program PC: elektroda lepas/mengambang (std ~100–300 ADC) →
  fallback Arduino menganggapnya genggaman. Usulan: deteksi elektroda lepas (belum dibuat).
- Cek sinyal sebelum uji: rileks setelah filter tahap 2 = 0,22–0,7 ADC (baik), tetapi genggam hanya
  ~1,6 ADC → rasio 2,4× (sesi 18 Nov ~10×); dengung 50 Hz ~16 ADC (dibuang notch).
- Protokol 20, genggam 2 s / rileks 4 s (`134549`): **gerakan salah 3 dalam 2,1 menit (2,8/2 menit,
  lulus)**; latensi hanya 15/20 terukur, p95 523 ms — onset tidak terdeteksi (4) atau terdeteksi
  < 120 ms setelah instruksi (3, tidak fisiologis) karena sinyal genggam lemah. Detektor onset
  alternatif (ambang 15 % puncak, 50 ms) diuji di 4 sesi: tidak memperbaiki sesi ini → tidak dipakai.
- Latensi dengan sinyal baik sudah terukur 18 Nov: p95 150–192 ms (n = 20).

Berikutnya: elektroda di perut otot + genggam kuat, ulangi protokol untuk satu sesi yang memenuhi
kedua target; uji benda; uji fallback.

### 2026-11-23 — sesi final protokol 20 (LULUS)

- Cek sinyal 140356 (elektroda lama): rasio 1,4× → tidak lanjut. Elektroda baru di perut otot:
  cek sinyal 140502 rasio **6,2×** (rileks 0,51, genggam 3,12 ADC) → lanjut.
- Protokol 20, genggam 2 s / rileks 4 s, pengaturan final (`140541`):
  **latensi median 158 ms, p95 242 ms (n = 20)**; **0 gerakan salah dalam 2,1 menit**;
  40 perpindahan servo (tepat 20 tutup + 20 buka), 0 kontraksi tanpa respons.
- Pelajaran: kualitas elektroda/sinyal (rasio ≥ 5× pada cek 22 s) menentukan hasil tahap 4.

### 2026-11-23 — uji benda (otomatis)

Mode `--uji-benda`: tiap episode servo menutup→membuka = 1 percobaan (otomatis), pengamat klik
GAGAL bila benda tidak terangkat/lolos/jatuh. Kriteria waktu diubah oleh kelompok selama sesi:

| Sesi | Benda | Lepas | Kriteria waktu | Hasil |
|---|---|---|---|---|
| 145037 (klik manual) | lipstik | 2 s | 3 s | 5 klik untuk 4 genggaman → tidak dipakai |
| 145623 | lipstik | 2 s | 3 s | 2/4 |
| 145818 | lipstik | 2 s | 3 s | 6/8 |
| 150229 | lipstik, spidol | 1 s | 3 s | 4/20 |
| 150454 | lipstik | 1 s | 3 s | 1/7 |
| 150721 | lipstik, spidol | 1 s | 2 s | 7/13 |
| 150840 | lipstik | 1 s | 2 s | 6/10 |
| 151520 (sampai 10 berhasil) | lipstik | 1 s | 2 s | 4/8 |

- Percobaan gagal hampir selalu karena servo membuka terlalu awal (menutup 1,0–2,0 s): sinyal
  genggam meluruh di tengah kepalan sehingga P < 0,4 selama 1 s.
- Kriteria terakhir (atas keputusan kelompok): servo menutup ≥ 1 s DAN benda tidak jatuh menurut
  pengamat. Catatan: dengan lepas 1 s servo minimal menutup ±1,3 s, sehingga kriteria waktu
  praktis selalu terpenuhi; keberhasilan ditentukan oleh penilaian pengamat (klik GAGAL).

#### Hasil akhir uji benda (kriteria: servo menutup ≥ 1 s DAN benda tidak jatuh menurut pengamat; lepas 1 s)

| Benda | Sesi | Uji | Berhasil | Persentase | Lama servo menutup |
|---|---|---|---|---|---|
| lipstik | 152118 | 10 | 10 | 100 % | 2,7–4,3 s |
| spidol | 152312 | 10 | 10 | 100 % | 1,5–3,5 s |
| tisu | 152633 | 10 | 10 | 100 % | 1,4–3,1 s |
| **total** | | **30** | **30** | **100 %** | |

Catatan kejujuran untuk laporan:
- Kriteria waktu diubah selama hari itu (3 s → 2 s → 1 s); tabel di atas memakai 1 s untuk ketiga benda.
  Dengan lepas 1 s servo minimal menutup ±1,3 s, jadi keberhasilan pada praktiknya ditentukan oleh
  penilaian pengamat (klik GAGAL bila benda jatuh); di tiga sesi ini tidak ada klik GAGAL.
- Sesi lain dengan benda yang sama tetap tercatat: spidol 2/2 (152118, percobaan tambahan),
  tisu 1/1 (152312) dan 5/6 (152429, diulang karena dinilai kurang baik oleh kelompok).
- Cek sinyal sebelum sesi ini (152007) hanya rasio 1,6×; sesi tetap dijalankan atas keputusan kelompok.

#### Uji fallback (PC diam, `--uji-fallback`)
- Analisis retrospektif kolom fb sesi 140541 (sinyal baik, rasio 6,2×; detektor Arduino berjalan
  independen walau PC mengirim perintah): latensi p95 195 ms (19/20), 1,9 gerakan salah/2 menit.
- Sesi 152923 (PC benar-benar diam, elektroda lama, cek sinyal 1,6×): fallback MENGAMBIL ALIH servo
  (servo bergerak tanpa perintah PC), tetapi bolak-balik (19 perubahan dalam 35 s) karena envelope
  rileks 0,64–0,92 ADC berada di sekitar ambang OFF 0,7 dan envelope genggam hanya 0,77–1,32 ADC
  (ambang ON 1,2). Perlu elektroda baru untuk uji fallback yang bersih.
- 23 Nov 15:33–15:48: enam cek sinyal 22 s (`--protocol 2`) sebelum uji fallback A, semuanya < 5×
  sehingga uji fallback tidak dijalankan (aturan kelompok: lanjut hanya bila rasio ≥ 5×).

  | Cek | Rasio | Rileks | Genggam | Goyangan 0,5–20 Hz saat rileks (std mentah) | Saturasi |
  |---|---|---|---|---|---|
  | 153324 | 2,4× | – | – | 17,2 | 0 |
  | 153603 (elektroda baru) | 1,9× | 1,37 | 2,55 | 9,8 | 0 |
  | 154021 (lengan ditopang, kabel diplester) | 4,3× | 1,06 | 4,50 | 8,2 | 0 |
  | 154136 | 2,6× | 1,32 | 3,44 | 21,9 | 0 |
  | 154444 | 1,8× | 1,35 | 2,40 | 26,5 | 0 |
  | 154640 | 1,7× | 1,25 | 2,06 | 41,9 | 16 sampel |
  | 154830 | 1,6× | 1,51 | 2,35 | 27,0 | 0 |

  **Koreksi 30 Nov (dikonfirmasi kelompok):** seluruh cek sinyal dan uji tahap 4 tanggal 23 Nov yang
  dilaporkan memakai **subjek2**. Catatan sebelumnya ("subjek diganti mulai 154640", "subjek ketiga")
  keliru. Sempat dicoba anggota lain, tetapi cek sinyalnya tidak pernah ≥ 5× sehingga tidak dipakai dan
  pengujian dilanjutkan dengan subjek2.
  Analisis: noise rileks bukan dengung 50 Hz (pita 45–55 Hz justru lebih kecil dari sesi 140502 yang
  lulus) melainkan goyangan pelan 0,5–20 Hz yang membesar, sementara amplitudo genggam turun
  4,50 → 2,40 → dugaan otot subjek2 lelah setelah sesi protokol dan 30 uji benda serta kontak elektroda
  memburuk (154640: 16 sampel saturasi, rileks hampir sama besar dengan genggam).

  Simulasi offline detektor fallback Arduino (filter dan ambang identik dengan firmware) pada rekaman
  cek sinyal: dengan ambang tetap ON 1,2 / OFF 0,7 ADC genggam selalu terdeteksi (95–100 %), tetapi
  pada 154021 (4,3×) servo tetap menutup 71–100 % saat rileks karena envelope rileks ±0,9 > OFF 0,7
  (ambang cocok untuk pemasangan dengan envelope rileks ±0,55; nilai ini berubah antarpemasangan
  pada subjek yang sama). Dengan ambang dikalibrasi dari
  3 s rileks (ON 2,5×, OFF 1,6× envelope rileks) 154021 menjadi bersih (0 % menutup saat rileks,
  100 % saat genggam). Rekaman 154444–154830 tidak bisa dipisahkan dengan ambang apa pun.
  Kesimpulan: syarat uji fallback bukan rasio ≥ 5× melainkan ambang yang cocok dengan subjek;
  uji fallback A/B ditunda.

#### Kalibrasi otomatis ambang fallback (23 Nov ±16:00)
- Firmware `emg_robot_hand.ino` diubah: ambang tetap ON 1,2 / OFF 0,7 ADC diganti kalibrasi saat
  menyala/reset → 1 s filter menetap, lalu 3 s subjek RILEKS; base = rata-rata envelope selama 3 s itu,
  fbOn = 2,5 × base, fbOff = 1,6 × base (batas bawah 0,6 / 0,35). Selama kalibrasi fb = 0 (servo rileks).
  Perintah serial `C` mengulang kalibrasi. Alasan: ambang lama cocok untuk pemasangan dengan envelope
  rileks ±0,55 dan macet menutup bila envelope rileks lebih tinggi (pemasangan lain, subjek yang sama).
- Simulasi offline (`tahap4_sim_fallback.py`, cermin firmware) pada semua rekaman cek sinyal 23 Nov,
  % waktu servo menutup per segmen:

  | Rekaman | Ambang lama: rileks | Ambang lama: genggam | Kalibrasi: rileks | Kalibrasi: genggam |
  |---|---|---|---|---|
  | 140502 (6,2×) | 0 / 97 / 26 % | 100 / 100 % | 0 / 10 / 12 % | 100 / 100 % |
  | 153324 (2,4×) | 2 / 100 / 100 % | 100 / 100 % | 0 / 24 / 0 % | 100 / 100 % |
  | 153603 (1,9×) | 61 / 62 / 73 % | 100 / 95 % | 0 / 0 / 0 % | 74 / 73 % |
  | 154021 (4,3×) | 10 / 71 / 100 % | 100 / 100 % | 0 / 0 / 0 % | 100 / 100 % |
  | 154444–154830 (1,6–1,8×) | ±100 % | 100 % | 0–12 % | 0 % |

  Pada sinyal buruk kegagalannya menjadi "servo tetap terbuka" (aman), bukan "macet menutup".
- Di-upload ke Arduino (COM4): 6018 byte; format serial tetap `nilai,avg3,clip,fb`, 2510 baris/±5 s,
  fb = 0 saat diam. Uji fallback live belum dilakukan.
- Konsekuensi prosedur: setiap kali Arduino menyala/reset (termasuk saat program PC membuka port),
  subjek harus rileks ±4 s pertama. Pada `tahap4_control.py` ini jatuh di fase SIAP 5 s.

#### Uji fallback A dengan kalibrasi otomatis (23 Nov 16:00–16:06)
- Cek 155716 dan 155902: input mengambang (kabel lepas, saturasi 441 sampel) lalu drift 0,3–5 Hz
  ±170 ADC → tidak dipakai. Elektroda dipasang ulang pada subjek2 (lihat koreksi 30 Nov di atas).
- 160111 rasio 3,1× tetapi rileks saat cue (env 0,9–1,3) jauh di atas saat kalibrasi (0,4)
  → simulasi macet menutup. 160324 (diminta rileks penuh) rasio 2,9×, simulasi fallback bersih
  (0 % menutup saat rileks, 100 % saat genggam) → uji fallback A dijalankan.
- `kontrol_20261123_160411` (`--protocol 20 --grip-s 2 --relax-s 4 --uji-fallback`, PC tidak mengirim
  perintah): fallback Arduino MENGAMBIL ALIH servo. Latensi onset → servo p95 113 ms (n = 15),
  3 kontraksi tanpa respons, tetapi 90 perubahan keadaan → 48,4 gerakan salah/2 menit (target ≤ 3: BELUM).
- Validasi simulasi: `tahap4_sim_fallback.firmware()` pada kolom raw sesi ini cocok 94,1 % dengan kolom fb
  dari Arduino (82 vs 90 perubahan) → simulasi offline mewakili firmware.
- Penyebab: saat fase SIAP subjek sangat rileks (env 0,4–0,5) → ambang ON 1,16 / OFF 0,74, sedangkan
  saat cue rileks median env 0,83 (p90 2,23). Simulasi alternatif pada rekaman ini, tak ada yang bersih:
  dua titik (OFF = r + 0,35(g−r), ON = r + 0,6(g−r)) → 78 perubahan; tahan lepas 1000 ms → 12 perubahan
  tetapi servo menutup 90 % waktu rileks. Kesimpulan sementara: detektor ambang 1 kanal di Arduino adalah
  mode cadangan berkualitas lebih rendah daripada model PC (sesi PC 140541: 0 gerakan salah).

#### Uji fallback B: USB dicabut (23 Nov sore)
- Arduino diberi daya PSU 7,6 V lewat VIN, GND PSU bersama GND Arduino dan servo, sinyal servo D9,
  kabel USB ke laptop dicabut. Percobaan pertama servo tidak mengikuti; setelah sambungan/daya
  diperiksa ulang, servo mengikuti genggam/rileks dari detektor fallback Arduino (pengamatan kelompok).
- Tidak ada data serial (tanpa PC); bukti = video. Kode Arduino identik dengan uji A (160411), jadi
  perilaku detektor (latensi, gerakan salah) mengacu ke analisis uji A.
- TODO: isi penyebab percobaan pertama gagal + nama file video.
