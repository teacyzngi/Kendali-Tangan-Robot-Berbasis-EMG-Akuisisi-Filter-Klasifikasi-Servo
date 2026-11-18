/*
 * EMG -> Tangan Robot (SIBC 2026)
 * - Sampling A0 pada 500 Hz dengan OVERSAMPLING: tiap periode 2 ms, ADC dibaca
 *   OVERSAMPLE kali lalu dirata-rata -> noise kuantisasi turun ~sqrt(OVERSAMPLE) kali.
 * - Kirim ke PC: "rata2,avg3,clip\n"
 *     rata2 : rata-rata OVERSAMPLE bacaan, satuan ADC (0..1023), 2 desimal, mis. 511.25
 *     avg3  : moving average 3 sampel (bulat), dipakai fallback threshold
 *     clip  : jumlah bacaan ADC yang mentok 0 atau 1023 dalam periode itu (deteksi saturasi)
 * - Terima "S<sudut>\n" dari Python untuk menggerakkan servo; sudut SELALU dibatasi
 *   ke rentang aman SERVO_INIT +- 20 derajat (aturan modul).
 * - Bila PC diam > 1 s: servo kembali ke posisi rileks (fallback threshold
 *   dinonaktifkan sementara; dibuat ulang di tahap 4).
 *
 * SERVO: Magic-Q QDS-15RO nomor 2 pada arm robot -> posisi awal 100 derajat
 *        (tabel modul), rentang aman 80..120 derajat.
 *        Arah menggenggam (ke 80 atau ke 120) BELUM dites -> ANGLE_ACTIVE sementara.
 */
#include <Servo.h>

#define ANALOG_PIN    A0
#define SERVO_PIN     9
#define WINDOW_SIZE   3

#define SERVO_INIT    100                 // servo nomor 2 (tabel initial degree modul)
#define SERVO_MIN     (SERVO_INIT - 20)   // batas aman modul: maks 20 derajat dari posisi awal
#define SERVO_MAX     (SERVO_INIT + 20)
#define ANGLE_RELAX   SERVO_INIT          // tangan lurus/terbuka
#define ANGLE_ACTIVE  SERVO_MAX           // SEMENTARA: ganti ke SERVO_MIN bila arah genggam terbalik
#define FALLBACK_THRESHOLD 0              // 0 = PC diam -> servo ke ANGLE_RELAX (aman)
#define THRESHOLD     150                 // (lama, salah skala: dibandingkan dengan ~511)

#define BAUD          115200
#define SAMPLE_US     2000      // 2000 us -> 500 Hz
#define OVERSAMPLE    8         // 8 x ~112 us = ~0.9 ms; 16x terukur terlalu lambat (409 sampel/s)
#define PC_TIMEOUT_MS 1000      // fallback ke threshold bila PC diam

Servo servo;

float READINGS[WINDOW_SIZE] = {0};
int   INDEX    = 0;
float SUM      = 0;
float AVERAGED = 0;

bool          pcMode     = false;
unsigned long lastPcCmd  = 0;
unsigned long nextSample = 0;

char    cmdBuf[16];
uint8_t cmdLen = 0;

void handleCommand(const char *s) {
  // Format: S<sudut>  contoh "S70"
  if (s[0] == 'S' || s[0] == 's') {
    int angle = constrain(atoi(s + 1), SERVO_MIN, SERVO_MAX);   // jangan pernah keluar rentang aman
    servo.write(angle);
    pcMode    = true;
    lastPcCmd = millis();
  }
}

void setup() {
  Serial.begin(BAUD);
  servo.write(ANGLE_RELAX);     // set dulu sebelum attach -> pulsa pertama sudah di posisi rileks
  servo.attach(SERVO_PIN);
  nextSample = micros();
}

void loop() {
  // 1) Baca perintah dari Python (non-blocking)
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) { cmdBuf[cmdLen] = '\0'; handleCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  // 2) Sampling EMG pada laju tetap 500 Hz, oversampling OVERSAMPLE x
  unsigned long now = micros();
  if ((long)(now - nextSample) >= 0) {
    nextSample += SAMPLE_US;

    unsigned int sum  = 0;      // maks OVERSAMPLE x 1023, muat di unsigned int (<= 64x)
    uint8_t      clip = 0;
    for (uint8_t k = 0; k < OVERSAMPLE; k++) {
      int v = analogRead(ANALOG_PIN);
      sum += v;
      if (v <= 0 || v >= 1023) clip++;
    }
    float mean = (float)sum / OVERSAMPLE;

    SUM -= READINGS[INDEX];
    READINGS[INDEX] = mean;
    SUM += mean;
    INDEX = (INDEX + 1) % WINDOW_SIZE;
    AVERAGED = SUM / WINDOW_SIZE;

    // Kirim ke PC: rata2,avg3,clip   (cetak bilangan bulat -> lebih cepat dari print(float))
    unsigned int ip = sum / OVERSAMPLE;
    unsigned int fp = ((unsigned long)(sum % OVERSAMPLE) * 100 + OVERSAMPLE / 2) / OVERSAMPLE;
    if (fp >= 100) { ip++; fp -= 100; }
    Serial.print(ip);
    Serial.print('.');
    if (fp < 10) Serial.print('0');
    Serial.print(fp);
    Serial.print(',');
    Serial.print((int)AVERAGED);
    Serial.print(',');
    Serial.println(clip);

    // 3) Fallback bila PC tidak aktif
    if (pcMode && (millis() - lastPcCmd > PC_TIMEOUT_MS)) pcMode = false;
    if (!pcMode) {
#if FALLBACK_THRESHOLD
      servo.write(AVERAGED > THRESHOLD ? ANGLE_ACTIVE : ANGLE_RELAX);
#else
      servo.write(ANGLE_RELAX);     // aman: tetap di posisi rileks sampai tahap 4
#endif
    }
  }
}
