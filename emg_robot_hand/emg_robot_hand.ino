/*
 * EMG -> Tangan Robot (SIBC 2026) - firmware tahap 1-4
 * ----------------------------------------------------
 * - Sampling A0 pada 500 Hz dengan oversampling OVERSAMPLE x (rata-rata tiap 2 ms).
 * - Kirim ke PC: "nilai,avg3,clip,fb\n"
 *     nilai : rata-rata OVERSAMPLE bacaan ADC (0..1023), 2 desimal, mis. 511.25
 *     avg3  : moving average 3 sampel (bulat), warisan program acuan
 *     clip  : jumlah bacaan ADC yang mentok 0/1023 dalam periode itu (saturasi)
 *     fb    : keadaan detektor fallback Arduino (0 = rileks, 1 = genggam)
 * - Terima "S<sudut>\n" dari PC; sudut SELALU dibatasi ke SERVO_INIT +- 20 derajat.
 * - FALLBACK: bila PC tidak mengirim perintah > PC_TIMEOUT_MS, Arduino mengendalikan servo
 *   sendiri dengan detektor ambang:
 *     u[n] = nilai - 512
 *     v[n] = notch50( highpass20( u[n] ) )        2 biquad float (Direct Form II transposed)
 *     e[n] = e[n-1] + (|v[n]| - e[n-1]) / 50       envelope, konstanta waktu 100 ms
 *     genggam bila e > fbOn selama FB_HOLD sampel; rileks bila e < fbOff selama FB_HOLD
 *   KALIBRASI OTOMATIS (23 Nov): setelah menyala/reset, 1 s filter menetap lalu 3 s subjek
 *   RILEKS -> base = rata-rata e selama 3 s itu; fbOn = 2.5 x base, fbOff = 1.6 x base
 *   (dengan batas bawah FB_ON_MIN / FB_OFF_MIN). Ambang tetap lama (ON 1.2 / OFF 0.7 ADC)
 *   hanya cocok untuk pemasangan dengan e rileks ~0.55; simulasi offline pada rekaman cek sinyal
 *   23 Nov menunjukkan servo macet menutup saat rileks untuk e rileks ~0.9. Selama kalibrasi
 *   fb = 0 (servo rileks). Perintah "C" dari PC mengulang kalibrasi.
 *
 * SERVO: Magic-Q QDS-15RO nomor 2 -> posisi awal 100 derajat, rentang aman 80..120.
 */
#include <Servo.h>

#define ANALOG_PIN    A0
#define SERVO_PIN     9
#define WINDOW_SIZE   3

#define SERVO_INIT    100                 // servo nomor 2 (tabel initial degree modul)
#define SERVO_MIN     (SERVO_INIT - 20)   // batas aman modul
#define SERVO_MAX     (SERVO_INIT + 20)
#define ANGLE_RELAX   SERVO_INIT          // tangan lurus/terbuka
#define ANGLE_ACTIVE  SERVO_MAX           // genggam 120 derajat (18 Nov: 120 = menutup)

#define BAUD          115200
#define SAMPLE_US     2000      // 2000 us -> 500 Hz
#define OVERSAMPLE    8         // 8 x ~112 us = ~0.9 ms; 16x terukur terlalu lambat (409 sampel/s)
#define PC_TIMEOUT_MS 1000      // PC diam lebih lama dari ini -> fallback

// Detektor fallback (satuan ADC)
#define FB_K_ON       2.5f      // fbOn  = FB_K_ON  x envelope rileks
#define FB_K_OFF      1.6f      // fbOff = FB_K_OFF x envelope rileks
#define FB_ON_MIN     0.6f      // batas bawah ambang (bila envelope rileks sangat kecil)
#define FB_OFF_MIN    0.35f
#define FB_CAL        1500      // 1500 sampel = 3 s rileks untuk kalibrasi
#define FB_HOLD       25        // 25 sampel = 50 ms
#define FB_WARMUP     500       // 1 s pertama: filter menetap, fallback belum aktif
#define FB_ENV_K      (1.0f / 50.0f)

Servo servo;
void startCalibration();

float READINGS[WINDOW_SIZE] = {0};
int   INDEX    = 0;
float SUM      = 0;
float AVERAGED = 0;

// koefisien [b0, b1, b2, a1, a2] : high-pass Butterworth orde 2 20 Hz, notch 50 Hz Q=4 (fs 500 Hz)
const float BQ[2][5] = {
  {0.837089191f, -1.674178381f, 0.837089191f, -1.647459981f, 0.700896781f},
  {0.927040343f, -1.499982783f, 0.927040343f, -1.499982783f, 0.854080685f},
};
float bqz[2][2] = {{0, 0}, {0, 0}};
float fbEnv     = 0;
uint8_t fbState = 0;
uint8_t fbCount = 0;
unsigned int nSamples = 0;     // 0..FB_WARMUP: menetap, ..FB_WARMUP+FB_CAL: kalibrasi
float fbCalSum = 0;
float fbOn     = FB_ON_MIN * 2;  // diisi ulang setelah kalibrasi
float fbOff    = FB_OFF_MIN * 2;

bool          pcMode     = false;
unsigned long lastPcCmd  = 0;
unsigned long nextSample = 0;

char    cmdBuf[16];
uint8_t cmdLen = 0;

void handleCommand(const char *s) {
  // Format: S<sudut>  contoh "S120"
  if (s[0] == 'S' || s[0] == 's') {
    int angle = constrain(atoi(s + 1), SERVO_MIN, SERVO_MAX);   // jangan pernah keluar rentang aman
    servo.write(angle);
    pcMode    = true;
    lastPcCmd = millis();
  } else if (s[0] == 'C' || s[0] == 'c') {   // ulang kalibrasi (subjek harus rileks 3 s)
    startCalibration();
  }
}

float fallbackEnvelope(float x) {
  float v = x - 512.0f;
  for (uint8_t j = 0; j < 2; j++) {           // Direct Form II transposed
    float y   = BQ[j][0] * v + bqz[j][0];
    bqz[j][0] = BQ[j][1] * v - BQ[j][3] * y + bqz[j][1];
    bqz[j][1] = BQ[j][2] * v - BQ[j][4] * y;
    v = y;
  }
  fbEnv += FB_ENV_K * (fabs(v) - fbEnv);
  return fbEnv;
}

void startCalibration() {
  nSamples = FB_WARMUP;          // filter sudah menetap; langsung ukur 3 s rileks
  fbCalSum = 0;
  fbState  = 0;
  fbCount  = 0;
}

void calibrationStep(float env) {
  fbCalSum += env;
  if (nSamples == FB_WARMUP + FB_CAL - 1) {
    float base = fbCalSum / FB_CAL;
    fbOn  = max(FB_K_ON  * base, FB_ON_MIN);
    fbOff = max(FB_K_OFF * base, FB_OFF_MIN);
  }
}

void updateFallbackState(float env) {
  uint8_t want = fbState;
  if (env > fbOn)  want = 1;
  if (env < fbOff) want = 0;
  if (want != fbState) {
    if (++fbCount >= FB_HOLD) { fbState = want; fbCount = 0; }
  } else {
    fbCount = 0;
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

    // detektor fallback selalu berjalan, supaya siap saat PC terputus
    float env = fallbackEnvelope(mean);
    if (nSamples < FB_WARMUP) nSamples++;
    else if (nSamples < FB_WARMUP + FB_CAL) { calibrationStep(env); nSamples++; }
    else updateFallbackState(env);

    // Kirim ke PC: nilai,avg3,clip,fb   (cetak bilangan bulat -> lebih cepat dari print(float))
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
    Serial.print(clip);
    Serial.print(',');
    Serial.println(fbState);

    // 3) Fallback: PC diam -> Arduino mengendalikan servo sendiri
    if (pcMode && (millis() - lastPcCmd > PC_TIMEOUT_MS)) pcMode = false;
    if (!pcMode) {
      servo.write(fbState ? ANGLE_ACTIVE : ANGLE_RELAX);
    }
  }
}
