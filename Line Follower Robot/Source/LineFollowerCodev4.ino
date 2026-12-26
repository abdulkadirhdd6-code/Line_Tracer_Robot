// Line follower Kelompok 2 - versi WiFi
// Robot membuat WiFi sendiri (SSID "SpeedBot"), dashboard dibuka di browser: http://192.168.4.1
// Upload program berikutnya bisa lewat WiFi (OTA). Versi kabel USB ada di file lain.

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>

// Tidak ada OLED fisik: library SSD1306 hanya dipakai sebagai buffer gambar 128x64 yang dikirim ke dashboard.
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Preferences prefs;                   // penyimpanan permanen di flash ESP32

// ============================================================
//  PIN (sesuai skema)
// ============================================================
// Tombol: SW3 OK, SW4 ATAS, SW5 BAWAH, SW6 +CEPAT, SW7 -CEPAT, SW8 BACK
enum { BTN_OK, BTN_UP, BTN_DOWN, BTN_PLUS, BTN_MINUS, BTN_BACK };
const int btnPins[6] = {14, 26, 33, 17, 16, 5};

#define PIN_BUZZER      13

// Sensor: 14 fotodioda lewat mux CD74HC4067
// Pin ESP32 ke mux. Kabel FFC dipotong-silang di jalur 3 dan 7, jadi:
//   IO23 (J7 pin7) -> mux S0, IO32 (J7 pin3) -> mux COM, S1=IO15, S2=IO18, S3=IO19
// COM harus di pin ADC1 (IO32); ADC2 mati saat WiFi menyala.
#define PIN_SENSOR_SIG  32   // COM mux (ADC1)
#define PIN_MUX_S0      23
#define PIN_MUX_S1      15
#define PIN_MUX_S2      18
#define PIN_MUX_S3      19
#define PIN_IR_LED      12   // basis transistor S8050 -> menyalakan semua LED sensor

// Driver motor (J5 / J6)
#define PIN_MOTOR_L_PWM 27
#define PIN_MOTOR_R_PWM 25
// BTS7960B: IN = PWM (IO25 / IO27), INH = enable bersama (IO4), IS = sensor arus (IO34, input saja)
#define PIN_MOTOR_EN    4
#define PIN_MOTOR_IS    34

// ============================================================
//  KONFIGURASI
// ============================================================
#define NUM_SENSOR        14
#define SENSOR_REVERSED   true   // true jika channel mux I0 ada di sisi KANAN robot
#define SENSOR_HIGH_IS_DARK true // true: pembacaan ADC tinggi = permukaan gelap
// Sensor hidup/mati (indeks 0 = paling kiri). Isi 0 untuk sensor yang mati/rusak:
// nilainya diisi rata-rata tetangga kiri-kanan supaya posisi garis tidak melompat.
const bool SENSOR_ON[14] = {1,1,1,1,1,1,1,1,1,1,1,1,1,1};   // 1 = sensor hidup, 0 = sensor mati/rusak (nilainya diisi interpolasi tetangga)
#define SETPOINT_DEF      68     // setpoint bawaan x10 (6.8): sedikit di kanan titik tengah sensor ke-7 dan ke-8 (6.5); bisa diubah di menu Setpoint
#define SETPOINT          (sp10 * 0.1f)
#define PLAN_MAX          5
// Kalibrasi motor otomatis (menu Kal.Motor): kecepatan tes (%), langkah koreksi gain (%) per pilihan, gain minimum (%)
#define MCAL_SPEED        40
#define MCAL_STEP_S       1       // belok sedikit: koreksi gain (%)
#define MCAL_STEP_M       3       // sedang
#define MCAL_STEP_L       8       // sangat
#define MCAL_MIN          50
#define CAL_RANGE         300     // selisih minimum (lantai vs garis) agar sensor dianggap aman (tanda centang); noise sensor ~5-10, jadi 50 = batas bawah saja. Selisih lebih besar = lebih stabil
#define PWM_FREQ          20000
#define PWM_BITS          8
#define CONTROL_PERIOD_MS 5

#define SERIAL_BAUD       115200

// Tipe ini harus di atas semua fungsi, karena Arduino membuat prototipe fungsi otomatis di sana
enum Screen { SCREEN_HOME, SCREEN_TEAM, SCREEN_MENU, SCREEN_SENSOR,
              SCREEN_MOTOR, SCREEN_CALIB, SCREEN_SETTING, SCREEN_CONFIRM,
              SCREEN_PLAN, SCREEN_PLANSEL, SCREEN_IDXCFG, SCREEN_IDXLIST, SCREEN_JUNC, SCREEN_FINISH, SCREEN_MCAL, SCREEN_REC, SCREEN_UJI, SCREEN_SETPOINT, SCREEN_RUN };
Screen screen = SCREEN_HOME;

// ---- indeks (jurus) tiap plan: urutan persimpangan yang akan dilewati robot ----
#define MAX_IDX 8
#define PLAN_ITEMS 6                 // menu plan: Pilih plan, Indeks, List plan ini, Finish if, Simpan plan, Reset plan
enum { J_Y, J_T, J_S, J_B, J_P };    // jenis indeks: persimpangan Y, T, garis sawtooth, cabang samping (-| / |-), atau perempatan +
enum { P_STRAIGHT, P_RIGHT, P_LEFT };   // pilihan perempatan + (disimpan di pref): lurus / belok kanan / belok kiri
enum { S_FOLLOW, S_STRAIGHT };       // pilihan sawtooth (disimpan di pref): ikuti garis / tetap lurus
enum { B_STRAIGHT, B_TURN };         // pilihan cabang samping (disimpan di pref): lurus / belok
enum { PREF_RIGHT, PREF_LEFT };      // utamakan kanan / kiri
struct PlanCfg {
  uint8_t cnt;                       // jumlah indeks yang terisi
  uint8_t type[MAX_IDX];             // J_Y / J_T / J_S / J_B / J_P
  uint8_t pref[MAX_IDX];             // PREF_RIGHT / PREF_LEFT
};
PlanCfg plans[PLAN_MAX];

// kapan robot dianggap selesai (finish), per plan. Bawaan: line lost (perilaku sebelumnya)
enum { FIN_ALL, FIN_LOST };          // semua indeks selesai / garis hilang
uint8_t finishMode[PLAN_MAX] = {FIN_LOST, FIN_LOST, FIN_LOST, FIN_LOST, FIN_LOST};

// ---- status saat robot jalan ----
enum RunState { RS_FOLLOW, RS_YSEL, RS_TURN_FWD, RS_TURN_PIVOT, RS_SAW, RS_SB_FWD };
RunState runState = RS_FOLLOW;
int yPref = PREF_RIGHT;              // cabang Y yang diikuti
int turnPref = PREF_RIGHT;           // arah belok di T
unsigned long stateStart = 0;

// ---- parameter persimpangan (setel ulang di lintasan asli) ----
#define ON_THRESH         500    // nilai normalisasi di atas ini = sensor melihat garis
#define T_MIN_ON          8      // jumlah sensor aktif minimal = garis lintang (T/+). Sayap melengkung: di persimpangan + hanya sekitar 9 sensor yang aktif
#define JUNC_CONFIRM      5      // persimpangan harus terlihat 5 siklus berturut-turut (sekitar 25 ms); dulu 2, terlalu mudah tertipu noise sensor
#define JUNC_SPEED        (min(40, speed))   // kecepatan (%) saat melewati persimpangan: maks 40, tidak pernah lebih cepat dari V (tanpa lonjakan)
#define T_FWD_MS          80     // maju dulu setelah garis lintang, lalu tentukan T atau +
#define T_FWD_MAX_MS      300    // batas waktu maju (kalau garis lintang terlalu tebal)
#define TURN_MIN_MS       350    // waktu belok minimal sebelum mencari garis
// kecepatan roda luar saat belok di persimpangan (roda dalam diam) = V x turnGain100 / 100, dibatasi TURN_MIN..TURN_MAX (%); turnGain100 diatur di menu Motor
#define TURN_MIN          30     // batas bawah: di bawah ini motor macet (deadband sekitar 15-20%) dan belokan tidak jadi
#define TURN_MAX          90     // batas atas
#define TURN_SPEED        constrain(speed * turnGain100 / 100, TURN_MIN, TURN_MAX)
#define TURN_TIMEOUT_MS   1500   // batas waktu belok
#define Y_MIN_MS          150    // waktu minimal mengikuti cabang Y
#define Y_TIMEOUT_MS      1500   // batas waktu mengikuti cabang Y
#define LOCKOUT_MS        400    // jeda agar persimpangan yang sama tidak dihitung dua kali

// ---- parameter garis sawtooth / resistor (setel ulang di lintasan asli) ----
#define SAW_LO            4.0f   // posisi garis di bawah ini = garis di sisi kiri
#define SAW_HI            9.0f   // posisi garis di atas ini = garis di sisi kanan
#define SAW_CHANGES       3      // jumlah perpindahan sisi kiri<->kanan yang dihitung sebagai osilasi
#define SAW_WINDOW_MS     800    // ... yang harus terjadi dalam waktu ini (makin kecil = hanya yang sangat rapat)
#define SAW_SPEED         (min(40, speed))   // kecepatan (%) saat "tetap lurus": maks 40, tidak lebih cepat dari V
#define SAW_CALM_BAND     1.5f   // garis dianggap tenang kalau dalam +-ini dari tengah
#define SAW_CALM_MS       300    // ... selama waktu ini: osilasi selesai, kembali ikuti garis
#define SAW_MAX_MS        5000   // batas waktu "tetap lurus" (pengaman)
#define SAW_LOCK_MS       1500   // jeda setelah sawtooth ditangani agar tidak terhitung dua kali

// ---- parameter cabang samping -| / |- ----
#define SB_MIN_W          5      // lebar kelompok sensor (sampai tepi) agar dianggap cabang samping

// ============================================================
//  TOMBOL
// ============================================================
bool lastReading[6];
bool stableState[6];
unsigned long lastChange[6];
unsigned long holdStart[6];
unsigned long lastRepeat[6];

volatile bool vbtn[6];  // tombol virtual dari dashboard (true = sedang ditekan)

bool evt[6];   // true sekali saat tombol baru ditekan
bool rep[6];   // true saat ditekan, lalu berulang saat ditahan

// besar langkah untuk tombol +/-: 1 saat ditekan sebentar,
// lalu makin besar kalau ditahan (ditahan > 1,5 dtk: 5, > 3 dtk: 10)
int stepFor(int btn) {
  unsigned long held = millis() - holdStart[btn];
  if (held > 3000) return 10;
  if (held > 1500) return 5;
  return 1;
}

void readButtons() {
  for (int i = 0; i < 6; i++) {
    evt[i] = false;
    rep[i] = false;

    bool reading = digitalRead(btnPins[i]);
    if (vbtn[i]) reading = LOW;                  // tombol virtual dari dashboard dianggap ditekan
    if (reading != lastReading[i]) {
      lastReading[i] = reading;
      lastChange[i] = millis();
    }
    if (millis() - lastChange[i] > 30 && reading != stableState[i]) {
      stableState[i] = reading;
      if (stableState[i] == LOW) {          // INPUT_PULLUP: LOW = ditekan
        evt[i] = true;
        rep[i] = true;
        holdStart[i] = millis();
        lastRepeat[i] = millis();
      }
    }
    if (stableState[i] == LOW && !evt[i] &&
        millis() - holdStart[i] > 400 && millis() - lastRepeat[i] >= 80) {
      rep[i] = true;
      lastRepeat[i] = millis();
    }
  }
}

// ============================================================
//  NILAI
// ============================================================
int speed = 40;              // kecepatan dasar, 0-100 (%)  [TUNING: 40%]
int planNumber = 1;
bool lineIsWhite = false;    // false = Black, true = White
int sp10 = SETPOINT_DEF;      // setpoint x10 (68 = 6.8), diatur di menu Setpoint
int kp10 = 60;               // Kp dalam persepuluh: 60 = 6.0 (layar: 06.0)  [TUNING: dulu 5.0]
int kd = 70;
int turnGain100 = 175;       // agresif belok di persimpangan: roda luar = V x 1.75 (175). Menu Motor                 // [TUNING: dulu 60]

// ---- TUNING tambahan ----
#define TUNE_VER        2     // naikkan angka ini kalau ingin nilai bawaan di atas menimpa nilai lama di flash (sekali saja)
#define D_FILTER        0.4f  // saringan turunan (0.1-1.0). Kecil = turunan lebih halus tapi telat; 1.0 = tanpa saringan (seperti dulu)
#define CURVE_SLOW_PCT  25    // saat garis di sensor paling pinggir, kecepatan dasar turun sampai 25%. 0 = mati
#define LOST_PIVOT_ERR  4.0f  // garis hilang setelah error > 4 sensor = keluar di tikungan: putar ke arah garis terakhir
int gainL = 100, gainR = 100;   // gain motor kiri/kanan (%), diatur menu Kal.Motor agar robot lurus

const char* members[4] = {
  "Muklis - 2040241000",
  "Jenar - 2040241000",
  "Adji - 2040241000",
  "Gadri - 2040241000"
};

// ---- simpan / muat plan (flash ESP32, tetap ada setelah dimatikan) ----
void savePlans() {
  prefs.begin("plans", false);
  prefs.putBytes("data", plans, sizeof(plans));
  prefs.putBytes("fin", finishMode, sizeof(finishMode));
  prefs.putUChar("sel", (uint8_t)planNumber);
  prefs.end();
}

void loadPlans() {
  prefs.begin("plans", false);
  if (prefs.getBytesLength("data") == sizeof(plans)) {
    prefs.getBytes("data", plans, sizeof(plans));
  }
  if (prefs.getBytesLength("fin") == sizeof(finishMode)) {
    prefs.getBytes("fin", finishMode, sizeof(finishMode));
  }
  int sel = prefs.getUChar("sel", 1);
  if (sel >= 1 && sel <= PLAN_MAX) planNumber = sel;
  prefs.end();
  for (int i = 0; i < PLAN_MAX; i++) {                 // buang data yang rusak
    if (finishMode[i] > FIN_LOST) finishMode[i] = FIN_LOST;
    if (plans[i].cnt > MAX_IDX) plans[i].cnt = 0;
    for (int k = 0; k < plans[i].cnt; k++) {
      if (plans[i].type[k] == J_T && plans[i].pref[k] <= 1) { plans[i].type[k] = J_P; plans[i].pref[k]++; }   // plan lama: T digabung ke + (kanan 0->1, kiri 1->2)
      if (plans[i].type[k] > J_P || plans[i].pref[k] > (plans[i].type[k] == J_P ? 2 : 1)) { plans[i].cnt = 0; break; }
    }
  }
}

// ---- simpan / muat setting: Kp, Kd, dan kecepatan awal (V) ----
void saveSettings() {
  prefs.begin("setting", false);
  prefs.putInt("kp10", kp10);
  prefs.putInt("kd", kd);
  prefs.putInt("gl", gainL);
  prefs.putInt("gr", gainR);
  prefs.putInt("v", speed);
  prefs.putInt("tg", turnGain100);
  prefs.putInt("sp", sp10);
  prefs.putInt("tv", TUNE_VER);
  prefs.end();
}

void loadSettings() {
  prefs.begin("setting", false);
  if (prefs.getInt("tv", 0) != TUNE_VER) {             // versi tuning baru: pakai Kp/Kd/V bawaan sekali, lalu simpan
    prefs.putInt("kp10", kp10);
    prefs.putInt("kd", kd);
    prefs.putInt("v", speed);
    prefs.putInt("tv", TUNE_VER);
  }
  kp10 = constrain(prefs.getInt("kp10", kp10), 0, 999);
  kd = constrain(prefs.getInt("kd", kd), 0, 999);
  gainL = constrain(prefs.getInt("gl", 100), MCAL_MIN, 100);
  gainR = constrain(prefs.getInt("gr", 100), MCAL_MIN, 100);
  speed = constrain(prefs.getInt("v", speed), 0, 100);
  turnGain100 = constrain(prefs.getInt("tg", turnGain100), 50, 300);
  sp10 = constrain(prefs.getInt("sp", sp10), 0, 130);
  prefs.end();
}

// ============================================================
//  BUZZER
// ============================================================
void beep(int ms) {
  unsigned long t = millis();
  while (millis() - t < (unsigned long)ms) {
    digitalWrite(PIN_BUZZER, HIGH);
    delayMicroseconds(250);
    digitalWrite(PIN_BUZZER, LOW);
    delayMicroseconds(250);
  }
}


// Satu nada (hz) selama ms; hz = 0 = diam. Buzzer harus pasif (bisa nada), bukan buzzer aktif.
static void nada(int hz, int ms) {
  unsigned long t = millis();
  if (hz == 0) { delay(ms); return; }
  unsigned long half = 500000UL / hz;                  // setengah periode (us)
  while (millis() - t < (unsigned long)ms) {
    digitalWrite(PIN_BUZZER, HIGH); delayMicroseconds(half);
    digitalWrite(PIN_BUZZER, LOW);  delayMicroseconds(half);
  }
}

// Jingle Bells (refrain), total sekitar 3 detik.
void jingleBells() {
  const int hz[]  = {330,330,330, 330,330,330, 330,392,262,294,330};
  const int len[] = {  2,  2,  4,   2,  2,  4,   2,  2,  3,  1,  4};
  const int N = sizeof(hz) / sizeof(hz[0]);
  int total = 0;
  for (int i = 0; i < N; i++) total += len[i];
  const int unit = 3000 / total;                       // ms per satuan
  for (int i = 0; i < N; i++) {
    int d = len[i] * unit;
    nada(hz[i], d - 12);
    nada(0, 12);
  }
}

// tanda finish: tiga bunyi pendek
void finishBeep() {
  for (int i = 0; i < 3; i++) { beep(120); delay(80); }
}

// ============================================================
//  MOTOR
// ============================================================
int lastL = 0, lastR = 0;    // perintah motor terakhir (%)

void pwmSetup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_L_PWM, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_MOTOR_R_PWM, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_MOTOR_L_PWM, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_MOTOR_R_PWM, 1);
#endif
}

void pwmWrite(int motor, int duty) {      // motor 0 = kiri, 1 = kanan
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(motor == 0 ? PIN_MOTOR_L_PWM : PIN_MOTOR_R_PWM, duty);
#else
  ledcWrite(motor, duty);
#endif
}

// 0-100 (%), hanya maju. Nilai di luar rentang dipotong.
void setMotor(int leftPct, int rightPct) {
  leftPct  = constrain(leftPct, 0, 100);
  rightPct = constrain(rightPct, 0, 100);
  lastL = leftPct;
  lastR = rightPct;
  digitalWrite(PIN_MOTOR_EN, (leftPct > 0 || rightPct > 0) ? HIGH : LOW);
  pwmWrite(0, leftPct * gainL * 255 / 10000);
  pwmWrite(1, rightPct * gainR * 255 / 10000);
}

void stopMotor() { setMotor(0, 0); }


// ============================================================
//  SENSOR
// ============================================================
int rawVal[NUM_SENSOR];      // indeks 0 = sensor paling kiri robot
int normVal[NUM_SENSOR];     // 0-1000, 1000 = garis
int calMin[NUM_SENSOR];
int calMax[NUM_SENSOR];
bool calibrated = false;
bool calibrating = false;

void readSensorsRaw() {
  for (int ch = 0; ch < NUM_SENSOR; ch++) {
    digitalWrite(PIN_MUX_S0, (ch >> 0) & 1);
    digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
    digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
    digitalWrite(PIN_MUX_S3, (ch >> 3) & 1);
    delayMicroseconds(10);
    int pos = SENSOR_REVERSED ? (NUM_SENSOR - 1 - ch) : ch;
    rawVal[pos] = analogRead(PIN_SENSOR_SIG);
  }
}

// 0 = jalur sensor putus/korslet ke GND: bukan nilai asli. 4095 sah (hitam pekat bisa menjenuhkan ADC)
bool rawValid(int v) { return v > 5; }

void updateNorm() {
  bool dead[NUM_SENSOR];
  for (int i = 0; i < NUM_SENSOR; i++) {
    int mn = calMin[i], range = calMax[i] - calMin[i];
    bool weak = !calibrating && range < CAL_RANGE;           // selisih lantai-garis terlalu kecil: dianggap mati, jangan sumbang garis palsu
    dead[i] = !SENSOR_ON[i] || !rawValid(rawVal[i]) || weak;   // sensor mati/lemah, atau terbaca 0 saat ini: diisi dari tetangga
    if (dead[i]) continue;
    if (range < CAL_RANGE) { mn = 0; range = 4095; }         // hanya saat kalibrasi berjalan: skala mentah supaya batang tidak meledak
    long v = (long)(rawVal[i] - mn) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (!SENSOR_HIGH_IS_DARK) v = 1000 - v;
    if (lineIsWhite) v = 1000 - v;
    normVal[i] = (int)v;
  }
  for (int i = 0; i < NUM_SENSOR; i++) {              // sensor mati: interpolasi garis lurus antara sensor hidup terdekat kiri dan kanan
    if (!dead[i]) continue;
    int a = i - 1, b = i + 1;
    while (a >= 0 && dead[a]) a--;
    while (b < NUM_SENSOR && dead[b]) b++;
    if (a < 0 || b >= NUM_SENSOR) normVal[i] = 0;          // sensor mati di ujung: 0, bukan salinan tetangga (salinan menggeser posisi)
    else normVal[i] = normVal[a] + (normVal[b] - normVal[a]) * (i - a) / (b - a);
  }
}

// posisi garis dalam satuan sensor (0 = paling kiri, 13 = paling kanan)
// Hanya jendela 5 sensor yang paling kuat yang dihitung, jadi satu sensor liar (glitch) di sisi lain
// tidak ikut menarik rata-rata ke arah yang salah.
#define POS_WINDOW 5
bool computePosition(float &pos) {
  long bestSum = 0, bestW = 0;
  for (int s = 0; s + POS_WINDOW <= NUM_SENSOR; s++) {
    long sum = 0, wsum = 0;
    for (int i = s; i < s + POS_WINDOW; i++) {
      int n = normVal[i];
      if (n < 200) n = 0;                             // buang noise kecil
      sum += n;
      wsum += (long)n * i;
    }
    if (sum > bestSum) { bestSum = sum; bestW = wsum; }
  }
  if (bestSum < 500) return false;                    // garis tidak terlihat
  pos = (float)bestW / (float)bestSum;
  return true;
}

// Rata-rata klaster: nilai "rendah" (lantai) dan "tinggi" (garis) dirata-rata terpisah, jadi lonjakan noise tidak ikut menentukan ambang.
long calSumLo[NUM_SENSOR], calSumHi[NUM_SENSOR];
int calNLo[NUM_SENSOR], calNHi[NUM_SENSOR], calRef[NUM_SENSOR];

void sampleCalib() {
  readSensorsRaw();
  for (int i = 0; i < NUM_SENSOR; i++) {
    if (!rawValid(rawVal[i])) continue;                // jangan biarkan glitch merusak min/max kalibrasi
    if (rawVal[i] < calMin[i]) calMin[i] = rawVal[i];
    if (rawVal[i] > calMax[i]) calMax[i] = rawVal[i];
    int range = calMax[i] - calMin[i];
    if (range < CAL_RANGE) continue;                   // belum ada selisih berarti: belum bisa dibagi dua klaster
    if (range > calRef[i] * 5 / 4) {                   // rentang tumbuh >25%: klaster lama tidak valid, ulang
      calSumLo[i] = calSumHi[i] = 0; calNLo[i] = calNHi[i] = 0; calRef[i] = range;
    }
    if (rawVal[i] <= calMin[i] + range / 4)      { calSumLo[i] += rawVal[i]; calNLo[i]++; }
    else if (rawVal[i] >= calMax[i] - range / 4) { calSumHi[i] += rawVal[i]; calNHi[i]++; }   // sampel tepi garis (tengah) dibuang
  }
}

int weakCount() {
  int n = 0;
  for (int i = 0; i < NUM_SENSOR; i++)
    if (SENSOR_ON[i] && calMax[i] - calMin[i] < CAL_RANGE) n++;
  return n;
}

void startCalib() {
  for (int i = 0; i < NUM_SENSOR; i++) {
    calMin[i] = 4095; calMax[i] = 0;
    calSumLo[i] = calSumHi[i] = 0; calNLo[i] = calNHi[i] = 0; calRef[i] = 0;
  }
  calibrating = true;
  calibrated = false;
}

void stopCalib() {
  if (calibrating) {
    for (int i = 0; i < NUM_SENSOR; i++) {             // min/maks diganti rata-rata klaster (butuh >=5 sampel tiap sisi, kalau tidak pakai min/maks)
      if (calNLo[i] < 5 || calNHi[i] < 5) continue;
      int lo = calSumLo[i] / calNLo[i], hi = calSumHi[i] / calNHi[i];
      if (hi - lo >= CAL_RANGE) { calMin[i] = lo; calMax[i] = hi; }
    }
    calibrating = false;
    calibrated = true;
  }
}

// ============================================================
//  REKAM / UJI INDEKS: robot "dilatih" dengan digeser pakai tangan melewati persimpangan.
//  Yang disimpan per jenis: pola sensor saat persimpangan paling jelas (peak) dan apakah ada garis di depan setelah lewat (ahead).
// ============================================================
#define TPL_N 4
const char* const tplName[TPL_N] = {"Y", "T / +", "-| kiri", "|- kanan"};
struct Tpl { uint16_t peak; uint8_t ahead; uint8_t valid; };
Tpl tpl[TPL_N];

void saveTemplates() {
  prefs.begin("tpl", false);
  prefs.putBytes("t", tpl, sizeof(tpl));
  prefs.end();
}

void loadTemplates() {
  prefs.begin("tpl", false);
  if (prefs.getBytesLength("t") == sizeof(tpl)) prefs.getBytes("t", tpl, sizeof(tpl));
  prefs.end();
}

uint16_t sensorMask() {                               // bit i = sensor ke-(i+1) melihat garis
  uint16_t m = 0;
  for (int i = 0; i < NUM_SENSOR; i++) if (normVal[i] > ON_THRESH) m |= (uint16_t)1 << i;
  return m;
}

// pola dengan sensor aktif terbanyak (minimal 4) selama rekaman/uji
uint16_t trkPeak = 0;
int trkPeakCnt = 0;
unsigned long trkSince = 0;                            // sejak kapan >= 4 sensor menyala terus-menerus
void trackReset() { trkPeak = 0; trkPeakCnt = 0; trkSince = 0; }
void trackFeed(uint16_t m, int c) {
  if (c < 4) { trkSince = 0; return; }
  if (!trkSince) trkSince = millis() | 1;
  if (millis() - trkSince < 40) return;                // lonjakan noise sesaat tidak dihitung sebagai persimpangan
  if (c > trkPeakCnt) { trkPeakCnt = c; trkPeak = m; }
}

// tebak jenis persimpangan dari pola puncak + ada tidaknya garis di depan. Mengembalikan -1 kalau kurang mirip.
int classifyJunction(uint16_t pk, bool ahead, int &pct) {
  int best = -1;
  pct = 0;
  for (int t = 0; t < TPL_N; t++) {
    if (!tpl[t].valid) continue;
    int s = (NUM_SENSOR - __builtin_popcount((uint16_t)(pk ^ tpl[t].peak))) * 100 / NUM_SENSOR;
    if (ahead != (tpl[t].ahead != 0)) s /= 2;         // T dan + sama di puncak: dibedakan oleh garis di depan
    if (best < 0 || s > pct) { best = t; pct = s; }
  }
  return pct >= 60 ? best : -1;
}

enum RecState { REC_PICK, REC_RUN };
RecState recState = REC_PICK;
int recType = 0;
bool ujiDone = false;
int ujiType = -1, ujiPct = 0;
unsigned long ujiCalm = 0, ujiArm = 0;
bool ujiArmed = false;                                // siap menguji setelah robot diam di garis biasa (<= 3 sensor) selama 300 ms
int ujiNow = 0;                                       // jumlah sensor menyala saat ini (untuk layar)
bool anyTpl() { for (int t = 0; t < TPL_N; t++) if (tpl[t].valid) return true; return false; }
void ujiReset() { trackReset(); ujiDone = false; ujiType = -1; ujiPct = 0; ujiCalm = 0; ujiArm = 0; ujiArmed = false; }

// dipanggil tiap siklus saat di layar Rekam / Uji
void recSense() { trackFeed(sensorMask(), __builtin_popcount(sensorMask())); }
void ujiSense() {
  if (ujiDone) return;
  uint16_t m = sensorMask();
  int c = __builtin_popcount(m);
  ujiNow = c;
  if (!ujiArmed) {                                    // belum mulai: tunggu robot tenang di garis biasa dulu
    if (c > 3) ujiArm = 0;
    else if (!ujiArm) ujiArm = millis() | 1;
    else if (millis() - ujiArm >= 300) { ujiArmed = true; trackReset(); }
    return;
  }
  trackFeed(m, c);
  if (trkPeakCnt >= 4 && c <= 3) {                    // sudah melewati persimpangan dan kembali ke garis biasa
    if (!ujiCalm) ujiCalm = millis() | 1;
    else if (millis() - ujiCalm >= 150) {
      ujiType = classifyJunction(trkPeak, c >= 1, ujiPct);
      ujiDone = true;
      beep(60);
    }
  } else {
    ujiCalm = 0;
  }
}

// ============================================================
//  SCREEN
// ============================================================

// item halaman utama
enum { ITEM_TEAM, ITEM_MENU, ITEM_V, ITEM_PLAN, ITEM_START, ITEM_COLOR };
int cursor = ITEM_V;

enum McState { MC_IDLE, MC_RUN, MC_DIR, MC_AMT };   // kalibrasi motor: menunggu OK / lurus? / belok ke mana? / seberapa?
McState mcState = MC_IDLE;
bool mcLeftFaster = false;           // jawaban arah belok: true = robot belok kanan (motor kiri lebih cepat)
int testL = 0, testR = 0;            // nilai tes motor (%)
int confirmKind = 0;                 // isi tabel konfirmasi: 0 = reset, 1 = start tanpa kalibrasi
int juncType = J_Y;                  // jenis persimpangan yang sedang diatur
int editIdx = -1;                    // indeks yang sedang diubah, -1 = menambah indeks baru
unsigned long lastUpdate = 0;

int itemCount() {
  switch (screen) {
    case SCREEN_HOME:    return 6;
    case SCREEN_MENU:    return 9;
    case SCREEN_REC:     return recState == REC_PICK ? TPL_N : 1;
    case SCREEN_UJI:     return 1;
    case SCREEN_MCAL:    return mcState == MC_IDLE ? 1 : (mcState == MC_AMT ? 3 : 2);
    case SCREEN_MOTOR:   return 4;   // Kiri, Kanan, Belok, Simpan
    case SCREEN_CALIB:   return 1;
    case SCREEN_SETTING: return 3;   // Kp, Kd, Simpan setting
    case SCREEN_SETPOINT: return 2;  // Setpoint, Simpan setting
    case SCREEN_CONFIRM: return 2;   // Ya / Tidak
    case SCREEN_PLAN:    return PLAN_ITEMS;
    case SCREEN_IDXLIST: return plans[planNumber - 1].cnt;      // satu item per indeks (0 = kosong)
    case SCREEN_PLANSEL: return PLAN_MAX;
    case SCREEN_IDXCFG:  return 4;                               // Y, Garis sawtooth, Persimpangan -|, T / +
    case SCREEN_FINISH:  return 2;                               // Semua indeks selesai / Line lost
    case SCREEN_JUNC:    return (juncType == J_P ? 3 : 2) + (editIdx >= 0 ? 1 : 0);            // kanan, kiri (+ Hapus saat mengubah)
    default:             return 0;   // halaman tanpa item, kembali dengan tombol BACK
  }
}

bool bootCalib = true;                 // true sampai kalibrasi pertama setelah boot ditutup dengan BACK
void gotoScreen(Screen s, int cur) {
  if (screen == SCREEN_MOTOR || screen == SCREEN_MCAL) { stopMotor(); testL = 0; testR = 0; }
  if (s == SCREEN_MCAL) mcState = MC_IDLE;
  if (s == SCREEN_REC) { recState = REC_PICK; trackReset(); }
  if (s == SCREEN_UJI) ujiReset();
  if (screen == SCREEN_CALIB) stopCalib();
  screen = s;
  cursor = cur;
}

void goBack() {
  switch (screen) {
    case SCREEN_TEAM:    gotoScreen(SCREEN_HOME, ITEM_TEAM); break;
    case SCREEN_MENU:    gotoScreen(SCREEN_HOME, ITEM_MENU); break;
    case SCREEN_SENSOR:  gotoScreen(SCREEN_MENU, 0); break;
    case SCREEN_MOTOR:   gotoScreen(SCREEN_MENU, 1); break;
    case SCREEN_MCAL:    gotoScreen(SCREEN_MENU, 4); break;
    case SCREEN_CALIB:
      if (bootCalib) { bootCalib = false; gotoScreen(SCREEN_HOME, ITEM_START); }   // kalibrasi pertama setelah boot: selesai -> beranda
      else gotoScreen(SCREEN_MENU, 2);
      break;
    case SCREEN_REC:
      if (recState == REC_RUN) { recState = REC_PICK; cursor = recType; }   // batal merekam
      else gotoScreen(SCREEN_MENU, 5);
      break;
    case SCREEN_UJI:     gotoScreen(SCREEN_MENU, 6); break;
    case SCREEN_SETTING: gotoScreen(SCREEN_MENU, 3); break;
    case SCREEN_SETPOINT: gotoScreen(SCREEN_MENU, 8); break;
    case SCREEN_PLAN:    gotoScreen(SCREEN_HOME, ITEM_PLAN); break;
    case SCREEN_PLANSEL: gotoScreen(SCREEN_PLAN, 0); break;
    case SCREEN_IDXCFG:  gotoScreen(SCREEN_PLAN, 1); break;
    case SCREEN_IDXLIST: gotoScreen(SCREEN_PLAN, 2); break;
    case SCREEN_FINISH:  gotoScreen(SCREEN_PLAN, 3); break;
    case SCREEN_JUNC:
      if (editIdx >= 0) gotoScreen(SCREEN_IDXLIST, editIdx);   // batal mengubah
      else              gotoScreen(SCREEN_IDXCFG, juncType == J_Y ? 0 : juncType == J_S ? 1 : juncType == J_B ? 2 : 3);    // batal menambah
      break;
    case SCREEN_CONFIRM:
      if (confirmKind == 1)      gotoScreen(SCREEN_HOME, ITEM_START);
      else if (confirmKind == 2) gotoScreen(SCREEN_PLAN, 5);
      else                       gotoScreen(SCREEN_MENU, 7);
      break;
    default: break;
  }
}

// ============================================================
//  LAYAR -> BROWSER (WiFi)
// ============================================================
volatile unsigned long webSeen = 0;   // terakhir ada permintaan dari browser (0 = belum pernah)
volatile uint32_t frameSeq = 0;       // naik tiap layar berubah
uint8_t wifiFrame[1024];              // salinan layar terakhir
volatile bool otaBusy = false;        // upload lewat WiFi sedang berjalan: robot dihentikan

void linkPoll() {
  if (webSeen != 0 && millis() - webSeen > 3000) {     // browser hilang: lepaskan semua tombol virtual
    for (int i = 0; i < 6; i++) vbtn[i] = false;
  }
}

// base64 dari 1024 byte layar -> 1368 karakter + NUL. Mengembalikan panjangnya.
int b64Frame(const uint8_t* b, char* out) {
  static const char tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  int n = 0;
  for (int i = 0; i < 1024; i += 3) {
    uint32_t v = (uint32_t)b[i] << 16;
    if (i + 1 < 1024) v |= (uint32_t)b[i + 1] << 8;
    if (i + 2 < 1024) v |= b[i + 2];
    out[n++] = tab[(v >> 18) & 63];
    out[n++] = tab[(v >> 12) & 63];
    out[n++] = (i + 1 < 1024) ? tab[(v >> 6) & 63] : '=';
    out[n++] = (i + 2 < 1024) ? tab[v & 63] : '=';
  }
  out[n] = 0;
  return n;
}

void flushDisplay() {
  uint8_t* b = display.getBuffer();
  if (memcmp(b, wifiFrame, 1024) != 0) {
    memcpy(wifiFrame, b, 1024);
    frameSeq++;
  }
}

// ============================================================
//  WIFI: robot membuat WiFi sendiri, dashboard di browser (http://192.168.4.1), upload lewat WiFi (OTA)
// ============================================================
const char* WIFI_SSID = "SpeedBot";
const char* WIFI_PASS = "12345678";          // minimal 8 karakter
const char* OTA_PASS  = "kelompok2";          // password untuk upload lewat WiFi
WebServer server(80);

// Log kejadian persimpangan: dicetak ke Serial DAN ditampilkan di dashboard (ring 24 baris terakhir)
#define EVT_N 24
char evtBuf[EVT_N][72];
volatile uint32_t evtSeq = 0;
void logEvt(const char* fmt, ...) {
  char tmp[64];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof(tmp), fmt, ap); va_end(ap);
  char *slot = evtBuf[evtSeq % EVT_N];
  snprintf(slot, sizeof(evtBuf[0]), "[%lu.%01lus] %s", millis() / 1000, (millis() / 100) % 10, tmp);
  Serial.println(slot);
  evtSeq = evtSeq + 1;
}

const char* dashPage();                       // isi halaman ada di akhir file

void handleRoot() { server.send_P(200, "text/html", dashPage()); }

void applyMask() {                            // m = bit tombol yang sedang ditekan (urutan BTN_*)
  if (server.hasArg("m")) {
    int m = server.arg("m").toInt();
    for (int i = 0; i < 6; i++) vbtn[i] = (m >> i) & 1;
  }
  webSeen = millis() | 1;                     // | 1 supaya tidak pernah 0
}

void handleFrame() {
  applyMask();
  uint32_t seq = frameSeq;
  if (server.hasArg("s") && (uint32_t)server.arg("s").toInt() == seq) {
    server.send(204, "text/plain", "");       // layar belum berubah
    return;
  }
  static char out[1372];
  b64Frame(wifiFrame, out);
  server.send(200, "text/plain", String(seq) + ":" + out);
}

void handleLog() {                            // baris pertama = jumlah total kejadian, sisanya "nomor:teks" mulai dari ?n=
  uint32_t total = evtSeq;
  uint32_t n = server.hasArg("n") ? (uint32_t)server.arg("n").toInt() : 0;
  if (total > EVT_N && n < total - EVT_N) n = total - EVT_N;
  String o = String(total) + "\n";
  for (uint32_t k = n; k < total; k++) { o += String(k); o += ":"; o += evtBuf[k % EVT_N]; o += "\n"; }
  server.send(200, "text/plain", o);
}

void handleMask() {
  applyMask();
  server.send(204, "text/plain", "");
}

// WiFi dan OTA dijalankan di core 0, supaya loop kontrol robot (core 1) tidak terganggu
void webTask(void*) {
  for (;;) {
    server.handleClient();
    ArduinoOTA.handle();
    delay(2);
  }
}

void wifiBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  server.on("/", handleRoot);
  server.on("/f", handleFrame);
  server.on("/m", handleMask);
  server.on("/l", handleLog);
  server.begin();
  ArduinoOTA.setHostname("robot-kelompok2");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { otaBusy = true; stopMotor(); });
  ArduinoOTA.onEnd([]() { otaBusy = false; });
  ArduinoOTA.onError([](ota_error_t e) { otaBusy = false; });
  ArduinoOTA.begin();
  Serial.printf("WiFi: %s  password: %s  buka http://%s\n", WIFI_SSID, WIFI_PASS, WiFi.softAPIP().toString().c_str());
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}
// ============================================================
//  GAMBAR
// ============================================================
// teks di posisi x, kotak muncul jika dipilih
void drawItemAt(const char* text, int x, int y, bool selected) {
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  display.setCursor(x, y);
  display.print(text);
  if (selected) display.drawRect(x - 3, y - 3, w + 6, 14, SSD1306_WHITE);
}

// teks rata kiri atau kanan, 3 px dari tepi layar
void drawItem(const char* text, int y, bool alignRight, bool selected) {
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  int x = alignRight ? 128 - 3 - (int)w : 3;
  drawItemAt(text, x, y, selected);
}

void beginDraw() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);          // teks yang melewati tepi layar dipotong, tidak turun ke baris bawah
}

void showMsg(const char* text) {
  beginDraw();
  display.setCursor(0, 28);
  display.print(text);
  flushDisplay();
  beep(150);
  delay(850);                          // total pesan sekitar 1 detik
}

void drawHome() {
  beginDraw();

  // baris 1: teks berjalan selebar layar (dua salinan teks agar terlihat menyambung)
  const char* nama = "Kelompok 2 Line Follower    ";   // 28 karakter = 168 px
  const int W = 168;
  int off = (millis() / 50) % W;
  display.setCursor(-off, 3);
  display.print(nama);
  display.setCursor(W - off, 3);
  display.print(nama);
  if (cursor == ITEM_TEAM) display.drawRect(0, 0, 128, 14, SSD1306_WHITE);

  // baris 2: menu di kiri, V di tengah
  drawItem("Menu", 28, false, cursor == ITEM_MENU);

  char vtxt[8];
  snprintf(vtxt, sizeof(vtxt), "V:%03d", speed);
  display.setTextSize(2);
  display.setCursor(34, 24);
  display.print(vtxt);
  if (cursor == ITEM_V) display.drawRect(32, 21, 64, 22, SSD1306_WHITE);
  display.setTextSize(1);

  // baris 3
  char planText[12];
  snprintf(planText, sizeof(planText), "Plan:%d", planNumber);
  drawItemAt(planText, 3, 52, cursor == ITEM_PLAN);
  drawItemAt("Start", 49, 52, cursor == ITEM_START);
  drawItem(lineIsWhite ? "White" : "Black", 52, true, cursor == ITEM_COLOR);

  flushDisplay();
}

void drawTeam() {
  beginDraw();
  for (int i = 0; i < 4; i++) {
    display.setCursor(0, 2 + i * 11);
    display.print(members[i]);
  }
  flushDisplay();
}

// ikon menu 40x40 (urut: Sensor, Motor, Kalibrasi, Setting, Kal.Motor, Rekam, Uji, Reset, Setpoint)
const unsigned char ico_sensor[] PROGMEM = {
  0x00, 0x1F, 0xFF, 0xF8, 0x00, 0x00, 0x7F, 0xFF, 0xFE, 0x00, 0x00, 0x7F, 0xFF, 0xFE, 0x00, 0x00, 0x7F, 0xFF, 0xFE, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0xFF, 0xF8, 0x00, 0x00, 0x3F, 0xFF, 0xFC, 0x00, 0x00, 0x1F, 0xFF, 0xF8, 0x00,
  0x00, 0x1F, 0xFF, 0xF8, 0x00, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x00, 0x07, 0xFF, 0xE0, 0x00,
  0x00, 0x01, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x0E, 0x00, 0x00, 0x78, 0x00, 0x1E, 0x00, 0x00, 0x7E, 0x00, 0x7E, 0x00,
  0x00, 0x3F, 0xC3, 0xFC, 0x00, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x00, 0x03, 0xFF, 0xC0, 0x00, 0x06, 0x00, 0x7E, 0x00, 0x60,
  0x0F, 0x00, 0x00, 0x00, 0xF0, 0x07, 0x80, 0x00, 0x01, 0xE0, 0x03, 0xE0, 0x00, 0x07, 0xC0, 0x01, 0xF8, 0x00, 0x1F, 0x80,
  0x00, 0xFF, 0x81, 0xFF, 0x00, 0xE0, 0x3F, 0xFF, 0xFC, 0x07, 0xF0, 0x0F, 0xFF, 0xF0, 0x0F, 0xF8, 0x00, 0xFF, 0x00, 0x1F,
  0x3E, 0x00, 0x00, 0x00, 0x7C, 0x1F, 0x00, 0x00, 0x00, 0xF8, 0x0F, 0xC0, 0x00, 0x03, 0xF0, 0x03, 0xF8, 0x00, 0x1F, 0xC0,
  0x01, 0xFF, 0xFF, 0xFF, 0x80, 0x00, 0x3F, 0xFF, 0xFC, 0x00, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x00,
};
const unsigned char ico_motor[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0xFF, 0x00, 0x00, 0x00, 0x10, 0x01, 0x00, 0x00, 0x03, 0xFF, 0xFF, 0xF8, 0x00,
  0x07, 0xFF, 0xFF, 0xFC, 0x00, 0x1F, 0x00, 0x00, 0x1C, 0x00, 0x7F, 0xFF, 0xFF, 0xFF, 0x00, 0xF1, 0xFF, 0xFF, 0xFB, 0x00,
  0xF1, 0xFF, 0xFF, 0xFD, 0x00, 0xF1, 0xFF, 0xFF, 0xF1, 0xE0, 0xF1, 0xC0, 0x00, 0xFD, 0xE0, 0xF1, 0xFF, 0xFF, 0xF9, 0xE7,
  0xF1, 0xFF, 0xFF, 0xF9, 0xFF, 0xF1, 0xC0, 0x00, 0xFD, 0xF9, 0xF1, 0xFF, 0xFF, 0xF1, 0xEF, 0xF1, 0xFF, 0xFF, 0xFD, 0xE6,
  0xF1, 0xC0, 0x00, 0xF9, 0xE0, 0xF1, 0xFF, 0xFF, 0xF9, 0xC0, 0xF1, 0xFF, 0xFF, 0xFD, 0x00, 0x71, 0xFF, 0xFF, 0xF3, 0x00,
  0x3F, 0x00, 0x00, 0x1E, 0x00, 0x06, 0x00, 0x00, 0x0C, 0x00, 0x03, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
const unsigned char ico_kalib[] PROGMEM = {
  0x07, 0xF0, 0x00, 0x00, 0x00, 0x03, 0xF8, 0x7E, 0x00, 0x00, 0x01, 0xFC, 0x7E, 0x00, 0x00, 0x00, 0xFE, 0x7E, 0x00, 0x00,
  0x00, 0x7F, 0x7F, 0x00, 0x00, 0x00, 0x3F, 0x7F, 0x83, 0x80, 0x80, 0x3F, 0x3F, 0xEF, 0xC0, 0xC0, 0x7F, 0x27, 0xFF, 0xE0,
  0xE0, 0xFF, 0x00, 0x7F, 0xE0, 0xF1, 0xFF, 0x3F, 0x9F, 0xE0, 0xFB, 0xFF, 0xBF, 0xEF, 0xC0, 0xFF, 0xFF, 0xC1, 0xF7, 0xC0,
  0x7F, 0xFF, 0xE0, 0x7B, 0x80, 0x3F, 0xFF, 0xF0, 0x3D, 0xC0, 0x3F, 0xFF, 0xF8, 0x1D, 0xC0, 0x0F, 0xFF, 0x3C, 0x0E, 0xE0,
  0x01, 0x7E, 0x5E, 0x0E, 0xF0, 0x78, 0x1C, 0xEF, 0x06, 0xFE, 0x7E, 0x4E, 0xF7, 0x86, 0x7E, 0x7E, 0xE7, 0x3B, 0xC6, 0x7E,
  0x7E, 0xE3, 0x9D, 0xE6, 0x7E, 0x7E, 0x61, 0xCE, 0xF2, 0x7E, 0x7F, 0x60, 0xE7, 0x78, 0xFE, 0x1F, 0x60, 0x73, 0xBC, 0xF8,
  0x07, 0x70, 0x39, 0xDE, 0x60, 0x03, 0x38, 0x1C, 0xEF, 0x00, 0x03, 0xB8, 0x0E, 0x73, 0xC0, 0x03, 0xDE, 0x07, 0x3F, 0xF8,
  0x03, 0xCF, 0x03, 0x9F, 0xFC, 0x03, 0xE7, 0xF9, 0xDF, 0xFE, 0x07, 0xF9, 0xFC, 0xFF, 0xFE, 0x07, 0xFC, 0x00, 0x7E, 0x0F,
  0x07, 0xFF, 0xC3, 0x3C, 0x0F, 0x03, 0xFF, 0xFF, 0xBC, 0x0F, 0x01, 0xC1, 0xFF, 0xBC, 0x0F, 0x00, 0x00, 0xFF, 0x1E, 0x0F,
  0x00, 0x00, 0x7E, 0x1F, 0x1E, 0x00, 0x00, 0x7E, 0x0F, 0xFE, 0x00, 0x00, 0x7E, 0x07, 0xFC, 0x00, 0x00, 0x00, 0x03, 0xF0,
};
const unsigned char ico_setting[] PROGMEM = {
  0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x3C, 0x67, 0x3C, 0x00, 0x00, 0x7E, 0xE7, 0x7F, 0x00,
  0x00, 0xE7, 0xE7, 0xF7, 0x00, 0x00, 0xC7, 0xC3, 0xE3, 0x80, 0x00, 0xE0, 0x00, 0x03, 0x00, 0x00, 0xE0, 0x00, 0x07, 0x00,
  0x0F, 0xE0, 0x3C, 0x07, 0xF8, 0x1F, 0xC1, 0xFF, 0x83, 0xF8, 0x3B, 0x87, 0xFF, 0xE1, 0xDC, 0x30, 0x0F, 0x80, 0xF0, 0x0C,
  0x38, 0x1F, 0x80, 0x38, 0x0E, 0x3C, 0x39, 0xC0, 0x1C, 0x3C, 0x1C, 0x30, 0xC0, 0x0C, 0x38, 0x0C, 0x70, 0xE0, 0x0E, 0x30,
  0x7C, 0x60, 0x7C, 0x06, 0x38, 0xFC, 0x60, 0x7E, 0x06, 0x3F, 0xF8, 0xE0, 0xE7, 0x07, 0x1F, 0xC0, 0xE0, 0xC3, 0xFF, 0x03,
  0xC0, 0xE0, 0xC3, 0xFF, 0x03, 0xF8, 0xE0, 0xE7, 0x07, 0x1F, 0xFC, 0x60, 0x7E, 0x06, 0x3F, 0x1C, 0x60, 0x7C, 0x06, 0x3E,
  0x0C, 0x70, 0xE0, 0x0E, 0x30, 0x1C, 0x30, 0xC0, 0x0C, 0x38, 0x3C, 0x39, 0xC0, 0x1C, 0x3C, 0x30, 0x1F, 0x80, 0x38, 0x1C,
  0x30, 0x0F, 0x80, 0xF0, 0x0C, 0x3B, 0x87, 0xFF, 0xE1, 0xDC, 0x1F, 0xC1, 0xFF, 0x83, 0xF8, 0x0F, 0xE0, 0x3C, 0x07, 0xF8,
  0x00, 0xE0, 0x00, 0x07, 0x00, 0x00, 0xE0, 0x00, 0x07, 0x00, 0x00, 0xC7, 0xC3, 0xE3, 0x00, 0x00, 0xEF, 0xE7, 0xE7, 0x00,
  0x00, 0x7E, 0xE7, 0x7F, 0x00, 0x00, 0x3C, 0xE7, 0x3C, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x00,
};
const unsigned char ico_reset[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x3C, 0x01, 0x80, 0x00, 0x07, 0xFF, 0xC3, 0x80, 0x00, 0x1F, 0xFF, 0xFF, 0xC0,
  0x00, 0x7F, 0xFF, 0xFF, 0xC0, 0x00, 0xFF, 0xFF, 0xFF, 0xC0, 0x01, 0xFF, 0xFF, 0xFF, 0xC0, 0x03, 0xFF, 0x00, 0xFF, 0xC0,
  0x07, 0xF8, 0x00, 0x7F, 0xC0, 0x0F, 0xF0, 0x00, 0xFF, 0xC0, 0x0F, 0xE0, 0x01, 0xFF, 0xC0, 0x1F, 0xC0, 0x03, 0xFF, 0xC0,
  0x3F, 0x80, 0x03, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00,
  0x7E, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00,
  0x7C, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x3E, 0x7C, 0x00, 0x00, 0x00, 0x3E, 0x7C, 0x00, 0x00, 0x00, 0x3E,
  0x7E, 0x00, 0x00, 0x00, 0x7E, 0x7E, 0x00, 0x00, 0x00, 0x7E, 0x7E, 0x00, 0x00, 0x00, 0x7E, 0x3F, 0x00, 0x00, 0x00, 0xFC,
  0x3F, 0x00, 0x00, 0x00, 0xFC, 0x1F, 0x80, 0x00, 0x01, 0xF8, 0x1F, 0xC0, 0x00, 0x03, 0xF8, 0x0F, 0xE0, 0x00, 0x07, 0xF0,
  0x07, 0xF0, 0x00, 0x1F, 0xE0, 0x07, 0xFC, 0x00, 0x3F, 0xE0, 0x03, 0xFF, 0xC3, 0xFF, 0xC0, 0x01, 0xFF, 0xFF, 0xFF, 0x80,
  0x00, 0x7F, 0xFF, 0xFE, 0x00, 0x00, 0x3F, 0xFF, 0xFC, 0x00, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x00, 0x01, 0xFF, 0x80, 0x00,
};
const unsigned char ico_mcal[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xC3, 0x00, 0x00,
  0x00, 0x00, 0xC3, 0x00, 0x00, 0x00, 0x87, 0x81, 0xE1, 0x00, 0x01, 0xFF, 0x00, 0xFF, 0x80, 0x03, 0x78, 0x00, 0x1E, 0xC0,
  0x06, 0x00, 0x00, 0x00, 0x60, 0x0C, 0x00, 0x00, 0x00, 0x30, 0x0C, 0x00, 0x00, 0x00, 0x30, 0x0C, 0x00, 0x00, 0x00, 0x30,
  0x06, 0x00, 0xFF, 0x00, 0x60, 0x06, 0x03, 0xC3, 0xC0, 0x60, 0x0C, 0x07, 0x00, 0xE0, 0x30, 0x0C, 0x0C, 0x00, 0x30, 0x30,
  0x18, 0x1F, 0xF0, 0x38, 0x18, 0x38, 0x1F, 0xF0, 0x18, 0x1C, 0xF1, 0xFF, 0xFF, 0xF8, 0x0F, 0xCF, 0xFF, 0xFF, 0xFC, 0x03,
  0xFF, 0xE0, 0x00, 0x0F, 0xFF, 0xF1, 0xE7, 0xFF, 0xE7, 0xFF, 0x31, 0xEF, 0xFF, 0xF7, 0x8F, 0xF1, 0xE0, 0x00, 0x07, 0x8F,
  0xF1, 0xEF, 0xFF, 0xF7, 0xFF, 0xF1, 0xE0, 0x00, 0x07, 0xFF, 0xF1, 0xEF, 0xFF, 0xF7, 0x8F, 0xF1, 0xE7, 0xFF, 0xE7, 0x8F,
  0xF1, 0xE7, 0xFF, 0xE7, 0xFF, 0xF1, 0xEF, 0xFF, 0xE7, 0x8F, 0xF1, 0xE0, 0x00, 0x07, 0x8F, 0x31, 0xEF, 0xFF, 0xF7, 0x8F,
  0x39, 0xE0, 0x00, 0x0E, 0x00, 0x1F, 0xFF, 0xFF, 0xFC, 0x00, 0x07, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x0C, 0x00, 0xC0, 0x00,
  0x00, 0x0C, 0x00, 0xC0, 0x00, 0x00, 0x0F, 0xFF, 0xC0, 0x00, 0x00, 0x07, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
const unsigned char ico_rec[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00,
  0x00, 0x07, 0xFF, 0xE0, 0x00, 0x00, 0x1F, 0xFF, 0xF8, 0x00, 0x00, 0x3F, 0xFF, 0xFC, 0x00, 0x00, 0x7F, 0x00, 0xFE, 0x00,
  0x00, 0xFC, 0x00, 0x3F, 0x00, 0x01, 0xF0, 0x00, 0x0F, 0x80, 0x03, 0xE0, 0x00, 0x07, 0xC0, 0x07, 0xC0, 0x00, 0x03, 0xE0,
  0x07, 0x80, 0x7E, 0x01, 0xE0, 0x0F, 0x80, 0xFF, 0x01, 0xF0, 0x0F, 0x03, 0xFF, 0xC0, 0xF0, 0x0F, 0x03, 0xFF, 0xC0, 0xF0,
  0x1E, 0x07, 0xFF, 0xE0, 0x78, 0x1E, 0x0F, 0xFF, 0xF0, 0x78, 0x1E, 0x0F, 0xFF, 0xF0, 0x78, 0x1E, 0x0F, 0xFF, 0xF0, 0x78,
  0x1E, 0x0F, 0xFF, 0xF0, 0x78, 0x1E, 0x0F, 0xFF, 0xF0, 0x78, 0x1E, 0x0F, 0xFF, 0xF0, 0x78, 0x1E, 0x07, 0xFF, 0xE0, 0x78,
  0x0F, 0x03, 0xFF, 0xC0, 0xF0, 0x0F, 0x03, 0xFF, 0xC0, 0xF0, 0x0F, 0x80, 0xFF, 0x01, 0xF0, 0x07, 0x80, 0x7E, 0x01, 0xE0,
  0x07, 0xC0, 0x00, 0x03, 0xE0, 0x03, 0xE0, 0x00, 0x07, 0xC0, 0x01, 0xF0, 0x00, 0x0F, 0x80, 0x00, 0xFC, 0x00, 0x3F, 0x00,
  0x00, 0x7F, 0x00, 0xFE, 0x00, 0x00, 0x3F, 0xFF, 0xFC, 0x00, 0x00, 0x1F, 0xFF, 0xF8, 0x00, 0x00, 0x07, 0xFF, 0xE0, 0x00,
  0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
const unsigned char ico_uji[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x0F, 0xC0, 0x00, 0x00, 0x00, 0x3F, 0xF0, 0x00, 0x00, 0x00, 0xFF, 0xFC, 0x00, 0x00, 0x01, 0xFF, 0xFE, 0x00, 0x00,
  0x03, 0xF0, 0x3F, 0x00, 0x00, 0x03, 0xE0, 0x1F, 0x00, 0x00, 0x07, 0xC0, 0x1F, 0x80, 0x00, 0x07, 0x80, 0x3F, 0x80, 0x00,
  0x0F, 0x00, 0x3F, 0xC0, 0x00, 0x0F, 0x00, 0x7B, 0xC0, 0x00, 0x0F, 0x10, 0xFB, 0xC0, 0x00, 0x0F, 0x39, 0xF3, 0xC0, 0x00,
  0x0F, 0x7D, 0xE3, 0xC0, 0x00, 0x0F, 0x3F, 0xC3, 0xC0, 0x00, 0x07, 0x9F, 0xC7, 0x80, 0x00, 0x07, 0xCF, 0x8F, 0x80, 0x00,
  0x03, 0xE5, 0x1F, 0x00, 0x00, 0x03, 0xF0, 0x3F, 0x80, 0x00, 0x01, 0xFF, 0xFF, 0xC0, 0x00, 0x00, 0xFF, 0xFF, 0xE0, 0x00,
  0x00, 0x3F, 0xF7, 0xF0, 0x00, 0x00, 0x0F, 0xC3, 0xF8, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00,
  0x00, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80, 0x00, 0x00, 0x00, 0x1F, 0xC0, 0x00, 0x00, 0x00, 0x0F, 0xE0,
  0x00, 0x00, 0x00, 0x07, 0xF0, 0x00, 0x00, 0x00, 0x03, 0xF8, 0x00, 0x00, 0x00, 0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xF8,
  0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
const unsigned char ico_setpoint[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x01, 0xFF, 0xC0, 0x00,
  0x00, 0x03, 0xFF, 0xE0, 0x00, 0x00, 0x0F, 0xFF, 0xF8, 0x00, 0x00, 0x1F, 0xFF, 0xFC, 0x00, 0x00, 0x3F, 0xFF, 0xFE, 0x00,
  0x00, 0x3F, 0xFF, 0xFE, 0x00, 0x00, 0x7F, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xE3, 0xFF, 0x80, 0x00, 0xFF, 0x80, 0xFF, 0x80,
  0x00, 0xFF, 0x00, 0x7F, 0x80, 0x00, 0xFF, 0x00, 0x7F, 0x80, 0x00, 0xFE, 0x00, 0x3F, 0x80, 0x01, 0xFE, 0x00, 0x3F, 0xC0,
  0x00, 0xFE, 0x00, 0x3F, 0x80, 0x00, 0xFF, 0x00, 0x7F, 0x80, 0x00, 0xFF, 0x00, 0x7F, 0x80, 0x00, 0xFF, 0x80, 0xFF, 0x80,
  0x00, 0xFF, 0xE3, 0xFF, 0x80, 0x00, 0x7F, 0xFF, 0xFF, 0x00, 0x00, 0x3F, 0xFF, 0xFE, 0x00, 0x00, 0x3F, 0xFF, 0xFE, 0x00,
  0x00, 0x1F, 0xFF, 0xFC, 0x00, 0x00, 0x0F, 0xFF, 0xF8, 0x00, 0x00, 0x03, 0xFF, 0xE0, 0x00, 0x00, 0x03, 0xFF, 0xE0, 0x00,
  0x00, 0x01, 0xFF, 0xC0, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x7F, 0x00, 0x00,
  0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x1C, 0x00, 0x00,
  0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x1F, 0xFF, 0xFC, 0x00, 0x00, 0x03, 0xFF, 0xE0, 0x00,
};
const unsigned char* const menuIcons[9] = {ico_sensor, ico_motor, ico_kalib, ico_setting, ico_mcal, ico_rec, ico_uji, ico_reset, ico_setpoint};

void drawMenu() {
  beginDraw();
  const char* names[9] = {"Sensor", "Motor", "Kalibrasi", "Setting", "Kal.Motor", "Rekam", "Uji Indeks", "Reset", "Setpoint"};
  display.drawBitmap(44, 2, menuIcons[cursor], 40, 40, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor((128 - 12 * (int)strlen(names[cursor])) / 2, 48);   // rata tengah, 12 px per huruf
  display.print(names[cursor]);
  display.fillTriangle(5, 22, 13, 14, 13, 30, SSD1306_WHITE);           // panah kiri: ada menu lain
  display.fillTriangle(122, 22, 114, 14, 114, 30, SSD1306_WHITE);       // panah kanan
  flushDisplay();
}

int sensSel = 6;                                       // sensor yang angka mentahnya ditampilkan (indeks 0-13)

void drawSensor() {
  readSensorsRaw();
  updateNorm();

  beginDraw();
  for (int i = 0; i < NUM_SENSOR; i++) {
    int v = calibrated ? normVal[i] : (int)((long)rawVal[i] * 1000 / 4095);
    int h = v * 26 / 1000;                              // tinggi maks 26 px, sisanya untuk baris teks di atas
    if (h < 1) h = 1;
    display.fillRect(1 + i * 9, 35 - h, 7, h, SSD1306_WHITE);
  }
  display.drawFastHLine(0, 36, 128, SSD1306_WHITE);
  display.drawFastHLine(1 + sensSel * 9, 37, 7, SSD1306_WHITE);   // penanda sensor terpilih
  display.drawFastVLine(63, 37, 2, SSD1306_WHITE);     // titik tengah sensor 7 dan 8

  for (int i = 0; i < NUM_SENSOR; i++) {                // nomor sensor 1-14, selang-seling dua baris agar angka dua digit muat
    char nb[4];
    snprintf(nb, sizeof(nb), "%d", i + 1);
    int w = 6 * (int)strlen(nb) - 1;
    display.setCursor(4 + i * 9 - w / 2, (i & 1) ? 47 : 39);
    display.print(nb);
  }

  display.setCursor(0, 0);
  display.print(calibrated ? "CAL" : "RAW");
  display.setCursor(78, 0);
  float pos;
  if (calibrated && computePosition(pos)) display.print(pos, 1);
  else display.print("--");

  char tb[24];                                          // S = sensor terpilih, ADC mentah, N = normalisasi, R = rentang kalibrasi
  snprintf(tb, sizeof(tb), "S%d %d N%d R%d", sensSel + 1, rawVal[sensSel], normVal[sensSel], calMax[sensSel] - calMin[sensSel]);
  display.setCursor(0, 56);
  display.print(tb);

  flushDisplay();
}

void drawMotor() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Tes Motor");
  display.setCursor(70, 0);
  display.print("IS:");
  display.print(analogRead(PIN_MOTOR_IS));             // sensor arus BTS7960B
  char buf[16];
  snprintf(buf, sizeof(buf), "Kiri : %03d", testL);
  drawItemAt(buf, 3, 13, cursor == 0);
  snprintf(buf, sizeof(buf), "Kanan: %03d", testR);
  drawItemAt(buf, 3, 25, cursor == 1);
  snprintf(buf, sizeof(buf), "Belok:%d.%02dxV", turnGain100 / 100, turnGain100 % 100);   // seberapa agresif belok di persimpangan (roda luar = V x ini)
  drawItemAt(buf, 3, 37, cursor == 2);
  drawItemAt("Simpan setting", 3, 49, cursor == 3);
  flushDisplay();
}

void drawCalib() {
  if (!calibrating) { readSensorsRaw(); updateNorm(); }   // saat kalibrasi, loop() sudah membaca sensor
  beginDraw();
  display.setCursor(0, 0);
  display.print("Kalibrasi");
  if (calibrating || calibrated) {
    display.setCursor(74, 0);
    display.print("Lemah:");
    display.print(weakCount());
  }
  for (int i = 0; i < NUM_SENSOR; i++) {
    int h;
    if (calibrating) {                                   // batang = posisi nilai di rentang min-maks yang sudah tercatat
      int range = calMax[i] - calMin[i];
      if (range < CAL_RANGE) range = CAL_RANGE;          // sensor lemah tetap pendek, tidak diperbesar noise
      h = (rawVal[i] - calMin[i]) * 22 / range;
    } else {
      h = (calibrated ? normVal[i] : (int)((long)rawVal[i] * 1000 / 4095)) * 22 / 1000;
    }
    h = constrain(h, 0, 22);                             // tanpa tinggi minimum: sensor di nilai terendahnya tidak punya batang
    if (h > 0) display.fillRect(1 + i * 9, 34 - h, 7, h, SSD1306_WHITE);
    if ((calibrating || calibrated) && SENSOR_ON[i] && calMax[i] - calMin[i] >= CAL_RANGE) {   // selisih sudah cukup: tanda centang kecil di atas batang
      int x = 1 + i * 9 + 1;
      display.drawPixel(x,     8 + 2, SSD1306_WHITE);
      display.drawPixel(x + 1, 8 + 3, SSD1306_WHITE);
      display.drawPixel(x + 2, 8 + 2, SSD1306_WHITE);
      display.drawPixel(x + 3, 8 + 1, SSD1306_WHITE);
      display.drawPixel(x + 4, 8,     SSD1306_WHITE);
    }
  }
  display.drawFastHLine(0, 35, 128, SSD1306_WHITE);
  display.setCursor(0, 38);
  if (calibrating) display.print("Geser garis+lantai");
  else display.print(calibrated ? "Selesai" : "Belum kalibrasi");
  drawItem(calibrating ? "Stop" : "Mulai", 52, false, cursor == 0);
  flushDisplay();
}

void drawSetting() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Setting PID");
  char buf[16];
  snprintf(buf, sizeof(buf), "Kp : %02d.%d", kp10 / 10, kp10 % 10);
  drawItemAt(buf, 3, 16, cursor == 0);
  snprintf(buf, sizeof(buf), "Kd : %03d", kd);
  drawItemAt(buf, 3, 32, cursor == 1);
  drawItemAt("Simpan setting", 3, 48, cursor == 2);
  flushDisplay();
}

void drawSetpoint() {
  readSensorsRaw();
  updateNorm();
  beginDraw();
  display.setCursor(0, 0);
  display.print("Setpoint");
  float pos;
  display.setCursor(78, 0);
  if (calibrated && computePosition(pos)) display.print(pos, 1);   // posisi garis sekarang, untuk membaca setpoint yang pas saat robot di tengah garis
  else display.print("--");
  char buf[16];
  snprintf(buf, sizeof(buf), "SP : %02d.%d", sp10 / 10, sp10 % 10);
  drawItemAt(buf, 3, 22, cursor == 0);
  drawItemAt("Simpan setting", 3, 44, cursor == 1);
  flushDisplay();
}

// robot kelihatan belok ke kanan = motor kiri lebih cepat -> naikkan gain kanan (atau turunkan kiri kalau kanan sudah 100%), dan sebaliknya
void mcAdjust(bool leftFaster, int step) {
  if (leftFaster) { if (gainR < 100) gainR += step; else gainL -= step; }
  else            { if (gainL < 100) gainL += step; else gainR -= step; }
  gainL = constrain(gainL, MCAL_MIN, 100);
  gainR = constrain(gainR, MCAL_MIN, 100);
}

void drawMcal() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Kal. Motor");
  char gb[16];
  snprintf(gb, sizeof(gb), "L%d R%d", gainL, gainR);
  drawItem(gb, 0, true, false);
  if (mcState == MC_IDLE) {
    display.setCursor(0, 16);
    display.print("Taruh robot di lantai");
    display.setCursor(0, 28);
    display.print("lapang, lalu OK.");
    drawItem("Mulai", 48, false, cursor == 0);
  } else if (mcState == MC_RUN) {
    display.setCursor(0, 14);
    display.print("Motor jalan lurus?");
    drawItemAt("Ya", 3, 30, cursor == 0);
    drawItemAt("Tidak", 3, 46, cursor == 1);
  } else if (mcState == MC_AMT) {
    display.setCursor(0, 11);
    display.print("Belok seberapa?");
    drawItemAt("Sedikit", 3, 24, cursor == 0);
    drawItemAt("Sedang", 3, 37, cursor == 1);
    drawItemAt("Sangat belok", 3, 50, cursor == 2);
  } else {
    display.setCursor(0, 14);
    display.print("Robot belok ke mana?");
    drawItemAt("Kanan (kiri cepat)", 3, 30, cursor == 0);
    drawItemAt("Kiri (kanan cepat)", 3, 46, cursor == 1);
  }
  flushDisplay();
}

void drawMiniBars(int yBase, int hMax) {              // batang 14 sensor (nilai ternormalisasi)
  for (int i = 0; i < NUM_SENSOR; i++) {
    int h = normVal[i] * hMax / 1000;
    if (h < 1) h = 1;
    display.fillRect(1 + i * 9, yBase - h, 7, h, SSD1306_WHITE);
  }
  display.drawFastHLine(0, yBase + 1, 128, SSD1306_WHITE);
}

void drawRec() {
  beginDraw();
  display.setCursor(0, 0);
  if (recState == REC_PICK) {
    display.print("Rekam persimpangan");
    int top = cursor > 3 ? cursor - 3 : 0;             // jendela 4 baris, ikut menggulung
    for (int r = 0; r < 4 && top + r < TPL_N; r++) {
      char buf[24];
      snprintf(buf, sizeof(buf), "%s%s", tplName[top + r], tpl[top + r].valid ? "  *" : "");
      drawItemAt(buf, 3, 17 + r * 12, cursor == top + r);
    }
  } else {
    display.print("Rekam ");
    display.print(tplName[recType]);
    drawMiniBars(34, 22);
    display.setCursor(0, 40);
    display.print("Geser robot lewat,");
    display.setCursor(0, 52);
    display.print("lalu OK. Pk:");
    display.print(trkPeakCnt);
  }
  flushDisplay();
}

void drawUji() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Uji indeks");
  drawMiniBars(28, 16);
  if (!anyTpl()) {
    display.setCursor(0, 40);
    display.print("Belum ada rekaman");
  } else if (!ujiArmed) {
    display.setCursor(0, 36);
    display.print("Taruh di garis biasa");
    display.setCursor(0, 48);
    display.print("sensor nyala:");
    display.print(ujiNow);
  } else if (!ujiDone) {
    display.setCursor(0, 36);
    display.print("Geser robot lewat");
    display.setCursor(0, 48);
    display.print("persimpangan. Pk:");
    display.print(trkPeakCnt);
  } else if (ujiType >= 0) {
    display.setCursor(0, 36);
    display.print("Persimpangan ");
    display.print(tplName[ujiType]);
    display.setCursor(0, 48);
    display.print("terdeteksi (");
    display.print(ujiPct);
    display.print("%)");
  } else {
    display.setCursor(0, 36);
    display.print("Tidak dikenal");
    display.setCursor(0, 48);
    display.print("mirip max ");
    display.print(ujiPct);
    display.print("%");
  }
  flushDisplay();
}

void drawConfirm() {
  beginDraw();
  if (confirmKind == 1) {
    display.setCursor(0, 2);
    display.print("Apakah anda yakin");
    display.setCursor(0, 14);
    display.print("start robot tanpa");
    display.setCursor(0, 26);
    display.print("kalibrasi?");
  } else if (confirmKind == 2) {
    display.setCursor(0, 4);
    display.print("Reset plan ");
    display.print(planNumber);
    display.setCursor(10, 22);
    display.print("Apakah anda yakin?");
  } else {
    display.setCursor(0, 4);
    display.print("Reset robot");
    display.setCursor(10, 22);
    display.print("Apakah anda yakin?");
  }
  drawItemAt("Ya", 28, 44, cursor == 0);
  drawItemAt("Tidak", 74, 44, cursor == 1);
  flushDisplay();
}

// ikon menu plan 36x36 (urut: Pilih plan, Konfigurasi indeks, List indeks, Simpan plan, Reset plan)
const unsigned char ico_plansel[] PROGMEM = {
  0x00, 0x07, 0xFF, 0xFF, 0x00, 0x00, 0x04, 0x00, 0x03, 0x80, 0x00, 0x04, 0x00, 0x02, 0xC0, 0x00, 0x04, 0x00, 0x02, 0x60,
  0x00, 0xFC, 0x00, 0x03, 0xF0, 0x03, 0xC4, 0x00, 0x03, 0xF0, 0x02, 0x04, 0x00, 0x00, 0x10, 0x03, 0x04, 0x00, 0x00, 0x10,
  0x0F, 0x04, 0x7F, 0xFF, 0x90, 0x79, 0x04, 0x00, 0x00, 0x10, 0xC1, 0x04, 0x00, 0x00, 0x10, 0x81, 0x04, 0x7F, 0xFF, 0x10,
  0xC1, 0x84, 0x7F, 0xFF, 0x10, 0x41, 0x84, 0x00, 0x00, 0x10, 0x61, 0x84, 0x00, 0x00, 0x10, 0x20, 0x84, 0x7F, 0xFF, 0x10,
  0x20, 0x80, 0x7F, 0xFF, 0x10, 0x30, 0x84, 0x00, 0x00, 0x10, 0x10, 0xC4, 0x00, 0x00, 0x10, 0x10, 0xC4, 0x7F, 0xFF, 0x90,
  0x18, 0x44, 0x00, 0x00, 0x10, 0x08, 0x44, 0x00, 0x00, 0x10, 0x00, 0x44, 0x00, 0x00, 0x10, 0x04, 0x44, 0x7F, 0xFF, 0x90,
  0x04, 0x64, 0x00, 0x00, 0x10, 0x06, 0x64, 0x00, 0x00, 0x10, 0x02, 0x24, 0x00, 0x00, 0x10, 0x02, 0x24, 0x00, 0x00, 0x10,
  0x03, 0x27, 0xFF, 0xFF, 0xF0, 0x01, 0x20, 0x1F, 0xF0, 0x00, 0x01, 0x33, 0xFF, 0x80, 0x00, 0x01, 0xBF, 0x3C, 0x00, 0x00,
  0x00, 0x80, 0xF0, 0x00, 0x00, 0x00, 0x87, 0x80, 0x00, 0x00, 0x00, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00,
};
const unsigned char ico_plancfg[] PROGMEM = {
  0x00, 0x07, 0xFE, 0x00, 0x00, 0x00, 0x1F, 0x9F, 0x80, 0x00, 0x00, 0x70, 0x00, 0xE0, 0x00, 0x01, 0xC0, 0x00, 0x38, 0x00,
  0x03, 0x00, 0x00, 0x1C, 0x00, 0x06, 0x00, 0x00, 0x06, 0x00, 0x0C, 0x00, 0x00, 0x03, 0x00, 0x18, 0xFF, 0xF8, 0x01, 0x80,
  0x18, 0xC0, 0x1C, 0x01, 0x80, 0x30, 0x80, 0x1E, 0x00, 0xC0, 0x20, 0x8C, 0x1F, 0x00, 0x40, 0x60, 0x9E, 0x1F, 0x80, 0x60,
  0x40, 0x9E, 0x0F, 0x80, 0x60, 0x40, 0x80, 0x01, 0x80, 0x20, 0xC0, 0x80, 0x01, 0x80, 0x30, 0xC0, 0x9F, 0xF9, 0x80, 0x30,
  0xC0, 0x80, 0x00, 0x00, 0x30, 0x80, 0x80, 0x01, 0xC0, 0x30, 0x80, 0x9F, 0xC7, 0xF0, 0x30, 0xC0, 0x80, 0x0F, 0x78, 0x30,
  0xC0, 0x80, 0x1F, 0x78, 0x30, 0xC0, 0x9F, 0x9F, 0xFC, 0x30, 0xC0, 0x80, 0x1E, 0x7C, 0x20, 0x40, 0x8F, 0x9F, 0x7C, 0x20,
  0x60, 0x9F, 0x9F, 0x7C, 0x60, 0x20, 0x80, 0x1E, 0x78, 0x40, 0x30, 0x80, 0x0F, 0xF8, 0xC0, 0x10, 0xFF, 0xF7, 0xF0, 0x80,
  0x18, 0xFF, 0xF1, 0xC1, 0x80, 0x0C, 0x00, 0x00, 0x03, 0x00, 0x06, 0x00, 0x00, 0x06, 0x00, 0x03, 0x00, 0x00, 0x0C, 0x00,
  0x01, 0xC0, 0x00, 0x38, 0x00, 0x00, 0x70, 0x00, 0xE0, 0x00, 0x00, 0x1F, 0x0F, 0x80, 0x00, 0x00, 0x07, 0xFE, 0x00, 0x00,
};
const unsigned char ico_planlist[] PROGMEM = {
  0x3F, 0xFF, 0xFF, 0xFF, 0xC0, 0x7F, 0xFF, 0xFF, 0xFF, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFC, 0x78, 0x00, 0x01, 0xF0,
  0xFC, 0x70, 0x00, 0x01, 0xF0, 0xFC, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFE, 0xFF, 0xFF, 0xFF, 0xF0, 0xFC, 0x70, 0x00, 0x01, 0xF0, 0xFC, 0x70, 0x00, 0x01, 0xF0, 0xFE, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFC, 0xFF, 0xFF, 0xFF, 0xF0, 0xFC, 0x70, 0x00, 0x01, 0xF0,
  0xFC, 0x78, 0x00, 0x03, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xE0, 0x3F, 0xFF, 0xFF, 0xFF, 0xC0,
};
const unsigned char ico_plansave[] PROGMEM = {
  0xFF, 0xC0, 0x00, 0x3F, 0x00, 0xFF, 0xC0, 0x0F, 0xBF, 0x80, 0xFF, 0xC0, 0x0F, 0xBF, 0xC0, 0xFF, 0xC0, 0x0F, 0xBF, 0xE0,
  0xFF, 0xC0, 0x0F, 0xBF, 0xF0, 0xFF, 0xC0, 0x0F, 0xBF, 0xF0, 0xFF, 0xC0, 0x0F, 0xBF, 0xF0, 0xFF, 0xC0, 0x0F, 0xBF, 0xF0,
  0xFF, 0xC0, 0x0F, 0xBF, 0xF0, 0xFF, 0xC0, 0x0F, 0xBF, 0xF0, 0xFF, 0xC0, 0x0F, 0x3F, 0xF0, 0xFF, 0xC0, 0x00, 0x3F, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
  0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0,
  0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0,
  0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0x00, 0x00, 0x0F, 0xF0,
  0xFF, 0x00, 0x00, 0x0F, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
};
const unsigned char ico_planreset[] PROGMEM = {
  0x00, 0x07, 0xFE, 0x00, 0x00, 0x00, 0x0F, 0xFF, 0x00, 0x00, 0x00, 0x0E, 0x07, 0x00, 0x00, 0x00, 0x0C, 0x03, 0x00, 0x00,
  0x03, 0xFF, 0xFF, 0xFC, 0x00, 0x07, 0xFF, 0xFF, 0xFE, 0x00, 0x07, 0xFF, 0xFF, 0xFE, 0x00, 0x07, 0xFF, 0xFF, 0xFE, 0x00,
  0x07, 0xFF, 0xFF, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xFF, 0xFF, 0xFC, 0x00, 0x03, 0xFF, 0xFF, 0xFC, 0x00,
  0x03, 0xFF, 0xFF, 0xFC, 0x00, 0x03, 0xFF, 0xFF, 0xF8, 0x00, 0x01, 0xEF, 0xBF, 0x78, 0x00, 0x01, 0xE7, 0x9E, 0x78, 0x00,
  0x01, 0xE7, 0x9E, 0x78, 0x00, 0x01, 0xE7, 0x9E, 0x78, 0x00, 0x01, 0xE7, 0x9E, 0x78, 0x00, 0x01, 0xE7, 0x9E, 0x78, 0x00,
  0x01, 0xE7, 0x9E, 0x78, 0x00, 0x01, 0xE7, 0x9E, 0x70, 0x00, 0x00, 0xE7, 0x9E, 0xF0, 0x00, 0x00, 0xF3, 0x9C, 0xF0, 0x00,
  0x00, 0xF3, 0x9C, 0xF0, 0x00, 0x00, 0xF3, 0x9C, 0xF0, 0x00, 0x00, 0xF3, 0x9C, 0xF0, 0x00, 0x00, 0xF3, 0x9C, 0xF0, 0x00,
  0x00, 0xF3, 0x9C, 0xF0, 0x00, 0x00, 0xF3, 0x9C, 0xF0, 0x00, 0x00, 0x73, 0x9C, 0xE0, 0x00, 0x00, 0x73, 0x9C, 0xE0, 0x00,
  0x00, 0x7B, 0x9D, 0xE0, 0x00, 0x00, 0x7F, 0xFF, 0xE0, 0x00, 0x00, 0x7F, 0xFF, 0xE0, 0x00, 0x00, 0x3F, 0xFF, 0xC0, 0x00,
};
// ikon Finish if 36x36
const unsigned char ico_planfinish[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x0F, 0x80, 0x00, 0x60, 0x00, 0xFF, 0xF0, 0x01, 0xE0, 0x03, 0xFF, 0xFC, 0x03, 0xE0,
  0x0F, 0xF8, 0xFF, 0xFF, 0xE0, 0x1F, 0x80, 0xFF, 0xFF, 0xE0, 0x3F, 0x80, 0x7F, 0xFF, 0xE0, 0x7F, 0xC0, 0x7C, 0x0F, 0xE0,
  0x7F, 0xC0, 0x7C, 0x0F, 0xE0, 0x3F, 0xE7, 0xFC, 0x0F, 0xE0, 0x3F, 0xFF, 0xC6, 0x0F, 0xE0, 0x3F, 0x1F, 0xC0, 0x0C, 0xE0,
  0x1E, 0x1F, 0xC1, 0xF8, 0xE0, 0x1E, 0x0F, 0xE1, 0xF8, 0xE0, 0x0E, 0x0F, 0xE1, 0xF8, 0xE0, 0x0E, 0x0F, 0xE0, 0xF8, 0xE0,
  0x0F, 0x06, 0x00, 0xF8, 0xE0, 0x07, 0x08, 0x1E, 0xFB, 0xE0, 0x07, 0x3C, 0x0F, 0x07, 0xE0, 0x07, 0xFC, 0x0F, 0x87, 0xE0,
  0x03, 0xFC, 0x0F, 0x87, 0xE0, 0x03, 0xFE, 0xFF, 0x87, 0xE0, 0x03, 0xFF, 0xFF, 0x87, 0xE0, 0x01, 0xFF, 0xFF, 0xFF, 0xE0,
  0x01, 0xFF, 0x9F, 0xFF, 0xC0, 0x01, 0xFC, 0x00, 0xFE, 0x00, 0x00, 0xF8, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x00, 0x00, 0x00,
  0x00, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00,
  0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00,
};
const unsigned char* const planIcons[PLAN_ITEMS] = {ico_plansel, ico_plancfg, ico_planlist, ico_planfinish, ico_plansave, ico_planreset};

// menu plan: plan aktif di atas, ikon di tengah, nama menu di bawah, panah kiri-kanan
void drawPlan() {
  beginDraw();
  const char* names[PLAN_ITEMS] = {"Pilih plan", "Indeks", "List plan ini",
                                   "Finish if", "Simpan plan", "Reset plan"};
  display.setCursor(22, 0);                                             // "Plan aktif : N" = 14 huruf x 6 px
  display.print("Plan aktif : ");
  display.print(planNumber);
  display.drawBitmap(46, 11, planIcons[cursor], 36, 36, SSD1306_WHITE);
  display.setCursor((128 - 6 * (int)strlen(names[cursor])) / 2, 53);    // rata tengah, 6 px per huruf
  display.print(names[cursor]);
  display.fillTriangle(5, 29, 13, 21, 13, 37, SSD1306_WHITE);
  display.fillTriangle(122, 29, 114, 21, 114, 37, SSD1306_WHITE);
  flushDisplay();
}

// urutan indeks pada plan yang sedang aktif
void drawIdxList() {
  beginDraw();
  PlanCfg &p = plans[planNumber - 1];
  display.setCursor(0, 2);
  display.print("Indeks plan ");
  display.print(planNumber);
  display.drawFastHLine(0, 12, 128, SSD1306_WHITE);

  if (p.cnt == 0) {
    display.setCursor(3, 30);
    display.print("(belum ada indeks)");
  }
  int top = cursor > 3 ? cursor - 3 : 0;               // jendela 4 baris, ikut menggulung
  for (int r = 0; r < 4; r++) {
    int idx = top + r;
    if (idx >= p.cnt) break;
    char buf[24];
    const char* tn = p.type[idx] == J_Y ? "Y" : (p.type[idx] == J_T ? "T" : (p.type[idx] == J_S ? "Saw" : (p.type[idx] == J_P ? "T/+" : "-|")));
    const char* pn = p.type[idx] == J_S ? (p.pref[idx] == S_FOLLOW ? "ikuti" : "lurus")
                   : p.type[idx] == J_P ? (p.pref[idx] == P_STRAIGHT ? "lurus" : (p.pref[idx] == P_RIGHT ? "kanan" : "kiri"))
                   : p.type[idx] == J_B ? (p.pref[idx] == B_STRAIGHT ? "lurus" : "belok")
                                        : (p.pref[idx] == PREF_RIGHT ? "kanan" : "kiri");
    snprintf(buf, sizeof(buf), "%d. %s %s", idx + 1, tn, pn);
    drawItemAt(buf, 3, 17 + r * 12, cursor == idx);
  }
  flushDisplay();
}

void drawPlanSel() {
  beginDraw();
  for (int i = 0; i < PLAN_MAX; i++) {
    char buf[20];
    snprintf(buf, sizeof(buf), "Plan %d%s", i + 1, (i + 1 == planNumber) ? " (aktif)" : "");
    drawItem(buf, 3 + i * 12, false, cursor == i);
  }
  flushDisplay();
}

void drawFinish() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Finish if  (plan ");
  display.print(planNumber);
  display.print(")");
  drawItemAt("Semua indeks selesai", 3, 14, cursor == 0);
  drawItemAt("Line lost", 3, 28, cursor == 1);
  display.setCursor(0, 50);
  display.print("Aktif: ");
  display.print(finishMode[planNumber - 1] == FIN_ALL ? "semua indeks" : "line lost");
  flushDisplay();
}

void drawIdxCfg() {
  beginDraw();
  display.setCursor(0, 0);
  display.print("Konfigurasi indeks");
  const char* names[4] = {"Persimpangan Y", "Garis sawtooth", "Persimpangan -|", "Persimpangan T / +"};
  int top = cursor > 3 ? cursor - 3 : 0;               // jendela 4 baris, ikut menggulung
  for (int r = 0; r < 4; r++) drawItemAt(names[top + r], 3, 17 + r * 12, cursor == top + r);
  flushDisplay();
}

void drawJunc() {
  beginDraw();
  PlanCfg &p = plans[planNumber - 1];
  int ord = 1;                                         // nomor urut persimpangan sejenis di plan ini
  int upto = editIdx >= 0 ? editIdx : p.cnt;
  for (int i = 0; i < upto; i++) if (p.type[i] == juncType) ord++;

  display.setCursor(0, 0);
  if (juncType == J_S) {
    display.print("Garis sawtooth ");
  } else {
    display.print("Persimpangan ");
    display.print(juncType == J_Y ? "Y" : (juncType == J_P ? "T / +" : "-|"));
    display.print(' ');
  }
  display.print(ord);
  if (juncType == J_P) {                               // perempatan +: lurus / belok kanan / belok kiri
    drawItemAt("Lurus", 3, 14, cursor == 0);
    drawItemAt("Belok kanan", 3, 27, cursor == 1);
    drawItemAt("Belok kiri", 3, 40, cursor == 2);
    if (editIdx >= 0) drawItemAt("Hapus", 3, 53, cursor == 3);
  } else {
    const char* o0 = juncType == J_S ? "Ikuti garis" : (juncType == J_B ? "Lurus" : "Utamakan kanan");
    const char* o1 = juncType == J_S ? "Tetap lurus" : (juncType == J_B ? "Belok" : "Utamakan kiri");
    drawItemAt(o0, 3, 17, cursor == 0);
    drawItemAt(o1, 3, 31, cursor == 1);
    if (editIdx >= 0) drawItemAt("Hapus", 3, 45, cursor == 2);
  }
  flushDisplay();
}

extern const unsigned char logoBmp[];   // data logo ada di bagian layar awal, di bawah

void drawRun() {                        // saat robot jalan, layar hanya menampilkan logo
  beginDraw();
  display.drawBitmap(34, 2, logoBmp, 60, 60, SSD1306_WHITE);
  flushDisplay();
}

// ============================================================
//  PLAN 1: ikuti garis, targetkan garis di antara sensor 7 dan 8
// ============================================================
float lastErr = 0;
float dFilt = 0;                     // turunan error yang sudah disaring
unsigned long lastCtl = 0;
int runIdx = 0;                      // indeks berikutnya di daftar plan
unsigned long lockoutUntil = 0;
bool hadLine = false;                // garis terlihat di siklus sebelumnya (untuk menghindari lonjakan turunan)
int juncSeen = 0, lastJt = -1;
bool ySelFirst = false;

// ---- sawtooth / resistor ----
int sawSide = 0;                     // sisi terakhir: -1 kiri, +1 kanan, 0 belum ada
unsigned long sawT[SAW_CHANGES];     // waktu perpindahan sisi terakhir
int sawN = 0;
unsigned long sawLockUntil = 0, sawStart = 0, calmSince = 0;

// indeks sawtooth "ikuti garis" tidak mengubah perilaku robot: dilewati kalau Y/T datang lebih dulu
int idxAfterSawFollow(PlanCfg &p) {
  int k = runIdx;
  while (k < p.cnt && p.type[k] == J_S && p.pref[k] == S_FOLLOW) k++;
  return k;
}
void skipSawFollow(PlanCfg &p) { runIdx = idxAfterSawFollow(p); }

// ---- cabang samping (-| atau |-) ----
int sbSeen = 0, lastSb = -1;         // hitungan terlihat berturut-turut, sisi terakhir
int sbSide = PREF_LEFT;              // sisi cabang yang sedang ditangani
bool pivNeedGap = false;             // belok di cabang: garis lurus harus lepas dari tengah dulu
bool pivGapSeen = false;
bool pivSideSeen = false;            // garis baru sudah terlihat di sayap sisi belok (kiri: sensor 1-5, kanan: sensor 10-14)


// osilasi = garis berpindah kiri<->kanan beberapa kali dengan cepat. Hanya dicari kalau indeks berikutnya sawtooth.
void sawDetect(float pos, unsigned long now) {
  PlanCfg &p = plans[planNumber - 1];
  if (now < sawLockUntil || runIdx >= p.cnt || p.type[runIdx] != J_S) { sawSide = 0; sawN = 0; return; }
  int side = pos < SAW_LO ? -1 : (pos > SAW_HI ? 1 : 0);
  if (side == 0 || side == sawSide) return;
  bool changed = sawSide != 0;
  sawSide = side;
  if (!changed) return;
  if (sawN == SAW_CHANGES) { for (int i = 1; i < SAW_CHANGES; i++) sawT[i - 1] = sawT[i]; sawN--; }
  sawT[sawN++] = now;
  if (sawN == SAW_CHANGES && now - sawT[0] <= SAW_WINDOW_MS) {
    int pref = p.pref[runIdx];
    runIdx++;
    sawN = 0;
    sawSide = 0;
    if (pref == S_STRAIGHT) {
      logEvt("Sawtooth -> tetap lurus (indeks %d)", runIdx);
      runState = RS_SAW;
      sawStart = now;
      calmSince = 0;
    } else {
      logEvt("Sawtooth -> ikuti garis (indeks %d)", runIdx);
      sawLockUntil = now + SAW_LOCK_MS;
    }
  }
}

// saat "tetap lurus": selesai kalau garis sudah tenang di tengah, atau waktu pengaman habis
void sawCheckEnd(float pos, unsigned long now) {
  if (fabsf(pos - SETPOINT) < SAW_CALM_BAND) { if (!calmSince) calmSince = now; }
  else calmSince = 0;
  if ((calmSince && now - calmSince >= SAW_CALM_MS) || now - sawStart >= SAW_MAX_MS) {
    runState = RS_FOLLOW;
    lastErr = 0; dFilt = 0;
    sawLockUntil = now + SAW_LOCK_MS;
    lockoutUntil = now + LOCKOUT_MS;
    logEvt("Sawtooth selesai -> ikuti garis");
  }
}

void beginRun() {
  lastErr = 0; dFilt = 0;
  lastCtl = 0;
  hadLine = false;
  sawSide = 0;
  sawN = 0;
  sawLockUntil = 0;
  sbSeen = 0;
  lastSb = -1;
  pivNeedGap = false;
  runIdx = 0;
  runState = RS_FOLLOW;
  lockoutUntil = 0;
  juncSeen = 0;
  lastJt = -1;
  screen = SCREEN_RUN;
  drawRun();                       // layar digambar sekali, tidak diupdate saat jalan
  beep(100);
}

void startRun() {
  if (!calibrated) {                     // belum kalibrasi: minta konfirmasi, awal di "Tidak"
    confirmKind = 1;
    gotoScreen(SCREEN_CONFIRM, 1);
    return;
  }
  beginRun();
}

void stopRun() {
  runState = RS_FOLLOW;
  stopMotor();
  beep(100);
  gotoScreen(SCREEN_HOME, ITEM_START);
  lastUpdate = 0;
}

// ---- analisis pola sensor ----
int onCnt = 0;                         // jumlah sensor yang melihat garis
int grpCnt = 0;                        // jumlah kelompok sensor aktif yang terpisah
int grpStart[4], grpEnd[4];

void analyzeSensors() {
  onCnt = 0;
  grpCnt = 0;
  int gap = 99;                        // jumlah sensor mati sejak sensor aktif terakhir
  for (int i = 0; i < NUM_SENSOR; i++) {
    if (normVal[i] > ON_THRESH) {
      onCnt++;
      if (grpCnt > 0 && gap <= 1) grpEnd[grpCnt - 1] = i;        // celah 1 sensor dianggap satu kelompok
      else if (grpCnt < 4) { grpStart[grpCnt] = i; grpEnd[grpCnt] = i; grpCnt++; }
      gap = 0;
    } else {
      gap++;
    }
  }
}

// kelompok paling kiri dan paling kanan yang cukup lebar (>= 2 sensor), -1 jika tidak ada
void bigGroups(int &gl, int &gr) {
  gl = -1;
  gr = -1;
  for (int g = 0; g < grpCnt; g++) {
    if (grpEnd[g] - grpStart[g] >= 1) {
      if (gl < 0) gl = g;
      gr = g;
    }
  }
}

// Persimpangan: sensor 5,6 (kiri) DAN sensor 9,10 (kanan) menyala bersamaan.
//   sensor tengah 7,8 juga menyala = garis lintang (T atau +); tengah mati = cabang Y.
int detectJunction() {                 // J_Y, J_T, atau -1
  // Y: dua kelompok terpisah (masing-masing >= 2 sensor lebar), kiri di sebelah kiri tengah dan kanan di sebelah kanan,
  // dengan sensor 7,8 mati di antaranya. Dicek PERTAMA, supaya Y yang lebar (banyak sensor menyala) tidak dikira T/+.
  // Garis lintang T/+ selalu satu kelompok menyambung, dan cabang samping + garis utama gagal syarat kiri/kanan ini.
  int gl, gr;
  bigGroups(gl, gr);
  if (gl >= 0 && gr > gl && grpEnd[gl] <= 5 && grpStart[gr] >= 8) return J_Y;
  if (onCnt >= T_MIN_ON) return J_T;   // hampir semua sensor aktif = garis lintang
  bool left  = normVal[4] > ON_THRESH && normVal[5] > ON_THRESH;      // sensor 5 dan 6
  bool right = normVal[8] > ON_THRESH && normVal[9] > ON_THRESH;      // sensor 9 dan 10
  if (!(left && right)) return -1;
  if (normVal[6] > ON_THRESH || normVal[7] > ON_THRESH) return J_T;   // sensor 7 atau 8 menyala
  return J_Y;
}

// satu kelompok sensor lebar yang menyentuh tepi kiri atau kanan, dan belum mencapai batas T
int detectSideBranch() {             // PREF_LEFT / PREF_RIGHT = sisi cabang, -1 = tidak ada
  if (onCnt >= T_MIN_ON || grpCnt != 1) return -1;
  if (grpEnd[0] - grpStart[0] + 1 < SB_MIN_W) return -1;
  if (grpStart[0] == 0) return PREF_LEFT;
  if (grpEnd[0] == NUM_SENSOR - 1) return PREF_RIGHT;
  return -1;
}

void runStep() {
  unsigned long now = millis();
  if (now - lastCtl < CONTROL_PERIOD_MS) return;
  lastCtl = now;

  readSensorsRaw();
  updateNorm();
  analyzeSensors();

  // ---- garis lintang: maju dulu, lalu tentukan T atau + dari ada tidaknya garis di depan ----
  if (runState == RS_TURN_FWD) {
    setMotor(JUNC_SPEED, JUNC_SPEED);
    unsigned long el = now - stateStart;
    bool barGone = onCnt < T_MIN_ON;
    if ((el >= T_FWD_MS && barGone) || el >= T_FWD_MAX_MS) {
      PlanCfg &p = plans[planNumber - 1];              // T dan + diperlakukan sama: ada atau tidak ada garis di depan tidak dibedakan
      skipSawFollow(p);
      int act = P_STRAIGHT;                            // tanpa indeks yang cocok: lurus
      if (runIdx < p.cnt && p.type[runIdx] == J_P) {
        act = p.pref[runIdx];
        runIdx++;
        logEvt("Persimpangan T/+ -> %s (indeks %d)", act == P_STRAIGHT ? "lurus" : (act == P_RIGHT ? "belok kanan" : "belok kiri"), runIdx);
      } else {
        logEvt("Persimpangan T/+ tanpa indeks -> lurus");
      }
      if (act == P_STRAIGHT) {                         // lurus: kalau di depan tidak ada garis (T), robot terus lurus sampai garis ketemu lagi
        runState = RS_FOLLOW;
        lastErr = 0; dFilt = 0;
        lockoutUntil = now + LOCKOUT_MS;
      } else {
        turnPref = (act == P_RIGHT) ? PREF_RIGHT : PREF_LEFT;
        runState = RS_TURN_PIVOT;                      // belok di tempat: garis lama masih di tengah, tunggu lepas dulu baru cari garis baru
        pivNeedGap = true;
        pivGapSeen = false;
        pivSideSeen = false;
        stateStart = now;
      }
    }
    return;
  }
  if (runState == RS_SB_FWD) {                         // cabang samping: maju sampai cabang lewat, lalu lihat ada garis di depan atau tidak
    setMotor(JUNC_SPEED, JUNC_SPEED);
    unsigned long el = now - stateStart;
    bool gone = detectSideBranch() < 0;
    if ((el >= T_FWD_MS && gone) || el >= T_FWD_MAX_MS) {
      bool ahead = false;
      for (int i = 4; i <= 9; i++) if (normVal[i] > ON_THRESH) ahead = true;
      PlanCfg &p = plans[planNumber - 1];
      if (ahead) {                                     // garis lanjut ke depan: benar cabang samping, pakai indeks
        skipSawFollow(p);
        int pref = p.pref[runIdx];
        runIdx++;
        logEvt("Cabang samping %s -> %s (indeks %d)", sbSide == PREF_LEFT ? "kiri" : "kanan",
                      pref == B_TURN ? "belok" : "lurus", runIdx);
        if (pref == B_TURN) {
          turnPref = sbSide;
          runState = RS_TURN_PIVOT;
          pivNeedGap = true;                           // garis lurus ada di tengah saat mulai: tunggu lepas dulu
          pivGapSeen = false;
          pivSideSeen = false;
          stateStart = now;
        } else {
          runState = RS_FOLLOW;
          lastErr = 0; dFilt = 0;
          juncSeen = 0;
          lockoutUntil = now + LOCKOUT_MS;
        }
      } else {                                         // tidak ada garis di depan: tikungan siku, bukan cabang. Belok ke sisinya, indeks tidak dipakai
        logEvt("Tikungan siku (bukan cabang samping)");
        turnPref = sbSide;
        runState = RS_TURN_PIVOT;
        pivNeedGap = true;                             // garis lama masih di tengah saat mulai: belok sampai lepas dulu, baru cari garis baru
        pivGapSeen = false;
        pivSideSeen = false;
        stateStart = now;
      }
    }
    return;
  }
  if (runState == RS_TURN_PIVOT) {
    if (turnPref == PREF_RIGHT) setMotor(TURN_SPEED, 0);
    else                        setMotor(0, TURN_SPEED);
    // Belok terus sampai garis BARU dari sayap sisi belok sampai di tengah. Sensor sisi lawan diabaikan:
    // belok kiri: tengah = sensor 6-8, sayap = sensor 1-5. Belok kanan: tengah = sensor 7-9, sayap = sensor 10-14.
    bool lt = (turnPref == PREF_LEFT);
    bool center = false, side = false;
    for (int i = lt ? 5 : 6; i <= (lt ? 7 : 8); i++) if (normVal[i] > ON_THRESH) center = true;
    for (int i = lt ? 0 : 9; i <= (lt ? 4 : 13); i++) if (normVal[i] > ON_THRESH) side = true;
    unsigned long el = now - stateStart;
    if (!center) pivGapSeen = true;
    if (side) pivSideSeen = true;
    if ((el >= TURN_MIN_MS && center && pivSideSeen && onCnt < T_MIN_ON && (!pivNeedGap || pivGapSeen)) || el >= TURN_TIMEOUT_MS) {
      runState = RS_FOLLOW;
      lastErr = 0; dFilt = 0;
      lockoutUntil = now + LOCKOUT_MS;
    }
    return;
  }

  // ---- deteksi persimpangan (harus terlihat beberapa siklus berturut-turut) ----
  int jt = detectJunction();
  if (jt >= 0 && jt == lastJt) juncSeen++;
  else juncSeen = (jt >= 0) ? 1 : 0;
  lastJt = jt;

  if (runState == RS_FOLLOW && juncSeen >= JUNC_CONFIRM && now >= lockoutUntil) {
    juncSeen = 0;
    logEvt("Lihat %s sensor=%d grup=%d", jt == J_T ? "T/+" : "Y", onCnt, grpCnt);
    if (jt == J_T) {                                   // garis lintang: T atau +, diputuskan setelah maju sedikit
      runState = RS_TURN_FWD;
      stateStart = now;
      setMotor(JUNC_SPEED, JUNC_SPEED);
      return;
    }
    PlanCfg &p = plans[planNumber - 1];                // cabang Y: pakai indeks plan
    skipSawFollow(p);
    int pref = PREF_RIGHT;                             // tanpa indeks yang cocok: default kanan
    if (runIdx < p.cnt && p.type[runIdx] == J_Y) {
      pref = p.pref[runIdx];
      runIdx++;
      logEvt("Persimpangan Y -> utamakan %s (indeks %d)", pref == PREF_RIGHT ? "kanan" : "kiri", runIdx);
    } else {
      logEvt("Persimpangan Y tanpa indeks -> default kanan");
    }
    yPref = pref;
    runState = RS_YSEL;
    stateStart = now;
    ySelFirst = true;
    lockoutUntil = now + LOCKOUT_MS;
  }

  // ---- cabang samping: hanya dicari kalau indeks berikutnya jenis ini ----
  if (runState == RS_FOLLOW && now >= lockoutUntil) {
    PlanCfg &p = plans[planNumber - 1];
    int k = idxAfterSawFollow(p);
    int sb = (k < p.cnt && p.type[k] == J_B) ? detectSideBranch() : -1;
    if (sb >= 0 && sb == lastSb) sbSeen++;
    else sbSeen = (sb >= 0) ? 1 : 0;
    lastSb = sb;
    if (sbSeen >= JUNC_CONFIRM) {
      sbSeen = 0;
      sbSide = sb;
      logEvt("Lihat cabang %s sensor=%d", sb == PREF_LEFT ? "kiri" : "kanan", onCnt);
      runState = RS_SB_FWD;
      stateStart = now;
      setMotor(JUNC_SPEED, JUNC_SPEED);
      return;
    }
  }

  // ---- finish: semua indeks plan sudah dijalankan ----
  if (finishMode[planNumber - 1] == FIN_ALL && runState == RS_FOLLOW) {
    PlanCfg &p = plans[planNumber - 1];
    if (p.cnt > 0 && runIdx >= p.cnt && now >= lockoutUntil && now >= sawLockUntil) {
      logEvt("Finish: semua indeks selesai");
      finishBeep();
      stopRun();
      return;
    }
  }

  // ---- hitung error ----
  // err = posisi garis - tengah.
  //   garis di KIRI  -> err negatif -> roda kanan lebih cepat -> robot belok kiri
  //   garis di KANAN -> err positif -> roda kiri lebih cepat  -> robot belok kanan
  // Kp mengatur seberapa tajam belok, Kd meredam goyangan. Tidak ada garis = lurus.
  float err = 0;
  bool lineSeen = true;
  bool ySplit = false;
  if (runState == RS_YSEL) {                           // dua cabang: ikuti cabang yang dipilih
    if (grpCnt >= 2) {                                 // selama masih ada cabang lain yang terlihat
      ySplit = true;
      int g = (yPref == PREF_RIGHT) ? grpCnt - 1 : 0;  // kelompok paling kanan atau paling kiri
      err = (grpStart[g] + grpEnd[g]) / 2.0f - SETPOINT;
      if (ySelFirst) { lastErr = err; ySelFirst = false; }   // hindari lonjakan turunan
    } else if (now - stateStart > Y_MIN_MS) {
      runState = RS_FOLLOW;                            // cabang sudah menyatu atau lewat
      lockoutUntil = now + LOCKOUT_MS;
    }
    if (now - stateStart > Y_TIMEOUT_MS) runState = RS_FOLLOW;
  }
  if (!ySplit) {
    float pos;
    if (computePosition(pos)) {
      err = pos - SETPOINT;
      if (runState == RS_FOLLOW)   sawDetect(pos, now);
      else if (runState == RS_SAW) sawCheckEnd(pos, now);
    } else {
      lineSeen = false;                                // tidak ada sensor yang melihat garis
    }
  }

  if (runState == RS_SAW) {                            // sawtooth rapat: lurus pelan, tanpa koreksi
    setMotor(SAW_SPEED, SAW_SPEED);
    lastErr = 0; dFilt = 0;
    return;
  }

  if (!lineSeen) {
    // Garis keluar lewat pinggir (tikungan tajam): putar ke arah garis terakhir sampai ketemu lagi.
    // Garis hilang saat di tengah (garis putus/celah): terus lurus seperti dulu.
    static float lostDir = 0;
    if (hadLine) lostDir = (fabsf(lastErr) > LOST_PIVOT_ERR) ? lastErr : 0;
    hadLine = false;
    dFilt = 0;
    if (lostDir > 0)      setMotor(speed, 0);              // garis terakhir di kanan: belok kanan
    else if (lostDir < 0) setMotor(0, speed);              // garis terakhir di kiri: belok kiri
    else                  setMotor(speed, speed);
    return;
  }
  if (!hadLine) { lastErr = err; dFilt = 0; hadLine = true; }   // garis baru muncul lagi: jangan hitung lompatan error sebagai turunan

  // turunan disaring supaya noise sensor tidak membuat motor bergetar (Kd tetap pakai skala yang sama)
  dFilt += D_FILTER * ((err - lastErr) - dFilt);
  float corr = kp10 * 0.1f * err + kd * dFilt;
  lastErr = err;

  // makin jauh garis dari tengah, kecepatan dasar makin turun (tikungan lebih aman, lurus tetap V)
  int base = speed - (int)(speed * CURVE_SLOW_PCT / 100.0f * fminf(fabsf(err) / 6.5f, 1.0f));
  corr = constrain(corr, -base, base);                 // roda dalam paling pelan 0 (driver hanya maju), roda luar maks 2x base
  setMotor(base + (int)corr, base - (int)corr);        // corr > 0: kiri lebih cepat; corr < 0: kanan lebih cepat
}

// ============================================================
//  INPUT
// ============================================================
void handleInput() {
  if (screen == SCREEN_RUN) {
    for (int i = 0; i < 6; i++) {       // tombol apa pun menghentikan robot
      if (evt[i]) { stopRun(); break; }
    }
    return;
  }

  int n = itemCount();
  if (n > 0) {
    if (evt[BTN_UP])   cursor = (cursor - 1 + n) % n;
    if (evt[BTN_DOWN]) cursor = (cursor + 1) % n;
  }

  if (evt[BTN_BACK]) { goBack(); return; }             // tombol BACK fisik

  switch (screen) {
    case SCREEN_HOME:
      if (cursor == ITEM_V) {
        if (rep[BTN_PLUS])  speed = min(speed + stepFor(BTN_PLUS), 100);
        if (rep[BTN_MINUS]) speed = max(speed - stepFor(BTN_MINUS), 0);
      } else if (cursor == ITEM_PLAN) {
        if (evt[BTN_PLUS])  planNumber = min(planNumber + 1, PLAN_MAX);
        if (evt[BTN_MINUS]) planNumber = max(planNumber - 1, 1);
      }
      if (evt[BTN_OK]) {
        if (cursor == ITEM_TEAM)       gotoScreen(SCREEN_TEAM, 0);
        else if (cursor == ITEM_MENU)  gotoScreen(SCREEN_MENU, 0);
        else if (cursor == ITEM_PLAN)  gotoScreen(SCREEN_PLAN, 0);
        else if (cursor == ITEM_START) startRun();
        else if (cursor == ITEM_COLOR) lineIsWhite = !lineIsWhite;
      }
      break;

    case SCREEN_TEAM:
      break;                                           // hanya tampilan, kembali dengan tombol BACK

    case SCREEN_SENSOR:                                // +/- (atau atas/bawah) memilih sensor yang angkanya ditampilkan
      if (rep[BTN_PLUS]  || rep[BTN_DOWN]) sensSel = (sensSel + 1) % NUM_SENSOR;
      if (rep[BTN_MINUS] || rep[BTN_UP])   sensSel = (sensSel + NUM_SENSOR - 1) % NUM_SENSOR;
      break;

    case SCREEN_MENU:
      if (evt[BTN_OK]) {
        if (cursor == 0)      gotoScreen(SCREEN_SENSOR, 0);
        else if (cursor == 1) gotoScreen(SCREEN_MOTOR, 0);
        else if (cursor == 2) gotoScreen(SCREEN_CALIB, 0);
        else if (cursor == 3) gotoScreen(SCREEN_SETTING, 0);
        else if (cursor == 4) gotoScreen(SCREEN_MCAL, 0);
        else if (cursor == 5) gotoScreen(SCREEN_REC, 0);
        else if (cursor == 6) gotoScreen(SCREEN_UJI, 0);
        else if (cursor == 8) gotoScreen(SCREEN_SETPOINT, 0);
        else { confirmKind = 0; gotoScreen(SCREEN_CONFIRM, 1); }   // default "Tidak"
      }
      break;

    case SCREEN_MOTOR:
      if (cursor == 0) {
        if (rep[BTN_PLUS])  testL = min(testL + stepFor(BTN_PLUS), 100);
        if (rep[BTN_MINUS]) testL = max(testL - stepFor(BTN_MINUS), 0);
      } else if (cursor == 1) {
        if (rep[BTN_PLUS])  testR = min(testR + stepFor(BTN_PLUS), 100);
        if (rep[BTN_MINUS]) testR = max(testR - stepFor(BTN_MINUS), 0);
      } else if (cursor == 2) {
        if (rep[BTN_PLUS])  turnGain100 = min(turnGain100 + stepFor(BTN_PLUS), 300);
        if (rep[BTN_MINUS]) turnGain100 = max(turnGain100 - stepFor(BTN_MINUS), 50);
      } else if (evt[BTN_OK]) {
        saveSettings();
        showMsg("Setting tersimpan");
      }
      break;

    case SCREEN_CALIB:
      if (evt[BTN_OK]) {
        if (calibrating) stopCalib(); else startCalib();
      }
      break;

    case SCREEN_SETTING:
      if (cursor == 0) {
        if (rep[BTN_PLUS])  kp10 = min(kp10 + stepFor(BTN_PLUS), 999);
        if (rep[BTN_MINUS]) kp10 = max(kp10 - stepFor(BTN_MINUS), 0);
      } else if (cursor == 1) {
        if (rep[BTN_PLUS])  kd = min(kd + stepFor(BTN_PLUS), 999);
        if (rep[BTN_MINUS]) kd = max(kd - stepFor(BTN_MINUS), 0);
      } else if (evt[BTN_OK]) {                        // simpan Kp, Kd, dan kecepatan awal
        saveSettings();
        showMsg("Setting tersimpan");
      }
      break;

    case SCREEN_SETPOINT:
      if (cursor == 0) {
        if (rep[BTN_PLUS])  sp10 = min(sp10 + stepFor(BTN_PLUS), 130);   // langkah 0,1 (ditahan makin cepat)
        if (rep[BTN_MINUS]) sp10 = max(sp10 - stepFor(BTN_MINUS), 0);
      } else if (evt[BTN_OK]) {
        saveSettings();
        showMsg("Setting tersimpan");
      }
      break;

    case SCREEN_MCAL:
      if (evt[BTN_OK]) {
        if (mcState == MC_IDLE) {                      // mulai: motor jalan dengan kecepatan sama
          mcState = MC_RUN;
          cursor = 0;
        } else if (mcState == MC_RUN) {
          if (cursor == 0) {                           // Ya: lurus, simpan gain
            saveSettings();
            gotoScreen(SCREEN_MENU, 4);                // berhenti dan kembali ke menu
            showMsg("Motor kalibrasi OK");
          } else {                                     // Tidak: tanya arah belok
            mcState = MC_DIR;
            cursor = 0;
          }
        } else if (mcState == MC_DIR) {                // 0 = belok kanan (kiri lebih cepat), 1 = belok kiri (kanan lebih cepat)
          mcLeftFaster = (cursor == 0);
          mcState = MC_AMT;
          cursor = 1;                                  // awal di "Sedang"
        } else {                                       // seberapa: sedikit / sedang / sangat belok
          mcAdjust(mcLeftFaster, cursor == 0 ? MCAL_STEP_S : cursor == 1 ? MCAL_STEP_M : MCAL_STEP_L);
          mcState = MC_RUN;
          cursor = 0;
        }
      }
      break;

    case SCREEN_REC:
      if (evt[BTN_OK]) {
        if (recState == REC_PICK) {                    // mulai merekam jenis yang dipilih
          recType = cursor;
          recState = REC_RUN;
          trackReset();
          cursor = 0;
        } else {                                       // selesai: simpan pola puncak dan ada/tidaknya garis di depan
          int c = __builtin_popcount(sensorMask());
          if (trkPeakCnt < 4)      showMsg("Belum ada persimpangan");
          else if (c >= 6)         showMsg("Geser sampai lewat");
          else {
            tpl[recType].peak = trkPeak;
            tpl[recType].ahead = (c >= 1);
            tpl[recType].valid = 1;
            saveTemplates();
            recState = REC_PICK;
            cursor = recType;
            showMsg("Rekaman tersimpan");
          }
        }
      }
      break;

    case SCREEN_UJI:
      if (evt[BTN_OK]) ujiReset();                     // ulangi
      break;


    case SCREEN_PLAN:
      if (evt[BTN_OK]) {
        if (cursor == 0)      gotoScreen(SCREEN_PLANSEL, planNumber - 1);
        else if (cursor == 1) gotoScreen(SCREEN_IDXCFG, 0);
        else if (cursor == 2) gotoScreen(SCREEN_IDXLIST, 0);
        else if (cursor == 3) gotoScreen(SCREEN_FINISH, finishMode[planNumber - 1]);   // kursor di pilihan yang aktif
        else if (cursor == 4) {                        // simpan semua plan ke flash
          savePlans();
          showMsg("Plan tersimpan");
        } else {                                       // kosongkan daftar indeks plan ini, setelah konfirmasi
          confirmKind = 2;
          gotoScreen(SCREEN_CONFIRM, 1);               // awal di "Tidak"
        }
      }
      break;

    case SCREEN_IDXLIST:                               // pilih indeks untuk diubah atau dihapus
      if (evt[BTN_OK] && plans[planNumber - 1].cnt > 0) {
        editIdx = cursor;
        juncType = plans[planNumber - 1].type[editIdx];
        gotoScreen(SCREEN_JUNC, plans[planNumber - 1].pref[editIdx]);
      }
      break;

    case SCREEN_FINISH:
      if (evt[BTN_OK]) {
        finishMode[planNumber - 1] = cursor;           // belum permanen sebelum Simpan plan
        gotoScreen(SCREEN_PLAN, 3);
        showMsg("Finish if diatur");
      }
      break;

    case SCREEN_PLANSEL:
      if (evt[BTN_OK]) {
        planNumber = cursor + 1;
        gotoScreen(SCREEN_PLAN, 0);                    // kembali ke menu plan yang aktif
      }
      break;

    case SCREEN_IDXCFG:
      if (evt[BTN_OK]) {
        if (plans[planNumber - 1].cnt >= MAX_IDX) {
          showMsg("Daftar indeks penuh");
        } else {
          juncType = (cursor == 0) ? J_Y : (cursor == 1) ? J_S : (cursor == 2) ? J_B : J_P;
          editIdx = -1;
          gotoScreen(SCREEN_JUNC, 0);
        }
      }
      break;

    case SCREEN_JUNC:
      if (evt[BTN_OK]) {
        PlanCfg &p = plans[planNumber - 1];
        if (cursor < (juncType == J_P ? 3 : 2)) {                             // 0 = utamakan kanan, 1 = utamakan kiri
          if (editIdx < 0) {                           // indeks baru ditambahkan di urutan terakhir
            p.type[p.cnt] = juncType;
            p.pref[p.cnt] = cursor;
            p.cnt++;
            editIdx = -1;
            gotoScreen(SCREEN_PLAN, 1);                // kembali ke menu plan (kursor di Konfigurasi indeks)
            showMsg("Indeks ditambahkan");             // tampil sekitar 1 detik
          } else {
            p.pref[editIdx] = cursor;
            gotoScreen(SCREEN_IDXLIST, editIdx);       // mengubah indeks: kembali ke daftar, indeks tadi ditandai
          }
        } else {                                       // Hapus
          for (int i = editIdx; i < p.cnt - 1; i++) {
            p.type[i] = p.type[i + 1];
            p.pref[i] = p.pref[i + 1];
          }
          p.cnt--;
          gotoScreen(SCREEN_IDXLIST, p.cnt > 0 ? min(editIdx, p.cnt - 1) : 0);
        }
      }
      break;

    case SCREEN_CONFIRM:
      if (evt[BTN_OK]) {
        if (cursor == 0) {                             // Ya
          if (confirmKind == 1) {
            beginRun();                                // start tanpa kalibrasi
          } else if (confirmKind == 2) {
            plans[planNumber - 1].cnt = 0;             // kosongkan daftar indeks plan ini
            gotoScreen(SCREEN_PLAN, 5);                // kembali ke menu plan (belum disimpan ke flash)
            showMsg("Plan direset");                   // buzzer + jeda sekitar 1 detik
          } else {
            stopMotor();
            delay(100);
            ESP.restart();
          }
        } else {                                       // Tidak
          goBack();
        }
      }
      break;

    default:
      break;
  }
}

// ============================================================
//  SETUP / LOOP
// ============================================================
// ============================================================
//  LAYAR AWAL (logo 60x60, 1 bit per piksel)
// ============================================================
const unsigned char logoBmp[] PROGMEM = {
  0x00, 0x00, 0x01, 0xFF, 0xF8, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0xFF, 0xFC, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x06, 0x0C, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x0F, 0x0C, 0x00, 0x00, 0x00,
  0x00, 0x02, 0x03, 0x0F, 0x0C, 0x04, 0x00, 0x00,
  0x00, 0x0F, 0x1F, 0x19, 0x8F, 0x8F, 0x00, 0x00,
  0x00, 0x1F, 0xFC, 0x19, 0x83, 0xFF, 0x80, 0x00,
  0x00, 0x39, 0xE0, 0x19, 0x80, 0x79, 0xC0, 0x00,
  0x00, 0x60, 0xC0, 0xF9, 0xF0, 0x30, 0x60, 0x00,
  0x00, 0xC0, 0x03, 0xF9, 0xFE, 0x00, 0x30, 0x00,
  0x01, 0x80, 0x1F, 0x19, 0x8F, 0x80, 0x18, 0x00,
  0x03, 0x00, 0x3C, 0x19, 0x83, 0xC0, 0x0C, 0x00,
  0x07, 0x00, 0xF0, 0x19, 0x80, 0xF0, 0x0E, 0x00,
  0x06, 0x01, 0xC0, 0x19, 0x80, 0x38, 0x06, 0x00,
  0x0E, 0x03, 0x80, 0x19, 0x80, 0x1C, 0x07, 0x00,
  0x07, 0x07, 0x00, 0x19, 0x80, 0x0E, 0x0E, 0x00,
  0x03, 0x8E, 0x00, 0x19, 0x80, 0x07, 0x1C, 0x00,
  0x03, 0x8C, 0x00, 0x19, 0x80, 0x03, 0x1C, 0x00,
  0x03, 0x18, 0x00, 0x19, 0x80, 0x01, 0x8C, 0x00,
  0x06, 0x38, 0x00, 0x19, 0x80, 0x01, 0xC6, 0x00,
  0x06, 0x30, 0x00, 0x19, 0x80, 0x00, 0xC6, 0x00,
  0x06, 0x30, 0x00, 0x19, 0xC0, 0x00, 0xC6, 0x00,
  0x7C, 0x60, 0x00, 0x36, 0xC0, 0x00, 0x63, 0xE0,
  0xFC, 0x60, 0x0C, 0x3F, 0xC3, 0x00, 0x63, 0xF0,
  0xC0, 0xC0, 0x0F, 0xBF, 0xDF, 0x00, 0x30, 0x30,
  0xC0, 0xC1, 0xCD, 0xF9, 0xFB, 0x38, 0x30, 0x30,
  0xC0, 0xC1, 0xF4, 0x70, 0xE2, 0xF8, 0x30, 0x30,
  0xC0, 0xC0, 0xFE, 0x30, 0xC7, 0xF0, 0x30, 0x30,
  0xC0, 0xC0, 0xCE, 0x60, 0x67, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xC4, 0xC0, 0x32, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xCC, 0xC0, 0x33, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xCD, 0x80, 0x1B, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xCD, 0x80, 0x1B, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xCD, 0x80, 0x1B, 0x30, 0x30, 0x30,
  0xC0, 0xC0, 0xC9, 0x80, 0x19, 0x30, 0x30, 0x30,
  0xFC, 0xC0, 0xCB, 0x00, 0x0D, 0x30, 0x33, 0xF0,
  0xFC, 0x60, 0xCB, 0x00, 0x0D, 0x30, 0x63, 0xF0,
  0x0C, 0x60, 0xCB, 0x00, 0x0D, 0x30, 0x63, 0x00,
  0x06, 0x30, 0xCD, 0x00, 0x0B, 0x30, 0xC6, 0x00,
  0x06, 0x30, 0x6D, 0x80, 0x1B, 0x60, 0xC6, 0x00,
  0x06, 0x38, 0x67, 0x80, 0x1E, 0x61, 0xC6, 0x00,
  0x03, 0x18, 0x33, 0x80, 0x1C, 0xC1, 0x8C, 0x00,
  0x03, 0x0C, 0x1D, 0xC0, 0x3B, 0x83, 0x0C, 0x00,
  0x07, 0x0E, 0x0F, 0xE0, 0x7F, 0x07, 0x0E, 0x00,
  0x0E, 0x07, 0x03, 0xF0, 0xFC, 0x0E, 0x07, 0x00,
  0x0C, 0x03, 0x80, 0xF9, 0xF0, 0x1C, 0x03, 0x00,
  0x06, 0x01, 0xC1, 0x9F, 0x98, 0x38, 0x06, 0x00,
  0x07, 0x00, 0xFF, 0x06, 0x0F, 0xF0, 0x0E, 0x00,
  0x03, 0x00, 0x3E, 0x00, 0x07, 0xC0, 0x0C, 0x00,
  0x01, 0x80, 0x18, 0x00, 0x01, 0x80, 0x18, 0x00,
  0x00, 0xC0, 0x1F, 0xFF, 0xFF, 0x80, 0x30, 0x00,
  0x00, 0x61, 0x8F, 0xFF, 0xFF, 0x18, 0x60, 0x00,
  0x00, 0x3B, 0xE0, 0x00, 0x00, 0x7D, 0xC0, 0x00,
  0x00, 0x1F, 0x7C, 0x00, 0x03, 0xEF, 0x80, 0x00,
  0x00, 0x0E, 0x1F, 0x00, 0x0F, 0x87, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x00, 0x0C, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x00, 0x0C, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x00, 0x0C, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0xFF, 0xFC, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x01, 0xFF, 0xF8, 0x00, 0x00, 0x00
};

void showSplash() {
  display.clearDisplay();
  display.drawBitmap(2, 2, logoBmp, 60, 60, SSD1306_WHITE);
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(68, 14);
  display.print("Line");
  display.setCursor(68, 26);
  display.print("Follower");
  display.setCursor(68, 44);
  display.print("Kelompok 2");
  flushDisplay();
  delay(2000);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.println("Firmware v4: mux S0=23 S1=15 S2=18 S3=19 COM=32");   // penanda versi untuk cek upload

  for (int i = 0; i < 6; i++) {
    pinMode(btnPins[i], INPUT_PULLUP);
    lastReading[i] = HIGH;
    stableState[i] = HIGH;
  }

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_MUX_S0, OUTPUT);
  pinMode(PIN_MUX_S1, OUTPUT);
  pinMode(PIN_MUX_S2, OUTPUT);
  pinMode(PIN_MUX_S3, OUTPUT);
  pinMode(PIN_IR_LED, OUTPUT);
  pinMode(PIN_MOTOR_EN, OUTPUT);
  pinMode(PIN_MOTOR_IS, INPUT);
  digitalWrite(PIN_IR_LED, HIGH);          // LED sensor menyala terus

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pwmSetup();
  jingleBells();                           // lagu pembuka saat robot dinyalakan (3 detik; ubah angka 3000 di jingleBells() untuk lebih lambat/cepat)
  stopMotor();

  for (int i = 0; i < NUM_SENSOR; i++) { calMin[i] = 0; calMax[i] = 4095; }

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("Buffer layar gagal");   // tidak ada OLED fisik, hanya buffer gambar

  loadPlans();                             // muat plan yang tersimpan
  loadSettings();                          // muat Kp, Kd, dan kecepatan awal
  loadTemplates();                         // muat rekaman persimpangan
  wifiBegin();
  showSplash();
  screen = SCREEN_CALIB;                   // setelah boot langsung ke layar kalibrasi; tetap bisa dibuka lagi dari menu
  cursor = 0;
}

void loop() {
  if (otaBusy) {                           // upload lewat WiFi sedang jalan: robot berhenti
    stopMotor();
    delay(10);
    return;
  }
  linkPoll();
  readButtons();
  handleInput();

  if (screen == SCREEN_RUN) {              // saat jalan: hanya kontrol, layar tidak diupdate
    runStep();
    return;
  }

  if (screen == SCREEN_MOTOR) setMotor(testL, testR);
  if (screen == SCREEN_MCAL && mcState != MC_IDLE) setMotor(MCAL_SPEED, MCAL_SPEED);
  if (screen == SCREEN_CALIB && calibrating) sampleCalib();
  if (screen == SCREEN_REC || screen == SCREEN_UJI) {            // baca sensor tiap siklus agar persimpangan tidak terlewat
    readSensorsRaw();
    updateNorm();
    if (screen == SCREEN_REC) { if (recState == REC_RUN) recSense(); }
    else ujiSense();
  }

  if (millis() - lastUpdate >= 100) {
    lastUpdate = millis();
    switch (screen) {
      case SCREEN_HOME:    drawHome();    break;
      case SCREEN_TEAM:    drawTeam();    break;
      case SCREEN_MENU:    drawMenu();    break;
      case SCREEN_SENSOR:  drawSensor();  break;
      case SCREEN_MOTOR:   drawMotor();   break;
      case SCREEN_MCAL:    drawMcal();    break;
      case SCREEN_REC:     drawRec();     break;
      case SCREEN_UJI:     drawUji();     break;
      case SCREEN_CALIB:   drawCalib();   break;
      case SCREEN_SETTING: drawSetting(); break;
      case SCREEN_SETPOINT: drawSetpoint(); break;
      case SCREEN_CONFIRM: drawConfirm(); break;
      case SCREEN_PLAN:    drawPlan();    break;
      case SCREEN_PLANSEL: drawPlanSel(); break;
      case SCREEN_FINISH:  drawFinish();  break;
      case SCREEN_IDXCFG:  drawIdxCfg();  break;
      case SCREEN_IDXLIST: drawIdxList(); break;
      case SCREEN_JUNC:    drawJunc();    break;
      default: break;
    }
  }
}

// ============================================================
//  HALAMAN DASHBOARD (disajikan robot di http://192.168.4.1)
// ============================================================
const char* dashPage() {
  static const char page[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Dashboard Robot Line Follower</title>
<style>
  :root { --bg:#0f141a; --panel:#18202a; --line:#2a3644; --text:#e6edf3; --muted:#8b98a8; --accent:#4aa3ff; --ok:#3ecf8e; --bad:#ff6b6b; }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif; }
  main { max-width:980px; margin:0 auto; padding:20px 16px 40px; }
  h1 { font-size:20px; margin:0 0 14px; }
  h1 small { display:block; font-weight:400; color:var(--muted); font-size:13px; }
  button { font:inherit; color:var(--text); background:var(--panel); border:1px solid var(--line); border-radius:8px; padding:8px 12px; cursor:pointer; }
  button:hover { border-color:var(--accent); }
  .status { display:flex; align-items:center; gap:8px; color:var(--muted); font-size:13px; margin-bottom:10px; }
  .dot { width:10px; height:10px; border-radius:50%; background:var(--bad); }
  .dot.on { background:var(--ok); }
  .grid { display:grid; grid-template-columns:minmax(0,1fr) 280px; gap:16px; align-items:start; }
  @media (max-width:820px) { .grid { grid-template-columns:1fr; } }
  .card { background:var(--panel); border:1px solid var(--line); border-radius:12px; padding:16px; }
  .screen-wrap { background:#000; border-radius:8px; padding:10px; border:1px solid var(--line); }
  canvas { display:block; width:100%; height:auto; image-rendering:pixelated; background:#060a0f; border-radius:4px; }
  .hint { color:var(--muted); font-size:12.5px; margin:10px 0 0; }
  h2 { font-size:13px; text-transform:uppercase; letter-spacing:.06em; color:var(--muted); margin:0 0 10px; }
  .pad { display:grid; gap:10px; }
  .pad .row { display:grid; grid-template-columns:repeat(3,1fr); gap:10px; }
  .pad button { padding:16px 6px; font-weight:600; user-select:none; touch-action:none; }
  .pad button small { display:block; font-weight:400; color:var(--muted); font-size:11px; }
  .pad button.down { border-color:var(--accent); background:#12304d; }
</style>
</head>
<body>
<main>
  <h1>Dashboard Robot Line Follower <small>Kelompok 2 · layar robot lewat WiFi</small></h1>
  <div class="grid">
    <section class="card">
      <div class="status"><span id="dot" class="dot"></span><span id="state">Menghubungi robot...</span></div>
      <div class="screen-wrap"><canvas id="oled" width="128" height="64"></canvas></div>
      <p class="hint">Keyboard: ↑ ↓ pindah · Enter = OK · Backspace atau Esc = BACK · ← atau − = -CEPAT · → atau + = +CEPAT. Tahan tombol untuk mempercepat angka.</p>
    </section>
    <section class="card">
      <h2>Log persimpangan</h2>
      <pre id="log" style="margin:0;max-height:180px;overflow:auto;font-size:12px;white-space:pre-wrap">(menunggu)</pre>
    </section>
    <section class="card">
      <h2>Tombol</h2>
      <div class="pad">
        <div class="row"><span></span><button data-b="1">▲<small>ATAS</small></button><span></span></div>
        <div class="row"><button data-b="4">−<small>-CEPAT</small></button><button data-b="0">OK</button><button data-b="3">+<small>+CEPAT</small></button></div>
        <div class="row"><span></span><button data-b="2">▼<small>BAWAH</small></button><span></span></div>
        <div class="row"><span></span><button data-b="5">BACK</button><span></span></div>
      </div>
    </section>
  </div>
</main>
<script>
(() => {
  const W = 128, H = 64;
  const ctx = document.getElementById('oled').getContext('2d');
  const dot = document.getElementById('dot'), stateEl = document.getElementById('state');
  const ON = '#d8f0ff', OFF = '#060a0f';
  let seq = -1, mask = 0, okAt = 0, frames = 0, busy = false;

  function draw(buf) {
    ctx.fillStyle = OFF; ctx.fillRect(0, 0, W, H); ctx.fillStyle = ON;
    for (let p = 0; p < 8; p++) for (let x = 0; x < W; x++) {
      const v = buf[p * W + x]; if (!v) continue;
      for (let b = 0; b < 8; b++) if (v & (1 << b)) ctx.fillRect(x, p * 8 + b, 1, 1);
    }
  }
  function setState(ok, t) { dot.classList.toggle('on', ok); stateEl.textContent = t; }

  // tombol: mask bit n = tombol n ditekan (urutan OK, ATAS, BAWAH, +CEPAT, -CEPAT, BACK)
  function mark(b, down) { const el = document.querySelector('[data-b="' + b + '"]'); if (el) el.classList.toggle('down', down); }
  function setBtn(b, down) {
    const was = (mask >> b) & 1;
    if (!!was === down) return;
    mask = down ? (mask | (1 << b)) : (mask & ~(1 << b));
    mark(b, down);
    fetch('/m?m=' + mask, { cache: 'no-store' }).catch(() => {});
  }
  document.querySelectorAll('[data-b]').forEach(el => {
    const b = +el.dataset.b;
    el.addEventListener('pointerdown', e => { e.preventDefault(); el.setPointerCapture(e.pointerId); setBtn(b, true); });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t => el.addEventListener(t, () => setBtn(b, false)));
  });
  const keymap = { ArrowUp: 1, ArrowDown: 2, Enter: 0, Backspace: 5, Escape: 5, ArrowLeft: 4, '-': 4, ArrowRight: 3, '+': 3, '=': 3 };
  window.addEventListener('keydown', e => { if (!(e.key in keymap) || e.repeat) return; e.preventDefault(); setBtn(keymap[e.key], true); });
  window.addEventListener('keyup', e => { if (e.key in keymap) setBtn(keymap[e.key], false); });
  window.addEventListener('blur', () => { for (let b = 0; b < 6; b++) setBtn(b, false); });

  // ambil layar dari robot: ulang terus; mask tombol ikut dikirim sebagai penjaga kalau ada perintah hilang
  async function poll() {
    if (busy) return; busy = true;
    try {
      const ac = new AbortController(), to = setTimeout(() => ac.abort(), 1500);   // robot tidak menjawab = putus
      const r = await fetch('/f?s=' + seq + '&m=' + mask, { cache: 'no-store', signal: ac.signal });
      clearTimeout(to);
      if (r.status === 200) {
        const t = await r.text(), i = t.indexOf(':');
        const bin = atob(t.slice(i + 1));
        if (bin.length === 1024) {
          const a = new Uint8Array(1024);
          for (let k = 0; k < 1024; k++) a[k] = bin.charCodeAt(k);
          draw(a); seq = +t.slice(0, i); frames++;
        }
      }
      okAt = performance.now();
      setState(true, 'Terhubung ke robot · ' + frames + ' layar');
    } catch (e) {
      if (performance.now() - okAt > 2500) setState(false, 'Putus dari robot (cek WiFi robot di laptop)');
    }
    busy = false;
  }
  setInterval(poll, 80);
  poll();

  // log persimpangan: ambil baris baru tiap 600 ms
  const logEl = document.getElementById('log');
  let logNext = 0, logBusy = false, logLines = [];
  async function pollLog() {
    if (logBusy) return; logBusy = true;
    try {
      const r = await fetch('/l?n=' + logNext, { cache: 'no-store' });
      const rows = (await r.text()).split('\n');
      const total = +rows[0];
      if (total < logNext) { logNext = 0; logLines = []; }       // robot di-restart
      for (let k = 1; k < rows.length; k++) {
        const i = rows[k].indexOf(':'); if (i < 0) continue;
        logLines.push(rows[k].slice(i + 1)); logNext = +rows[k].slice(0, i) + 1;
      }
      if (logLines.length > 200) logLines = logLines.slice(-200);
      if (logLines.length) { logEl.textContent = logLines.join('\n'); logEl.scrollTop = logEl.scrollHeight; }
    } catch (e) {}
    logBusy = false;
  }
  setInterval(pollLog, 600);
})();
</script>
</body>
</html>
)rawliteral";
  return page;
}
