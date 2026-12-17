// EMG single-channel test - minimal version, 2 kHz sampling + calibration commands A / B / C
// Reads one EMG channel, builds an envelope, compares it with ONE fixed threshold,
// lights the on-board "L" LED while active, and prints envelope + threshold.
//
// Serial Monitor: 115200 baud, line ending = "Newline". Commands (upper or lower case):
//   A       relax for 10 s            -> UL(min) = highest envelope at rest
//   B       contract and hold for 5 s -> 3 lowest troughs (choose UL(max)) and 3 highest peaks (choose UT(max))
//   L1/L2/L3  choose UL(max) from the listed troughs   (or "L 24.5" to type your own value)
//   U1/U2/U3  choose UT(max) from the listed peaks     (or "U 80" to type your own value)
//   C       one short contraction within 3 s -> P = highest envelope, E = plateau estimate
//   S       print the summary of all bounds
//   X       pause / resume the envelope stream
//   ?       help
// The stream pauses automatically when A, B or C starts, so the results stay readable.

#include <stdlib.h>
#include <ctype.h>

// ================= 1. Signal settings =================
const int   EMG_PIN   = A0;      // EMG signal input
const int   LED_PIN   = 13;      // on-board "L" LED: on while the channel is active
const float OFFSET    = 0;       // baseline of the raw signal (ADC units); 512 only if the circuit is biased at 2.5 V
const float THRESHOLD = 35;      // single threshold for the LED - starting value, retune after calibration
const unsigned long SAMPLE_US = 500;   // sampling period in microseconds: 500 us = 2000 Hz
const float ALPHA     = 0.00623; // smoothing factor = 1 - exp(-0.5 ms / 80 ms): about 80 ms time constant at 2 kHz

// ================= 2. Calibration settings =================
const unsigned long A_MS = 10000;      // A: relax for 10 s
const unsigned long B_MS = 5000;       // B: contract for 5 s
const unsigned long C_MS = 3000;       // C: window for one short contraction
const unsigned long B_SKIP_MS = 500;   // B: ignore the first 0.5 s (reaction time + envelope rising from rest)
const unsigned long REC_PERIOD_MS = 10;          // B and C store one envelope value every 10 ms
const int   MAX_REC = 500;                       // 5 s / 10 ms
const float DELTA = 3.0;               // a trough / peak only counts if the envelope moves at least 3 ADC units away from it
const float UT_GAP = 0.20;             // UT(min) = UL(max) + 20 % of (UT(max) - UL(max)), at least DELTA
const float PLATEAU_TOL = 0.20;        // plateau: (max - min) inside the segment <= 20 % of its mean
const unsigned long PLATEAU_MIN_MS = 150;        // plateau must last at least 150 ms

// ================= 3. Runtime state =================
float env = 0;                         // envelope
unsigned long lastSample = 0, lastPrint = 0;
bool streaming = true;

char mode = 0;                         // 0 = idle, 'A', 'B' or 'C' while measuring
unsigned long recStart = 0, lastRec = 0, lastTick = 0;
uint16_t buf[MAX_REC];                 // envelope x 10, stored as integers to save memory
int nRec = 0;
float restMax = 0;  double restSum = 0;  unsigned long restN = 0;

float troughs[3]; int nT = 0;          // lowest distinct troughs, ascending
float peaks[3];   int nP = 0;          // highest distinct peaks, descending
float ULmin = -1, ULmax = -1, UTmin = -1, UTmax = -1;   // -1 = not set yet

char cmdBuf[24];
uint8_t cmdLen = 0;

// ================= 4. Helpers =================
unsigned long durationOf(char m) { return m == 'A' ? A_MS : (m == 'B' ? B_MS : C_MS); }

void printVal(const __FlashStringHelper* name, float v) {
  Serial.print(name);
  if (v < 0) Serial.println(F("not set")); else Serial.println(v, 1);
}

// keep the 3 lowest distinct values, sorted ascending
void insertLow(float* a, int& n, float v) {
  for (int i = 0; i < n; i++) if (fabs(a[i] - v) < 0.05) return;
  if (n < 3) a[n++] = v; else if (v < a[2]) a[2] = v; else return;
  for (int i = n - 1; i > 0 && a[i] < a[i - 1]; i--) { float t = a[i]; a[i] = a[i - 1]; a[i - 1] = t; }
}

// keep the 3 highest distinct values, sorted descending
void insertHigh(float* a, int& n, float v) {
  for (int i = 0; i < n; i++) if (fabs(a[i] - v) < 0.05) return;
  if (n < 3) a[n++] = v; else if (v > a[2]) a[2] = v; else return;
  for (int i = n - 1; i > 0 && a[i] > a[i - 1]; i--) { float t = a[i]; a[i] = a[i - 1]; a[i - 1] = t; }
}

// ================= 5. Bounds and summary =================
void computeUTmin() {
  UTmin = -1;
  if (ULmax < 0 || UTmax < 0) return;
  if (UTmax <= ULmax) {
    Serial.println(F("# WARNING: UT(max) <= UL(max): no room for a hysteresis band. Choose a higher peak or a lower trough."));
    return;
  }
  float gap = UT_GAP * (UTmax - ULmax);
  if (gap < DELTA) gap = DELTA;
  UTmin = ULmax + gap;                               // always above UL(max)
  if (UTmin >= UTmax) {
    UTmin = (ULmax + UTmax) / 2;
    Serial.println(F("# NOTE: band is narrow, UT(min) set to the midpoint of UL(max) and UT(max)."));
  }
}

void printSummary() {
  Serial.println(F("# ---------- Schmitt trigger bounds ----------"));
  printVal(F("# UL(min) lower threshold, lowest allowed  = "), ULmin);
  printVal(F("# UL(max) lower threshold, highest allowed = "), ULmax);
  printVal(F("# UT(min) upper threshold, lowest allowed  = "), UTmin);
  printVal(F("# UT(max) upper threshold, highest allowed = "), UTmax);
  if (ULmin >= 0 && ULmax >= 0 && ULmin >= ULmax)
    Serial.println(F("# WARNING: UL(min) >= UL(max): rest level reaches the contraction troughs. Move the electrode or raise the gain."));
  if (ULmin >= 0 && ULmax > ULmin && UTmin > ULmax) {
    Serial.println(F("# -> choose T_LOW  between UL(min) and UL(max)"));
    Serial.println(F("# -> choose T_HIGH between UT(min) and UT(max)"));
  }
}

// ================= 6. Measurements =================
void startMeasure(char m) {
  mode = m;
  recStart = millis(); lastRec = recStart; lastTick = recStart;
  nRec = 0;
  streaming = false;
  if (m == 'A') { restMax = 0; restSum = 0; restN = 0; Serial.println(F("# A: RELAX now - measuring 10 s ...")); }
  else if (m == 'B') Serial.println(F("# B: CONTRACT now and HOLD for 5 s ..."));
  else Serial.println(F("# C: make ONE short contraction within the next 3 s ..."));
}

void finishA() {
  ULmin = restMax;
  Serial.println(F("# A done."));
  Serial.print(F("# rest mean = ")); Serial.println(restN ? restSum / restN : 0, 1);
  Serial.print(F("# rest max  = ")); Serial.println(restMax, 1);
  Serial.print(F("# UL(min) = ")); Serial.print(ULmin, 1);
  Serial.println(F("   (the lower threshold must stay ABOVE this value)"));
  if (ULmax >= 0) printSummary();
}

void finishB() {
  int s = B_SKIP_MS / REC_PERIOD_MS;
  if (s >= nRec) { Serial.println(F("# B: not enough data")); return; }
  nT = 0; nP = 0;
  float v0 = buf[s] / 10.0;
  float mn = v0, mx = v0, wmin = v0, wmax = v0;
  bool lookMax = true;
  // peak / trough detection with a minimum swing of DELTA (ignores tiny wiggles)
  for (int i = s; i < nRec; i++) {
    float v = buf[i] / 10.0;
    if (v < wmin) wmin = v;
    if (v > wmax) wmax = v;
    if (v > mx) mx = v;
    if (v < mn) mn = v;
    if (lookMax) {
      if (v < mx - DELTA) { insertHigh(peaks, nP, mx); mn = v; lookMax = false; }
    } else {
      if (v > mn + DELTA) { insertLow(troughs, nT, mn); mx = v; lookMax = true; }
    }
  }
  Serial.println(F("# B done (first 0.5 s ignored)."));
  if (nT == 0) { troughs[0] = wmin; nT = 1; Serial.println(F("# no clear trough found - using the minimum of the window")); }
  if (nP == 0) { peaks[0] = wmax;  nP = 1; Serial.println(F("# no clear peak found - using the maximum of the window")); }

  Serial.print(F("# Troughs, lowest first:"));
  for (int i = 0; i < nT; i++) { Serial.print(F("   L")); Serial.print(i + 1); Serial.print(F(" = ")); Serial.print(troughs[i], 1); }
  Serial.println();
  Serial.println(F("#   -> type L1 / L2 / L3 to choose UL(max)   (or e.g. \"L 24.5\" for your own value)"));

  Serial.print(F("# Peaks, highest first:"));
  for (int i = 0; i < nP; i++) { Serial.print(F("   U")); Serial.print(i + 1); Serial.print(F(" = ")); Serial.print(peaks[i], 1); }
  Serial.println();
  Serial.println(F("#   -> type U1 / U2 / U3 to choose UT(max)   (or e.g. \"U 80\" for your own value)"));

  if (ULmin >= 0 && troughs[0] <= ULmin)
    Serial.println(F("# WARNING: lowest trough <= UL(min): during contraction the envelope drops to the rest level."));
}

void finishC() {
  if (nRec == 0) { Serial.println(F("# C: no data")); return; }
  float P = 0; int iP = 0;
  for (int i = 0; i < nRec; i++) { float v = buf[i] / 10.0; if (v > P) { P = v; iP = i; } }

  // plateau = longest stretch above rest level whose spread stays within PLATEAU_TOL of its mean
  float floorV = (ULmin >= 0) ? ULmin : 0.3 * P;
  int bestS = -1, bestL = 0; float bestMean = 0;
  for (int i = 0; i < nRec; i++) {
    float mn = 1e9, mx = -1, sum = 0;
    for (int j = i; j < nRec; j++) {
      float v = buf[j] / 10.0;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      sum += v;
      int len = j - i + 1;
      float mean = sum / len;
      if (mean <= floorV || (mx - mn) > PLATEAU_TOL * mean) break;
      if (len > bestL) { bestL = len; bestS = i; bestMean = mean; }
    }
  }

  Serial.println(F("# C done."));
  Serial.print(F("# P = ")); Serial.print(P, 1);
  Serial.print(F("   (highest envelope, at ")); Serial.print(iP * REC_PERIOD_MS / 1000.0, 2); Serial.println(F(" s)"));
  if (bestS >= 0 && (unsigned long)bestL * REC_PERIOD_MS >= PLATEAU_MIN_MS) {
    Serial.print(F("# E = ")); Serial.print(bestMean, 1);
    Serial.print(F("   (plateau ")); Serial.print(bestL * REC_PERIOD_MS / 1000.0, 2);
    Serial.print(F(" s long, from ")); Serial.print(bestS * REC_PERIOD_MS / 1000.0, 2);
    Serial.print(F(" s to ")); Serial.print((bestS + bestL) * REC_PERIOD_MS / 1000.0, 2);
    Serial.println(F(" s)"));
  } else {
    Serial.println(F("# E = none   (no flat part of at least 0.15 s above the rest level)"));
  }
}

// called after every sample while a measurement is running
void recordStep() {
  unsigned long now = millis();
  if (mode == 'A') {
    if (env > restMax) restMax = env;
    restSum += env; restN++;
  } else if (now - lastRec >= REC_PERIOD_MS && nRec < MAX_REC) {
    lastRec += REC_PERIOD_MS;
    buf[nRec++] = (uint16_t)(env * 10 + 0.5);
  }
  if (now - recStart >= durationOf(mode)) {
    char m = mode;
    mode = 0;
    if (m == 'A') finishA(); else if (m == 'B') finishB(); else finishC();
    lastSample = micros();               // restart the sampling grid after the analysis pause
    return;
  }
  if (now - lastTick >= 1000) {          // countdown, once per second
    lastTick += 1000;
    Serial.print(F("# ")); Serial.println((durationOf(mode) - (now - recStart) + 500) / 1000);
  }
}

// ================= 7. Serial commands =================
void chooseBound(char c, char* p) {
  float val;
  float* list = (c == 'L') ? troughs : peaks;
  int n = (c == 'L') ? nT : nP;
  if (isdigit(p[0]) && p[1] == '\0') {             // "L2" -> option from the list
    int idx = p[0] - '1';
    if (idx < 0 || idx >= n) { Serial.println(F("# that option does not exist - run B first or check the list")); return; }
    val = list[idx];
  } else {                                         // "L 24.5" -> own value
    val = strtod(p, NULL);
    if (val <= 0) { Serial.println(F("# usage: L1 / L2 / L3 or \"L value\"  (same for U)")); return; }
  }
  if (c == 'L') { ULmax = val; Serial.print(F("# UL(max) set to ")); }
  else          { UTmax = val; Serial.print(F("# UT(max) set to ")); }
  Serial.println(val, 1);
  computeUTmin();
  if (ULmax >= 0 && UTmax >= 0) printSummary();
}

void printHelp() {
  Serial.println(F("# A relax 10 s | B contract 5 s | L1-L3 / U1-U3 choose bounds | C short contraction 3 s"));
  Serial.println(F("# S summary | X pause/resume stream | ? help"));
}

void handleCommand(char* s) {
  char c = toupper(s[0]);
  if (mode && c != 'X') { Serial.println(F("# busy - wait until the measurement ends")); return; }
  switch (c) {
    case 'A': case 'B': case 'C': startMeasure(c); break;
    case 'L': case 'U': chooseBound(c, s + 1); break;
    case 'S': printSummary(); break;
    case 'X': streaming = !streaming; break;
    case '?': printHelp(); break;
    default:  Serial.println(F("# unknown command, type ? for help"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen > 0) { cmdBuf[cmdLen] = '\0'; handleCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

// ================= 8. setup / loop =================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
}

void loop() {
  // Sample every 0.5 ms: remove offset, rectify (absolute value), smooth
  if (micros() - lastSample >= SAMPLE_US) {
    lastSample += SAMPLE_US;                     // fixed time grid, so the average rate stays at 2 kHz
    float x = analogRead(EMG_PIN);
    env += ALPHA * (fabs(x - OFFSET) - env);
    digitalWrite(LED_PIN, env > THRESHOLD ? HIGH : LOW);
    if (mode) recordStep();
  }

  // Print every 10 ms: envelope <tab> threshold   (paused while measuring)
  if (streaming && millis() - lastPrint >= 10) {
    lastPrint = millis();
    Serial.print(env);
    Serial.print('\t');
    Serial.println(THRESHOLD);
  }

  readSerial();
}
