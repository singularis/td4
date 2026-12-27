#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "board_jpg.h"
#include "photos_jpg.h"
#include "page_gz.h"

// Home SSID. ESP32 uses 2.4 GHz.
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";
const char* hostname = "td4";

// ESP pin map. Every wire goes through a BSS138, HV side on the TD4.
const int clockPin = 13;   // manual-clock pad
const int resetPin = 14;   // reset pad, low = reset
const int healthPin = 2;   // on-board LED
const int qPin = 27;       // 74HC74 Q, saved carry
const int carryPin = 26;   // 74HC283 pin 9, carry of this add
const int dipPin[8] = {25, 33, 32, 15, 4, 16, 17, 5};  // DIP 8 .. DIP 1
const int sumPin[4] = {34, 35, 36, 39};                // 74HC283 sum, weights 1, 2, 4, 8

// All types sit above the first function, so the Arduino prototypes can see them.
enum Mode { MODE_IDLE, MODE_RUN, MODE_E2E, MODE_LED, MODE_WALK, MODE_PIN, MODE_MANUAL, MODE_LAMPS };
enum E2EState { E2E_IDLE, E2E_RUNNING, E2E_PASS, E2E_FAIL };

struct Cpu {
  uint8_t a = 0, b = 0, out = 0, pc = 0, c = 0;
};

// What the ESP reads just before a rising clock edge.
struct Edge {
  uint8_t rom, sum, carry, q;
};

extern const char API_DOCS[];

WebServer server(80);

Mode mode = MODE_IDLE;
int clockHz = 1;
int clockLevel = HIGH;
unsigned long cycleStart = 0;
bool paused = false;
int stepsLeft = 0;
int runClocksLeft = 0;
unsigned long runStopAt = 0;
char runMsg[64] = "";

bool resetHold = false;
unsigned long resetStart = 0;
const unsigned long resetPulseMs = 200;

// Board view, built only from the adder pins, Q and the DIP wire readback.
Cpu board;
uint8_t presented = 0;   // ROM byte the ESP is driving now
uint8_t wireDiff = 0;    // bits where the wires disagreed with that byte
bool halted = false;
unsigned long edges = 0;

uint8_t prog[16] = {0xB3, 0xBC, 0xF0};

// Uses every data bit, A, B, the lamps, carry, JNC taken and not taken, JMP.
// Row 7 must be skipped. Lamps go 9, then 6, then the CPU stays on row 12.
const uint8_t e2eRom[16] = {
  0x35, 0x0A, 0x40, 0x51, 0xE7, 0x99, 0xE8, 0xBF, 0x10, 0x06, 0x40, 0x90, 0xFC, 0, 0, 0
};
const int e2eMaxChecks = 40;
Cpu model;
E2EState e2eState = E2E_IDLE;
int e2eChecks = 0;
char e2eMsg[160] = "not run";

bool lampsOn = false;
int walkStep = 0;
const uint8_t walkSeq[5] = {0x01, 0x02, 0x04, 0x08, 0x0F};
int pinIndex = 0;
uint8_t manualRom = 0;
uint8_t lampMask = 0;

// /compute runs at 100 Hz. Raise apiHalfMs if long wires smear the edges.
const int apiHalfMs = 5;
const int apiResetMs = 20;
const int apiTraceMax = 64;
bool lastProbeOk = false;

const unsigned long healthEveryMs = 10000;
const unsigned long healthOnMs = 150;
unsigned long healthMark = 0;
bool healthOn = false;

// Trace bits: 0 clock, 1 reset, 2 Q, 3 carry, 4..11 DIP 8..1 wires, 12..15 sum 1, 2, 4, 8.
const int clocksPerProgram = 16;
const int programsOnScreen = 2;
const int samplesPerClock = 20;
const int traceLen = clocksPerProgram * programsOnScreen * samplesPerClock;
uint16_t traceBuf[traceLen];
int tracePos = 0;
unsigned long traceSeq = 0;
unsigned long traceMark = 0;

const char* const opText[16] = {
  "ADD A,", "MOV A,B", "IN A", "MOV A,", "MOV B,A", "ADD B,", "IN B", "MOV B,",
  "OUT B", "OUT B", "OUT ", "OUT ", "JNC B+", "JMP B+", "JNC ", "JMP "
};

// ---------- small helpers ----------

const char* modeName(Mode m) {
  switch (m) {
    case MODE_RUN: return "run";
    case MODE_E2E: return "e2e";
    case MODE_LED: return "led";
    case MODE_WALK: return "walk";
    case MODE_PIN: return "pin";
    case MODE_MANUAL: return "manual";
    case MODE_LAMPS: return "lamps";
    default: return "idle";
  }
}

const char* e2eName(E2EState s) {
  switch (s) {
    case E2E_RUNNING: return "running";
    case E2E_PASS: return "pass";
    case E2E_FAIL: return "fail";
    default: return "idle";
  }
}

void bits8(uint8_t v, char* buf) {
  for (int i = 0; i < 8; i++) buf[i] = ((v >> (7 - i)) & 1) ? '1' : '0';
  buf[8] = 0;
}

void bits4(uint8_t v, char* buf) {
  for (int i = 0; i < 4; i++) buf[i] = ((v >> (3 - i)) & 1) ? '1' : '0';
  buf[4] = 0;
}

void opName(uint8_t rom, char* buf, size_t len) {
  const char* t = opText[rom >> 4];
  uint8_t n = rom & 15;
  char last = t[strlen(t) - 1];
  if (last == ',' || last == ' ' || last == '+') snprintf(buf, len, "%s%u", t, n);
  else if (n) snprintf(buf, len, "%s+%u", t, n);
  else snprintf(buf, len, "%s", t);
}

// "ok", or which DIP wires did not follow the ESP, e.g. "DIP6 low".
void wireText(uint8_t diff, uint8_t wires, char* buf, size_t len) {
  if (!diff) {
    snprintf(buf, len, "ok");
    return;
  }
  buf[0] = 0;
  for (int i = 0; i < 8; i++) {
    uint8_t bit = 1 << (7 - i);
    if (!(diff & bit)) continue;
    size_t n = strlen(buf);
    snprintf(buf + n, len - n, "%sDIP%d %s", n ? " " : "", 8 - i, (wires & bit) ? "low" : "high");
  }
}

void cors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Cache-Control", "no-cache");
}

void sendJson(int code, const String& body) {
  cors();
  server.send(code, "application/json", body);
}

// ---------- wires ----------

// Bit 7 is DIP 8, bit 0 is DIP 1. A 1 is a switch that is on, a low wire.
// The level is set before the pin turns into an output, so nothing flashes low.
void writeRom(uint8_t rom) {
  presented = rom;
  for (int i = 0; i < 8; i++) {
    digitalWrite(dipPin[i], ((rom >> (7 - i)) & 1) ? LOW : HIGH);
    pinMode(dipPin[i], OUTPUT);
  }
}

// Command 1011 is OUT <- 0 + data, so the lamps show the data bits.
void writeOut(uint8_t data) {
  writeRom((0xB << 4) | (data & 0x0F));
}

void dipsOff() {
  writeRom(0);
}

// The other seven pins listen. The shifter pull-up holds each one high,
// so a pin that reads low is touching the pin under test.
void writeOnePin(int index) {
  presented = 1 << (7 - index);
  for (int i = 0; i < 8; i++) {
    if (i == index) {
      digitalWrite(dipPin[i], LOW);
      pinMode(dipPin[i], OUTPUT);
    } else {
      pinMode(dipPin[i], INPUT);
    }
  }
}

// The instruction the TD4 really sees, read back from the wires.
uint8_t readWires() {
  uint8_t rom = 0;
  for (int i = 0; i < 8; i++) {
    if (digitalRead(dipPin[i]) == LOW) rom |= (uint8_t)(1 << (7 - i));
  }
  return rom;
}

uint8_t readSum() {
  uint8_t v = 0;
  for (int i = 0; i < 4; i++) {
    if (digitalRead(sumPin[i]) == HIGH) v |= (uint8_t)(1 << i);
  }
  return v;
}

Edge readEdge() {
  Edge e;
  e.sum = readSum();
  e.carry = digitalRead(carryPin) == HIGH ? 1 : 0;
  e.q = digitalRead(qPin) == HIGH ? 1 : 0;
  e.rom = readWires();
  return e;
}

// ---------- the CPU rules, from the kit decoder ----------
// SEL A = DIP5 | DIP8, SEL B = DIP6. Write: DIP 8 7 = 00 A, 01 B, 10 lamps, 11 PC.
// PC loads when DIP5 is on or the saved carry is 0. The input port is taken as 0.

uint8_t predictSum(const Cpu& s, uint8_t rom, uint8_t& carry) {
  uint8_t op = rom >> 4;
  bool selA = (op & 1) || (op & 8);
  bool selB = op & 2;
  uint8_t src = 0;
  if (!selB && !selA) src = s.a;
  else if (!selB && selA) src = s.b;
  int total = src + (rom & 0x0F);
  carry = total > 15 ? 1 : 0;
  return total & 0x0F;
}

// Applies one clock edge. Returns true when the instruction writes the PC.
bool applyEdge(Cpu& s, uint8_t rom, uint8_t sum, uint8_t carry) {
  uint8_t op = rom >> 4;
  bool d8 = op & 8, d7 = op & 4, d5 = op & 1;
  if (!d8 && !d7) s.a = sum;
  else if (!d8 && d7) s.b = sum;
  else if (d8 && !d7) s.out = sum;
  bool writesPc = d8 && d7;
  if (writesPc && (d5 || s.c == 0)) s.pc = sum;
  else s.pc = (s.pc + 1) & 15;
  s.c = carry;
  return writesPc;
}

// ---------- trace ----------

void pushSample() {
  uint16_t s = 0;
  if (digitalRead(clockPin)) s |= 1;
  if (digitalRead(resetPin)) s |= 2;
  if (digitalRead(qPin)) s |= 4;
  if (digitalRead(carryPin)) s |= 8;
  for (int i = 0; i < 8; i++) {
    if (digitalRead(dipPin[i])) s |= (uint16_t)1 << (4 + i);
  }
  s |= (uint16_t)readSum() << 12;
  traceBuf[tracePos] = s;
  tracePos = (tracePos + 1) % traceLen;
  traceSeq++;
}

unsigned long periodMs() {
  return 1000UL / (unsigned long)clockHz;
}

unsigned long traceStep() {
  unsigned long step = periodMs() / samplesPerClock;
  return step < 1 ? 1 : step;
}

void serviceTrace() {
  unsigned long step = traceStep();
  unsigned long now = millis();
  int guard = 0;
  while (now - traceMark >= step && guard < 8) {
    traceMark += step;
    pushSample();
    guard++;
  }
  if (now - traceMark >= step) traceMark = now;
}

void setHz(int hz) {
  clockHz = constrain(hz, 1, 10);
  cycleStart = millis();
  traceMark = cycleStart;
  tracePos = 0;
  for (int i = 0; i < traceLen; i++) traceBuf[i] = 0;
}

// ---------- reset, modes, E2E ----------

void presentRow() {
  if (mode == MODE_RUN) writeRom(prog[board.pc]);
  else if (mode == MODE_E2E) writeRom(e2eRom[board.pc]);
}

void startReset() {
  digitalWrite(resetPin, LOW);
  resetHold = true;
  resetStart = millis();
  board = Cpu();
  halted = false;
  presentRow();
  Serial.println("RST");
}

void serviceReset() {
  if (resetHold && millis() - resetStart >= resetPulseMs) {
    digitalWrite(resetPin, HIGH);
    resetHold = false;
  }
}

void startE2E() {
  model = Cpu();
  e2eChecks = 0;
  e2eState = E2E_RUNNING;
  snprintf(e2eMsg, sizeof(e2eMsg), "running");
  startReset();
}

void setMode(Mode next) {
  if (mode == MODE_E2E && next != MODE_E2E && e2eState == E2E_RUNNING) {
    e2eState = E2E_IDLE;
    snprintf(e2eMsg, sizeof(e2eMsg), "stopped");
  }
  mode = next;
  lampsOn = false;
  walkStep = 0;
  pinIndex = 0;
  switch (mode) {
    case MODE_RUN: startReset(); break;
    case MODE_E2E: startE2E(); break;
    case MODE_LED: lampsOn = true; writeOut(0x0F); break;
    case MODE_WALK: writeOut(walkSeq[0]); break;
    case MODE_PIN: writeOnePin(0); break;
    case MODE_MANUAL: manualRom = 0; writeRom(0); break;
    case MODE_LAMPS: lampMask = 0; writeOut(0); break;
    default: dipsOff(); break;
  }
  Serial.print("MODE ");
  Serial.println(modeName(mode));
}

void toggleMode(Mode m) {
  setMode(mode == m ? MODE_IDLE : m);
}

void finishE2E(bool pass) {
  e2eState = pass ? E2E_PASS : E2E_FAIL;
  Serial.println(e2eMsg);
  setMode(MODE_IDLE);
}

// Called before the board applies the edge. Sets e2eState to FAIL on a mismatch.
bool e2eModelHalted = false;
void checkE2E(const Edge& e) {
  uint8_t pc = model.pc;
  uint8_t sent = e2eRom[pc];
  char op[16];
  opName(sent, op, sizeof(op));
  if (e.rom != sent) {
    char w[96];
    wireText(e.rom ^ sent, e.rom, w, sizeof(w));
    snprintf(e2eMsg, sizeof(e2eMsg), "FAIL row %u %s: wires %s", pc, op, w);
    e2eState = E2E_FAIL;
    return;
  }
  if (e.q != model.c) {
    snprintf(e2eMsg, sizeof(e2eMsg), "FAIL row %u %s: saved carry Q want %u got %u", pc, op, model.c, e.q);
    e2eState = E2E_FAIL;
    return;
  }
  uint8_t wantC;
  uint8_t want = predictSum(model, sent, wantC);
  if (e.sum != want || e.carry != wantC) {
    snprintf(e2eMsg, sizeof(e2eMsg), "FAIL row %u %s: sum want %u got %u, carry want %u got %u",
             pc, op, want, e.sum, wantC, e.carry);
    e2eState = E2E_FAIL;
    return;
  }
  bool writesPc = applyEdge(model, sent, want, wantC);
  e2eModelHalted = writesPc && model.pc == pc;
  e2eChecks++;
}

void afterE2EEdge() {
  if (e2eState == E2E_FAIL) {
    finishE2E(false);
  } else if (board.pc != model.pc) {
    snprintf(e2eMsg, sizeof(e2eMsg), "FAIL: board went to row %u, model to row %u", board.pc, model.pc);
    finishE2E(false);
  } else if (e2eModelHalted) {
    bool pass = board.out == model.out;
    char lamps[5];
    bits4(board.out, lamps);
    if (pass) snprintf(e2eMsg, sizeof(e2eMsg), "PASS: %d clocks, every wire, sum and carry matched, lamps %s", e2eChecks, lamps);
    else snprintf(e2eMsg, sizeof(e2eMsg), "FAIL: lamps %u, want %u", board.out, model.out);
    finishE2E(pass);
  } else if (e2eChecks >= e2eMaxChecks) {
    snprintf(e2eMsg, sizeof(e2eMsg), "FAIL: no halt after %d clocks", e2eChecks);
    finishE2E(false);
  } else {
    snprintf(e2eMsg, sizeof(e2eMsg), "running, %d clocks OK", e2eChecks);
  }
}

// ---------- clock ----------

void logEdge(uint8_t pc, const Edge& e) {
  char op[16], rom[9];
  opName(e.rom, op, sizeof(op));
  bits8(e.rom, rom);
  Serial.printf("%s pc %u %-9s rom %s sum %u c %u q %u | A %u B %u OUT %u", modeName(mode), pc, op, rom,
                e.sum, e.carry, e.q, board.a, board.b, board.out);
  if (wireDiff) {
    char w[96];
    wireText(wireDiff, e.rom, w, sizeof(w));
    Serial.print(" WIRES ");
    Serial.print(w);
  }
  Serial.println();
}

void logPinTest() {
  Serial.printf("PIN DIP%d GPIO%d", 8 - pinIndex, dipPin[pinIndex]);
  bool clean = true;
  for (int i = 0; i < 8; i++) {
    if (i == pinIndex || digitalRead(dipPin[i]) == HIGH) continue;
    Serial.printf(" SHORT DIP%d", 8 - i);
    clean = false;
  }
  Serial.println(clean ? " OK" : "");
}

// Runs while the clock is still low, so the sum is this instruction's answer.
void onEdge() {
  if (resetHold) return;
  Edge e = readEdge();
  uint8_t pc = board.pc;
  wireDiff = mode == MODE_PIN ? 0 : (uint8_t)(presented ^ e.rom);
  if (mode == MODE_E2E) checkE2E(e);
  board.c = e.q;
  bool writesPc = applyEdge(board, e.rom, e.sum, e.carry);
  halted = writesPc && board.pc == pc && board.c == e.q;
  edges++;
  logEdge(pc, e);
  if (mode == MODE_PIN) logPinTest();
  if (mode == MODE_E2E) afterE2EEdge();
  if (mode != MODE_RUN) return;
  bool timeUp = runStopAt && millis() - runStopAt < 0x80000000UL;
  if (!timeUp && runClocksLeft > 0) {
    runClocksLeft--;
    timeUp = runClocksLeft == 0;
  }
  if (!timeUp) return;
  snprintf(runMsg, sizeof(runMsg), runStopAt ? "Stopped after 5 min" : "Stopped after 16 clocks");
  Serial.println(runMsg);
  setMode(MODE_IDLE);
}

void afterEdge() {
  if (mode == MODE_RUN || mode == MODE_E2E) {
    presentRow();
  } else if (mode == MODE_PIN) {
    pinIndex = (pinIndex + 1) % 8;
    writeOnePin(pinIndex);
  }
}

void newCycle() {
  if (mode == MODE_LED) {
    lampsOn = !lampsOn;
    writeOut(lampsOn ? 0x0F : 0x00);
  } else if (mode == MODE_WALK) {
    walkStep = (walkStep + 1) % 5;
    writeOut(walkSeq[walkStep]);
  }
}

// Low for the first half of each period, high for the second.
// Paused holds the clock high after the current period ends.
void serviceClock() {
  unsigned long now = millis();
  unsigned long period = periodMs();
  if (now - cycleStart >= period) {
    if (paused && stepsLeft == 0) return;
    cycleStart = now;
    newCycle();
  }
  int level = now - cycleStart < period / 2 ? LOW : HIGH;
  if (level == clockLevel) return;
  if (level == HIGH) {
    onEdge();
    digitalWrite(clockPin, HIGH);
    clockLevel = HIGH;
    afterEdge();
    if (stepsLeft > 0) stepsLeft--;
  } else {
    digitalWrite(clockPin, LOW);
    clockLevel = LOW;
  }
}

void serviceHealth() {
  unsigned long now = millis();
  if (!healthOn && now - healthMark >= healthEveryMs) {
    digitalWrite(healthPin, HIGH);
    healthOn = true;
    healthMark = now;
  } else if (healthOn && now - healthMark >= healthOnMs) {
    digitalWrite(healthPin, LOW);
    healthOn = false;
    healthMark = now;
  }
}

// ---------- program input ----------

// Accepts [[0,0,1,1,0,1,0,1], ...], ["00110101", ...], [53, ...]
// or {"program": [...], "steps": 64}. Row bits are DIP 8 first.
int parseProgram(const String& s, uint8_t* rom, int& steps, const char*& err) {
  for (int i = 0; i < 16; i++) rom[i] = 0;
  int k = s.indexOf("\"steps\"");
  if (k >= 0) {
    int colon = s.indexOf(':', k);
    if (colon > 0) steps = s.substring(colon + 1).toInt();
  }
  int p = s.indexOf("\"program\"");
  p = s.indexOf('[', p < 0 ? 0 : p);
  if (p < 0) {
    err = "send a JSON array of up to 16 rows, each 8 bits, DIP 8 first";
    return -1;
  }
  int n = s.length();
  int rows = 0;
  for (int i = p + 1; i < n;) {
    char ch = s[i];
    if (ch == ']') return rows;
    if (ch == ',' || isspace((unsigned char)ch)) {
      i++;
      continue;
    }
    if (rows >= 16) {
      err = "at most 16 rows";
      return -1;
    }
    int value = 0, bits = 0;
    if (ch == '[' || ch == '"') {
      char close = ch == '[' ? ']' : '"';
      for (i++; i < n && s[i] != close; i++) {
        char b = s[i];
        if (b == '0' || b == '1') {
          value = (value << 1) | (b - '0');
          bits++;
        } else if (b != ',' && b != '_' && !isspace((unsigned char)b)) {
          err = "row bits must be 0 or 1";
          return -1;
        }
      }
      if (i >= n) break;
      i++;
    } else if (isdigit((unsigned char)ch)) {
      for (; i < n && isdigit((unsigned char)s[i]); i++) value = value * 10 + (s[i] - '0');
      if (value > 255) {
        err = "a number row must be 0..255";
        return -1;
      }
      bits = 8;
    } else {
      err = "unexpected character in program";
      return -1;
    }
    if (bits != 8) {
      err = "each row needs exactly 8 bits: 4 command then 4 data";
      return -1;
    }
    rom[rows++] = value;
  }
  err = "the program array is not closed";
  return -1;
}

// JSON body, or ?program=..., or a raw body that curl sent as a form.
String requestBody() {
  if (server.hasArg("plain")) return server.arg("plain");
  if (server.hasArg("program")) return server.arg("program");
  if (server.args() > 0 && server.argName(0).indexOf('[') >= 0) {
    String s = server.argName(0);
    if (server.arg(0).length()) s += "=" + server.arg(0);
    return s;
  }
  return "";
}

// ---------- JSON views ----------

String statusJson() {
  char buf[1200], rom[9], op[16], w[96], man[9], prg[33];
  uint8_t wires = readWires();
  bits8(wires, rom);
  opName(wires, op, sizeof(op));
  wireText(wireDiff, wires, w, sizeof(w));
  bits8(manualRom, man);
  for (int i = 0; i < 16; i++) snprintf(prg + i * 2, 3, "%02x", prog[i]);
  snprintf(buf, sizeof(buf),
           "{\"mode\":\"%s\",\"busy\":%s,\"hz\":%d,\"paused\":%s,\"reset\":%s,\"span_ms\":%lu,"
           "\"pc\":%u,\"a\":%u,\"b\":%u,\"out\":%u,\"q\":%d,\"carry\":%d,\"sum\":%u,"
           "\"rom\":\"%s\",\"op\":\"%s\",\"halted\":%s,\"wires\":\"%s\",\"edges\":%lu,"
           "\"manual\":\"%s\",\"lamps_debug\":%u,\"prog\":\"%s\","
           "\"run_long\":%s,\"run_left\":%d,\"run_msg\":\"%s\","
           "\"e2e\":{\"state\":\"%s\",\"msg\":\"%s\"}}",
           modeName(mode), mode != MODE_IDLE ? "true" : "false", clockHz, paused ? "true" : "false",
           resetHold ? "true" : "false",
           traceStep() * (unsigned long)traceLen,
           board.pc, board.a, board.b, board.out, digitalRead(qPin), digitalRead(carryPin), readSum(),
           rom, op, halted ? "true" : "false", w, edges,
           man, lampMask, prg,
           (mode == MODE_RUN && runStopAt) ? "true" : "false", runClocksLeft, runMsg,
           e2eName(e2eState), e2eMsg);
  return String(buf);
}

// Command 1011 adds the data to zero, so the sum must follow the data with no clock.
bool probeTd4() {
  writeRom(0xB5);
  delayMicroseconds(500);
  uint8_t a = readSum();
  writeRom(0xBA);
  delayMicroseconds(500);
  uint8_t b = readSum();
  dipsOff();
  return a == 5 && b == 10;
}

// ---------- HTTP handlers ----------

void handlePage() {
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html; charset=utf-8", (PGM_P)PAGE_GZ, PAGE_GZ_LEN);
}

void handleAbout() {
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html; charset=utf-8", (PGM_P)ABOUT_GZ, ABOUT_GZ_LEN);
}

void handleBoard() {
  server.sendHeader("Cache-Control", "max-age=86400");
  server.send_P(200, "image/jpeg", (PGM_P)BOARD_JPG, BOARD_JPG_LEN);
}

void sendPhoto(PGM_P data, uint32_t len) {
  server.sendHeader("Cache-Control", "max-age=86400");
  server.send_P(200, "image/jpeg", data, len);
}

void handleFront() { sendPhoto((PGM_P)FRONT_JPG, FRONT_JPG_LEN); }
void handleTop() { sendPhoto((PGM_P)TOP_JPG, TOP_JPG_LEN); }
void handleWires() { sendPhoto((PGM_P)WIRES_JPG, WIRES_JPG_LEN); }
void handleBack() { sendPhoto((PGM_P)BACK_JPG, BACK_JPG_LEN); }

void handleApiDocs() {
  cors();
  server.send_P(200, "text/plain; charset=utf-8", API_DOCS);
}

void handleStatus() {
  sendJson(200, statusJson());
}

void handleHealth() {
  bool probed = mode == MODE_IDLE;
  if (probed) lastProbeOk = probeTd4();
  char buf[260];
  snprintf(buf, sizeof(buf),
           "{\"ok\":true,\"td4\":%s,\"check\":\"%s\",\"busy\":%s,\"mode\":\"%s\","
           "\"uptime_s\":%lu,\"ip\":\"%s\",\"rssi\":%d}",
           lastProbeOk ? "true" : "false",
           probed ? "adder answered OUT 5 and OUT 10" : "last check, TD4 is busy",
           mode != MODE_IDLE ? "true" : "false", modeName(mode), millis() / 1000,
           WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  sendJson(lastProbeOk ? 200 : 503, buf);
}

void handleBusy() {
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"busy\":%s,\"mode\":\"%s\"}", mode != MODE_IDLE ? "true" : "false", modeName(mode));
  sendJson(200, buf);
}

void handleTrace() {
  static const char hexd[] = "0123456789abcdef";
  static char body[traceLen * 5 + 32];
  int n = snprintf(body, 32, "%lu,%d", traceSeq, tracePos);
  for (int i = 0; i < traceLen; i++) {
    uint16_t v = traceBuf[i];
    body[n++] = ',';
    body[n++] = hexd[(v >> 12) & 15];
    body[n++] = hexd[(v >> 8) & 15];
    body[n++] = hexd[(v >> 4) & 15];
    body[n++] = hexd[v & 15];
  }
  body[n] = 0;
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "text/plain", body);
}

void handleClock() {
  if (server.hasArg("hz")) setHz(server.arg("hz").toInt());
  handleStatus();
}

void handlePause() {
  paused = !paused;
  stepsLeft = 0;
  handleStatus();
}

void handleStep() {
  paused = true;
  stepsLeft++;
  handleStatus();
}

void handleReset() {
  if (mode == MODE_E2E) startE2E();
  else startReset();
  handleStatus();
}

void handleRun() {
  uint8_t rom[16];
  int steps = 0;
  const char* err = nullptr;
  if (parseProgram(requestBody(), rom, steps, err) < 0) {
    sendJson(400, String("{\"ok\":false,\"error\":\"") + err + "\"}");
    return;
  }
  memcpy(prog, rom, sizeof(prog));
  bool longRun = server.hasArg("long");
  if (longRun) {
    runClocksLeft = 0;
    runStopAt = millis() + 5UL * 60UL * 1000UL;
    snprintf(runMsg, sizeof(runMsg), "Running, stops after 5 min");
  } else {
    runClocksLeft = 16;
    runStopAt = 0;
    snprintf(runMsg, sizeof(runMsg), "Running 16 clocks");
  }
  setMode(MODE_RUN);
  handleStatus();
}

void handleStop() {
  snprintf(runMsg, sizeof(runMsg), "Stopped");
  runClocksLeft = 0;
  runStopAt = 0;
  setMode(MODE_IDLE);
  handleStatus();
}

void serviceWifi() {
  static unsigned long sawWifi = 0;
  if (sawWifi == 0) sawWifi = millis();
  if (WiFi.status() == WL_CONNECTED) {
    sawWifi = millis();
    return;
  }
  if (millis() - sawWifi < 20000) return;
  Serial.println("WiFi lost, restarting");
  delay(100);
  ESP.restart();
}

void handleE2E() {
  toggleMode(MODE_E2E);
  handleStatus();
}

void handleDebug() {
  String m = server.arg("mode");
  if (m == "led") toggleMode(MODE_LED);
  else if (m == "walk") toggleMode(MODE_WALK);
  else if (m == "pin") toggleMode(MODE_PIN);
  else if (m == "manual") toggleMode(MODE_MANUAL);
  else if (m == "lamps") toggleMode(MODE_LAMPS);
  handleStatus();
}

void handleBit() {
  if (mode != MODE_MANUAL) setMode(MODE_MANUAL);
  int i = server.arg("i").toInt();
  if (i >= 0 && i < 8) manualRom ^= (uint8_t)(1 << (7 - i));
  writeRom(manualRom);
  handleStatus();
}

void handleLamp() {
  if (mode != MODE_LAMPS) setMode(MODE_LAMPS);
  int i = server.arg("i").toInt();
  if (i >= 0 && i < 4) lampMask ^= (uint8_t)(1 << i);
  writeOut(lampMask);
  handleStatus();
}

// Runs a program at 100 Hz from reset and reports what the board did.
// The board values come from the adder pins. The model runs alongside;
// "match" is false at the first clock where they disagree.
void handleCompute() {
  if (mode != MODE_IDLE) {
    sendJson(409, String("{\"ok\":false,\"error\":\"busy\",\"mode\":\"") + modeName(mode) + "\"}");
    return;
  }
  uint8_t rom[16];
  int steps = 64;
  const char* err = nullptr;
  if (parseProgram(requestBody(), rom, steps, err) < 0) {
    sendJson(400, String("{\"ok\":false,\"error\":\"") + err + "\"}");
    return;
  }
  if (server.hasArg("steps")) steps = server.arg("steps").toInt();
  steps = constrain(steps, 1, 256);

  digitalWrite(clockPin, HIGH);
  digitalWrite(resetPin, LOW);
  delay(apiResetMs);
  digitalWrite(resetPin, HIGH);
  delay(2);
  board = Cpu();
  Cpu sim;
  bool match = true, stop = false;
  int firstMismatch = -1, n = 0;
  String trace;
  trace.reserve(apiTraceMax * 96);

  while (n < steps && !stop) {
    uint8_t pc = board.pc;
    writeRom(rom[pc]);
    digitalWrite(clockPin, LOW);
    delay(apiHalfMs);
    Edge e = readEdge();
    pushSample();
    uint8_t wantC;
    uint8_t want = predictSum(sim, rom[sim.pc], wantC);
    bool ok = sim.pc == pc && e.rom == rom[pc] && e.sum == want && e.carry == wantC && e.q == sim.c;
    if (!ok && match) {
      match = false;
      firstMismatch = n;
    }
    applyEdge(sim, rom[sim.pc], want, wantC);
    board.c = e.q;
    bool writesPc = applyEdge(board, e.rom, e.sum, e.carry);
    digitalWrite(clockPin, HIGH);
    stop = writesPc && board.pc == pc && board.c == e.q;
    if (n < apiTraceMax) {
      char op[16], bits[9], item[128];
      opName(e.rom, op, sizeof(op));
      bits8(e.rom, bits);
      snprintf(item, sizeof(item),
               "%s{\"pc\":%u,\"rom\":\"%s\",\"op\":\"%s\",\"sum\":%u,\"carry\":%u,\"a\":%u,\"b\":%u,\"out\":%u}",
               n ? "," : "", pc, bits, op, e.sum, e.carry, board.a, board.b, board.out);
      trace += item;
    }
    n++;
    delay(apiHalfMs);
    pushSample();
  }

  dipsOff();
  clockLevel = HIGH;
  cycleStart = millis();
  traceMark = cycleStart;
  halted = stop;
  edges += n;

  char lamps[5], head[320];
  bits4(board.out, lamps);
  char mism[12];
  if (firstMismatch < 0) snprintf(mism, sizeof(mism), "null");
  else snprintf(mism, sizeof(mism), "%d", firstMismatch);
  snprintf(head, sizeof(head),
           "{\"ok\":true,\"halted\":%s,\"steps\":%d,\"match\":%s,\"first_mismatch\":%s,"
           "\"lamps\":\"%s\",\"out\":%u,\"a\":%u,\"b\":%u,\"pc\":%u,\"c\":%u,"
           "\"trace_truncated\":%s,\"trace\":[",
           stop ? "true" : "false", n, match ? "true" : "false", mism,
           lamps, board.out, board.a, board.b, board.pc, board.c, n > apiTraceMax ? "true" : "false");
  String body;
  body.reserve(strlen(head) + trace.length() + 4);
  body += head;
  body += trace;
  body += "]}";
  Serial.printf("API compute %d steps, lamps %s, match %d\n", n, lamps, match);
  sendJson(200, body);
}

void handleNotFound() {
  if (server.method() == HTTP_OPTIONS) {
    cors();
    server.send(204);
    return;
  }
  String s = "TD4 computer here: a real 4-bit CPU made of 74HC chips, clocked by an ESP32.\n";
  s += "Nothing lives at " + server.uri() + ".\n";
  s += "Feel free to use all my CPU power: 4 bits, 16 program rows, about 100 instructions per second.\n";
  s += "Docs: GET /api (same text at /llms.txt). Is it up: GET /health. Run code: POST /compute.\n";
  cors();
  server.send(404, "text/plain; charset=utf-8", s);
}

// ---------- setup / loop ----------

void setup() {
  pinMode(clockPin, OUTPUT);
  digitalWrite(clockPin, HIGH);
  pinMode(resetPin, OUTPUT);
  digitalWrite(resetPin, HIGH);
  pinMode(healthPin, OUTPUT);
  digitalWrite(healthPin, LOW);
  pinMode(qPin, INPUT);
  pinMode(carryPin, INPUT);
  for (int i = 0; i < 4; i++) pinMode(sumPin[i], INPUT);
  dipsOff();
  setHz(1);

  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(hostname);
  WiFi.begin(ssid, password);
  Serial.print("WiFi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  Serial.println(WiFi.localIP());
  if (MDNS.begin(hostname)) MDNS.addService("http", "tcp", 80);

  server.on("/", HTTP_GET, handlePage);
  server.on("/about", HTTP_GET, handleAbout);
  server.on("/board.jpg", HTTP_GET, handleBoard);
  server.on("/front.jpg", HTTP_GET, handleFront);
  server.on("/top.jpg", HTTP_GET, handleTop);
  server.on("/wires.jpg", HTTP_GET, handleWires);
  server.on("/back.jpg", HTTP_GET, handleBack);
  server.on("/api", HTTP_GET, handleApiDocs);
  server.on("/llms.txt", HTTP_GET, handleApiDocs);
  server.on("/health", HTTP_GET, handleHealth);
  server.on("/busy", HTTP_GET, handleBusy);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/compute", HTTP_POST, handleCompute);
  server.on("/compute", HTTP_GET, handleCompute);
  server.on("/trace", HTTP_GET, handleTrace);
  server.on("/clock", HTTP_POST, handleClock);
  server.on("/pause", HTTP_POST, handlePause);
  server.on("/step", HTTP_POST, handleStep);
  server.on("/reset", HTTP_POST, handleReset);
  server.on("/run", HTTP_POST, handleRun);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/e2e", HTTP_POST, handleE2E);
  server.on("/debug", HTTP_POST, handleDebug);
  server.on("/bit", HTTP_POST, handleBit);
  server.on("/lamp", HTTP_POST, handleLamp);
  server.onNotFound(handleNotFound);
  server.begin();

  startReset();
}

void loop() {
  serviceWifi();
  serviceHealth();
  serviceReset();
  serviceClock();
  serviceTrace();
  server.handleClient();
}

// ---------- API docs, served at /api and /llms.txt ----------

const char API_DOCS[] PROGMEM = R"td4(# TD4 computer

A real TD4 4-bit CPU, built from 74HC chips, driven by an ESP32.
The ESP plays the ROM: 16 rows of 8 switches. It clocks the CPU and reads
the adder pins back, so every answer below comes from the hardware.
Feel free to use all my CPU power.

Base URL: http://td4.local  (or the IP shown on the serial monitor)
All answers are JSON except /api, /llms.txt and unknown paths. CORS is open.

## GET /health
200 {"ok":true,"td4":true,"check":"adder answered OUT 5 and OUT 10",...}
503 when the adder check fails. When the CPU is busy, the last check is reported.

## GET /busy
{"busy":false,"mode":"idle"}
mode: idle, run, e2e, led, walk, pin, manual, lamps. /compute needs idle.

## GET /status
Live view: pc, a, b, out (lamps), q (saved carry), carry, sum,
rom (instruction on the wires), op, halted, wires, e2e result.

## POST /compute
Runs a program on the CPU from reset at 100 Hz and returns what the board did.
Body: JSON array of up to 16 rows. A row is 8 bits, DIP 8 first:
4 command bits, then 4 data bits (weights 8 4 2 1).

  [[1,0,1,1,0,1,0,1],[1,1,1,1,0,0,0,1]]        OUT 5, then JMP 1

Also accepted: "10110101" strings, numbers 0..255, or
{"program":[...],"steps":128}. Missing rows are 00000000 (ADD A,0).
It stops on a jump to its own row (halt) or after "steps" clocks
(default 64, max 256). 409 when busy, 400 on bad input.

  curl -X POST http://td4.local/compute -H 'Content-Type: application/json' \
       -d '[[1,0,1,1,0,1,0,1],[1,1,1,1,0,0,0,1]]'

Answer:
  {"ok":true,"halted":true,"steps":2,"match":true,"first_mismatch":null,
   "lamps":"0101","out":5,"a":0,"b":0,"pc":1,"c":0,"trace_truncated":false,
   "trace":[{"pc":0,"rom":"10110101","op":"OUT 5","sum":5,"carry":0,"a":0,"b":0,"out":5}, ...]}

trace: one entry per clock (first 64), registers after that clock.
match: the ESP also runs its own model of the CPU; true when the board
agreed on every clock. first_mismatch is the clock number where it did not.

## Instruction set
command  name      does
0000     ADD A,n   A = A + n
0001     MOV A,B   A = B + n
0010     IN A      A = input + n
0011     MOV A,n   A = n
0100     MOV B,A   B = A + n
0101     ADD B,n   B = B + n
0110     IN B      B = input + n
0111     MOV B,n   B = n
1001     OUT B     lamps = B + n
1011     OUT n     lamps = n
1110     JNC n     jump to n when the carry of the previous instruction is 0
1111     JMP n     jump to n

Every instruction adds n. Carry is 1 when an add passes 15. The CPU stores
it on the clock, so JNC tests the instruction before it. There is no
ADD A,B: add by counting. The input port is not wired; IN reads 4 switches
on the board (the model assumes 0). After reset A, B, lamps, PC and carry are 0.

## Examples
Count on the lamps until 15, then stop (send "steps":128):
  ["00000001","11100011","11110010","01000000","10010000","11110000"]
  ADD A,1 / JNC 3 / JMP 2 (halt) / MOV B,A / OUT B / JMP 0

## Page controls (POST, they answer with /status)
/clock?hz=1..10  /pause  /step  /reset
/run (body as /compute) runs 16 clocks, then stops
/run?long=1 runs until 5 minutes, then stops
/stop
/e2e  /debug?mode=led|walk|pin|manual|lamps  /bit?i=0..7  /lamp?i=0..3

Kit and schematics: https://github.com/wuxx/TD4-4BIT-CPU
)td4";

// ---------- web page ----------

