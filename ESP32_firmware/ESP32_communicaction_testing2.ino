/*
this code doesnt really work currently

*/


/*
==============================================================
 BLE Motor Emulator – Test Firmware (V2.2)
 ESP32 – same NUS UUIDs & advertising as the motor platform
 --------------------------------------------------------------
 Purpose : exercise the full web-client path (play / stop /
           parsing / graphing) without a real motor.

 Behaviour:
   - 'interruptor' == 'on'  and params PASS validation
       -> start streaming CSV telemetry over TX
   - 'interruptor' == 'off' -> stop streaming
   - Any FAIL / SKIP / PARSE_ERROR behaves exactly like the
     motor firmware would (nothing streamed, verdict logged).

 Telemetry format (edit in tickStream() if your motor differs):
     t,ref,meas,out\n
   t     elapsed seconds since stream start (3 dp)
   ref   reference / set-point
   meas  emulated measured value
   out   emulated control effort

   Different modes produce clearly different traces so you can
   verify each mode separately:
     Step : ref jumps offset -> offset+A at t0, meas lags
     Sine : ref = offset + A*sin(w*t+phi), meas ~90% amplitude,
            phase-shifted
     PID  : ref = des_speed, meas rises with ~0.3 s tau,
            out = Kp*(ref-meas)

 IMPORTANT: validateParams() MUST stay in sync with the copy in
            the motor firmware. Change limits in one, change both.
==============================================================
*/

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ArduinoJson.h>
#include <math.h>
#include <string.h>

// === BLE (identical to motor firmware) ===
#define BLE_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define BLE_RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define BLE_TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// Echo raw lines back over TX. Keep 1 with nRF Connect only.
// Must be 0 when the web client is parsing CSV.
#define ECHO_ENABLED    0

// Send "VERDICT:PASS/FAIL..." over TX. Keep 0 for CSV clients.
#define VERDICT_ENABLED 0

// Print every telemetry sample to Serial (useful for verification).
#define SERIAL_LOG_SAMPLES 1

// Telemetry sample-rate ceiling. BLE notification rate is limited
// by the negotiated connection interval; 25 Hz is safe for typical
// Chrome/Windows defaults. Raise if your client requests a short
// connection interval (7.5–15 ms).
#define MAX_SAMPLE_HZ   25

// Safety cap in case a client forgets to send "off" and uses
// Continuous=true. Prevents an endless stream.
#define SAFETY_MAX_SAMPLES 100000UL

BLEServer*         pServer  = nullptr;
BLECharacteristic* pRxChar  = nullptr;
BLECharacteristic* pTxChar  = nullptr;
bool               bleConnected = false;
uint16_t           bleConnId    = 0xFFFF;
String             bleRxBuffer  = "";

unsigned long totalBytes  = 0;
unsigned long totalLines  = 0;
unsigned long totalPass   = 0;
unsigned long totalFail   = 0;
unsigned long totalSkip   = 0;

// ==========================================================
// Validation: identical copy of the motor firmware's logic.
// ==========================================================
enum Mode { MODE_NONE = 0, MODE_STEP, MODE_SINE, MODE_PID };

struct Params {
  bool  on;
  Mode  mode;
  float VCC, A, t0, offset;
  float omega, phi;
  bool  Continuous, Discrete;
  float T, N;
  double Kp, Ki, Kd;
  float des_speed;
  float omega0, omega0c;
  bool  filt, filtc;
};

static const char* modeName(Mode m) {
  switch (m) {
    case MODE_STEP: return "Step";
    case MODE_SINE: return "Sine";
    case MODE_PID:  return "PID";
    default:        return "NONE";
  }
}

bool jsonBool(JsonVariantConst v, bool def) {
  if (v.isNull())     return def;
  if (v.is<bool>())   return v.as<bool>();
  if (v.is<float>())  return v.as<float>() != 0.0f;
  return def;
}

// Returns nullptr if OK, else a human-readable rejection reason.
// MUST match the motor firmware's validateParams() exactly.
const char* validateParams(const Params& p, Mode m) {
  auto inF = [](float v, float lo, float hi) {
    return isfinite(v) && v >= lo && v <= hi;
  };
  auto inD = [](double v, double lo, double hi) {
    return isfinite(v) && v >= lo && v <= hi;
  };

  if (!inF(p.VCC,      4.0f,    30.0f))    return "VCC out of range [4,30] V";
  if (!inF(p.A,       -30.0f,   30.0f))    return "A out of range [-30,30] V";
  if (!inF(p.offset,  -30.0f,   30.0f))    return "offset out of range [-30,30] V";
  if (!inF(p.omega,  -1000.0f, 1000.0f))   return "omega out of range [-1000,1000] rad/s";
  if (!inF(p.phi,    -10000.0f,10000.0f))  return "phi out of range";
  if (!inF(p.t0,       0.0f,  3600.0f))    return "t0 out of range [0,3600] s";
  if (!inF(p.N,        0.0f, 10000.0f))    return "N out of range [0,10000]";
  if (!inD(p.Kp,      -1e5,     1e5))      return "Kp out of range";
  if (!inD(p.Ki,      -1e5,     1e5))      return "Ki out of range";
  if (!inD(p.Kd,      -1e5,     1e5))      return "Kd out of range";
  if (!inF(p.des_speed, -1000.0f, 1000.0f))return "des_speed out of range [-1000,1000] rad/s";

  // omega0 / omega0c are low-pass cutoffs, only consumed in the PID
  // branch of controlTask(). Step doesn't use them -> skip the check.
  if (m != MODE_STEP) {
    if (!inF(p.omega0,   0.1f,  5000.0f))  return "omega0 out of range [0.1,5000] Hz";
    if (!inF(p.omega0c,  0.1f,  5000.0f))  return "omega0c out of range [0.1,5000] Hz";
  }

  if (p.Discrete && (m == MODE_SINE || m == MODE_PID)) {
    if (!inF(p.T, 0.005f, 1.0f))
      return "Discrete T out of range [0.005,1.0] s";
  }

  if (m == MODE_SINE) {
    if (fabsf(p.offset) + fabsf(p.A) > p.VCC)
      return "|A| + |offset| exceeds VCC (would clip at 100% duty)";
  }
  if (m == MODE_STEP) {
    if (fabsf(p.offset) > p.VCC || fabsf(p.A + p.offset) > p.VCC)
      return "step target exceeds VCC (would clip at 100% duty)";
  }
  if (m == MODE_PID && fabsf(p.des_speed) > 500.0f)
    return "des_speed implausibly high (>500 rad/s)";

  return nullptr;
}

// ==========================================================
// TX helper
// ==========================================================
void sendTx(const String& s) {
  if (!pTxChar || !bleConnected) return;
  const size_t maxChunk = 180;
  size_t off = 0;
  size_t len = s.length();
  while (off < len) {
    size_t n = (len - off < maxChunk) ? (len - off) : maxChunk;
    pTxChar->setValue((uint8_t*)(s.c_str() + off), n);
    pTxChar->notify();
    off += n;
  }
}

// ==========================================================
// Telemetry emulator
// ==========================================================
struct StreamState {
  bool      active;
  Mode      mode;
  Params    p;
  uint32_t  startMs;
  uint32_t  nextMs;
  uint32_t  samples;
  uint32_t  periodMs;
  float     lagState;   // first-order lag state for Step/PID
} stream;

void stopStream() {
  if (stream.active) {
    stream.active = false;
    Serial.printf("  STREAM stopped after %lu samples\n",
                  (unsigned long)stream.samples);
  }
}

void startStream(const Params& p, Mode m) {
  stream.active   = true;
  stream.mode     = m;
  stream.p        = p;
  stream.startMs  = millis();
  stream.nextMs   = stream.startMs;
  stream.samples  = 0;
  stream.lagState = (m == MODE_STEP) ? p.offset : 0.0f;

  // Requested sample period: discrete T if provided, else 40 ms.
  float T = (p.Discrete && p.T >= 0.005f) ? p.T : 0.04f;
  uint32_t period = (uint32_t)(T * 1000.0f + 0.5f);
  uint32_t minPeriod = 1000UL / MAX_SAMPLE_HZ;
  bool capped = false;
  if (period < minPeriod) { period = minPeriod; capped = true; }

  stream.periodMs = period;

  Serial.printf("  STREAM started mode=%s period=%lu ms%s%s\n",
                modeName(m), (unsigned long)stream.periodMs,
                p.Continuous ? " continuous" : " finite",
                capped ? " (rate capped for BLE)" : "");
}

void tickStream(uint32_t now) {
  if (!stream.active)   return;
  if (!bleConnected)    return;
  if ((int32_t)(now - stream.nextMs) < 0) return;

  // Advance schedule without drift; resync if we fell behind.
  stream.nextMs += stream.periodMs;
  if ((int32_t)(now - stream.nextMs) > (int32_t)(5 * stream.periodMs)) {
    stream.nextMs = now + stream.periodMs;
  }

  const Params& p = stream.p;
  const float dt  = stream.periodMs / 1000.0f;
  const float t   = (now - stream.startMs) / 1000.0f;

  float refV = 0.0f, meas = 0.0f, out = 0.0f;

  switch (stream.mode) {
    case MODE_STEP: {
      float target = (t >= p.t0) ? (p.A + p.offset) : p.offset;
      const float tau = 0.20f;
      stream.lagState += (target - stream.lagState) * (dt / (tau + dt));
      refV = target;
      meas = stream.lagState;
      out  = refV;
      break;
    }
    case MODE_SINE: {
      refV = p.offset + p.A * sinf(p.omega * t + p.phi);
      meas = p.offset + 0.90f * p.A * sinf(p.omega * t + p.phi - 0.15f);
      out  = refV;
      break;
    }
    case MODE_PID: {
      const float tau = 0.30f;
      stream.lagState += (p.des_speed - stream.lagState) * (dt / (tau + dt));
      refV = p.des_speed;
      meas = stream.lagState;
      out  = (float)(p.Kp * ((double)refV - (double)meas));
      break;
    }
    default: {
      refV = 0.0f; meas = 0.0f; out = 0.0f;
      break;
    }
  }

  // >>> Telemetry line format – change here if your motor differs <<<
  char buf[96];
  snprintf(buf, sizeof(buf), "%.3f,%.3f,%.3f,%.3f\n",
           t, refV, meas, out);
  sendTx(String(buf));

  stream.samples++;

#if SERIAL_LOG_SAMPLES
  Serial.printf("[TX %-4s t=%7.3f] %s", modeName(stream.mode), t, buf);
#endif

  bool stopAfterN = (!p.Continuous && p.N > 0.5f &&
                     stream.samples >= (uint32_t)p.N);
  bool safetyStop = (stream.samples >= SAFETY_MAX_SAMPLES);
  if (stopAfterN || safetyStop) {
    if (safetyStop) Serial.println("  (safety sample cap reached)");
    stopStream();
  }
}

// ==========================================================
// Server callbacks
// ==========================================================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* srv, esp_ble_gatts_cb_param_t* param) override {
    if (param) bleConnId = param->connect.conn_id;
    bleConnected = true;
    bleRxBuffer  = "";
    Serial.println();
    Serial.println("============================================");
    Serial.println("  BLE CLIENT CONNECTED");
    Serial.printf ("  conn_id = %u\n", (unsigned)bleConnId);
    delay(100);
    Serial.printf ("  MTU     = %u\n", BLEDevice::getMTU());
    Serial.println("============================================");
    sendTx("CONNECTED\n");
  }
  void onDisconnect(BLEServer* srv) override {
    bleConnected = false;
    bleConnId    = 0xFFFF;
    bleRxBuffer  = "";
    stopStream();   // require a fresh "on" after reconnect
    Serial.println();
    Serial.println("=== BLE CLIENT DISCONNECTED – re-advertising ===");
    BLEDevice::startAdvertising();
  }
};

// ==========================================================
// RX callbacks + per-line validation
// ==========================================================
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* ch) override {
    String value = ch->getValue();
    if (value.isEmpty()) return;

    totalBytes += value.length();

    Serial.printf("[RX %u B] ", (unsigned)value.length());
    for (size_t i = 0; i < value.length(); i++)
      Serial.printf("%02X ", (uint8_t)value[i]);
    Serial.println();

    Serial.print("[ASCII] ");
    for (size_t i = 0; i < value.length(); i++) {
      char c = value[i];
      if      (c == '\r') Serial.print("\\r");
      else if (c == '\n') Serial.print("\\n");
      else if (c >= 32 && c < 127) Serial.print(c);
      else Serial.printf("<%02X>", (uint8_t)c);
    }
    Serial.println();

    for (size_t i = 0; i < value.length(); i++) {
      char c = value[i];
      if (c == '\n' || c == '\r') {
        if (bleRxBuffer.length() > 0) {
          handleLine(bleRxBuffer);
          bleRxBuffer = "";
        }
      } else {
        bleRxBuffer += c;
        if (bleRxBuffer.length() > 1024) {
          Serial.println("!! RX buffer overflow – clearing");
          bleRxBuffer = "";
        }
      }
    }
  }

  // -------------------------------------------------------
  // Same extraction + validation as motor's parseCommand(),
  // but instead of driving hardware we start/stop a stream.
  // -------------------------------------------------------
  String handleCommand(JsonDocument& doc) {
    const char* interruptor = doc["interruptor"];
    if (interruptor == nullptr) {
      totalSkip++;
      Serial.println("  VALIDATION: SKIP (no 'interruptor' field)");
      return "SKIP_NO_INTERRUPTOR";
    }

    if (strcmp(interruptor, "off") == 0) {
      totalPass++;
      stopStream();
      Serial.println("  VALIDATION: PASS (interruptor=off) -> stop");
      return "PASS";
    }
    if (strcmp(interruptor, "on") != 0) {
      totalFail++;
      Serial.printf("  VALIDATION: FAIL (unknown interruptor '%s')\n",
                    interruptor);
      return String("FAIL:unknown interruptor ") + interruptor;
    }

    // Same field extraction as motor firmware parseCommand()
    Params np = {};
    np.on   = true;
    np.mode = MODE_NONE;

    const char* typeChar = doc["Type"];
    if (typeChar != nullptr) {
      if      (strcmp(typeChar, "Step") == 0) np.mode = MODE_STEP;
      else if (strcmp(typeChar, "Sine") == 0) np.mode = MODE_SINE;
      else if (strcmp(typeChar, "PID")  == 0) np.mode = MODE_PID;
    }

    np.VCC        = doc["VCC"]        | 0.0f;
    np.A          = doc["A"]          | 0.0f;
    np.t0         = doc["t0"]         | 0.0f;
    np.offset     = doc["offset"]     | 0.0f;
    np.omega      = doc["omega"]      | 0.0f;
    np.phi        = doc["phi"]        | 0.0f;
    np.Continuous = jsonBool(doc["Continuous"], true);
    np.Discrete   = jsonBool(doc["Discrete"],   false);
    np.T          = doc["T"]          | 0.0f;
    np.N          = doc["N"]          | 0.0f;
    np.Kp         = doc["Kp"]         | 0.0;
    np.Ki         = doc["Ki"]         | 0.0;
    np.Kd         = doc["Kd"]         | 0.0;
    np.des_speed  = doc["des_speed"]  | 0.0f;
    np.omega0     = doc["omega0"]     | 0.0f;
    np.omega0c    = doc["omega0c"]    | 0.0f;
    np.filt       = jsonBool(doc["filt"],  false);
    np.filtc      = jsonBool(doc["filtc"], false);

    Serial.printf("  Parsed: mode=%s VCC=%.2f A=%.2f offset=%.2f "
                  "omega=%.2f des_speed=%.2f T=%.3f Discrete=%d\n",
                  modeName(np.mode), np.VCC, np.A, np.offset,
                  np.omega, np.des_speed, np.T, (int)np.Discrete);

    const char* reason = validateParams(np, np.mode);
    if (reason) {
      totalFail++;
      Serial.printf("  VALIDATION: FAIL (%s)\n", reason);
      return String("FAIL:") + reason;
    }

    totalPass++;
    Serial.println("  VALIDATION: PASS -> start stream");
    startStream(np, np.mode);
    return "PASS";
  }

  void handleLine(const String& line) {
    totalLines++;
    Serial.printf("[LINE #%lu  %u chars] %s\n",
                  totalLines, (unsigned)line.length(), line.c_str());

    String verdict = "PARSE_ERROR";
    StaticJsonDocument<2048> doc;
    DeserializationError err = deserializeJson(doc, line);

    if (err) {
      Serial.printf("  JSON parse error: %s\n", err.c_str());
      verdict = String("PARSE_ERROR:") + err.c_str();
    } else {
      Serial.println("  JSON OK – fields:");
      for (JsonPair kv : doc.as<JsonObject>()) {
        Serial.printf("    %-12s = %s\n",
                      kv.key().c_str(),
                      kv.value().as<String>().c_str());
      }
      verdict = handleCommand(doc);
    }
    Serial.println();

#if ECHO_ENABLED
    sendTx("ECHO:" + line + "\n");
#endif
#if VERDICT_ENABLED
    sendTx("VERDICT:" + verdict + "\n");
#endif
  }
};

// ==========================================================
// Setup
// ==========================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("============================================");
  Serial.println("  BLE Motor Emulator V2.2 – ESP32-MotorBLE");
  Serial.println("  Serial @ 115200, NUS UUIDs, MTU 247");
  Serial.printf ("  Echo on TX    : %s\n", ECHO_ENABLED    ? "ON" : "OFF");
  Serial.printf ("  Verdict on TX : %s\n", VERDICT_ENABLED ? "ON" : "OFF");
  Serial.printf ("  Max sample Hz : %d\n", MAX_SAMPLE_HZ);
  Serial.println("  Telemetry CSV : t,ref,meas,out");
  Serial.println("============================================");

  BLEDevice::init("ESP32-MotorBLE");
  BLEDevice::setMTU(247);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(BLE_SERVICE_UUID);

  pRxChar = pService->createCharacteristic(
    BLE_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxChar->setCallbacks(new RxCallbacks());

  pTxChar = pService->createCharacteristic(
    BLE_TX_UUID,
    BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(BLE_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);

  BLEDevice::startAdvertising();
  Serial.println("Advertising as ESP32-MotorBLE – waiting for client…");
}

// ==========================================================
// Loop
// ==========================================================
void loop() {
  const uint32_t now = millis();
  tickStream(now);

  static uint32_t lastBeat = 0;
  if (now - lastBeat > 5000) {
    lastBeat = now;
    Serial.printf("[status] conn=%d stream=%d samples=%lu bytes=%lu "
                  "lines=%lu pass=%lu fail=%lu skip=%lu buf=%u\n",
                  (int)bleConnected, (int)stream.active,
                  (unsigned long)stream.samples,
                  totalBytes, totalLines, totalPass, totalFail, totalSkip,
                  (unsigned)bleRxBuffer.length());
  }

  delay(1);   // short so tickStream() can service the sample period
}