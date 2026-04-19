/*
 * M5StickC Plus 1.1 Thin Client
 *
 * HARDWARE:
 *   - 4x Modulino Vibro motors @ I2C addresses 0x38..0x3B on Wire1 (SDA=G0, SCL=G26)
 *   - 4x HC-SR04 ultrasonic (all TRIG tied together, ECHO paired 2-per-pin)
 *       TRIG  -> G25   (G36 is INPUT-ONLY, cannot be used as TRIG — rewire to G25)
 *       ECHOA -> G32   (sensors 1 & 2, closest of the pair wins)
 *       ECHOB -> G33   (sensors 3 & 4)
 *   - Internal MPU6886 IMU (for fall detection, runs on-ESP)
 *   - Internal PDM mic (shares G0 with I2C -> mic mode pauses I2C/ultrasonic)
 *
 * SERIAL PROTOCOL (500000 baud, line-based text + optional binary audio):
 *
 *   Outgoing (ESP -> Rubik Pi):
 *     R                              ready banner
 *     D,<echoA_cm>,<echoB_cm>        ultrasonic pair distances (-1 = no echo)
 *     I,<ax>,<ay>,<az>,<gx>,<gy>,<gz>  IMU @ ~20Hz (g, dps)
 *     F                              fall confirmed (edge detected)
 *     B,<1|0>                        button A state changed
 *     OK <what>                      command acknowledged
 *     ERR <what>                     command rejected
 *     AUDIO_CHUNK <N>\n<N bytes>\n   binary audio packet (16kHz 16-bit PCM LE)
 *     AUDIO_END                      audio stream stopped
 *
 *   Incoming (Rubik Pi -> ESP):
 *     M,<i>,<power>,<ms>             pulse motor i (0..3), power 0..50, ms duration
 *     MA,<power>,<ms>                pulse all 4 motors
 *     STOP                           stop all motors immediately
 *     AUDIO_ON                       start audio capture (pauses I2C/ultra)
 *     AUDIO_OFF                      stop audio, resume normal telemetry
 *     STATUS                         request OK banner
 *     PING,<pattern>                 (room for LLM-directed haptic patterns later)
 */

#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <math.h>

// ---------- Pin config ----------
static const int PIN_TRIG   = 25;   // rewired from G36 (G36 is input-only)
static const int PIN_ECHO_A = 32;
static const int PIN_ECHO_B = 33;
static const int PIN_I2C_SDA = 0;
static const int PIN_I2C_SCL = 26;

// ---------- Modulino Vibro ----------
static const uint8_t MOTOR_ADDRS[4] = { 0x38, 0x39, 0x3A, 0x3B };

// ---------- Fall detection ----------
static const float FREE_FALL_THRESHOLD = 0.4f;
static const float IMPACT_THRESHOLD    = 2.5f;
static const uint32_t MAX_FALL_WINDOW_MS = 500;
static bool     isFalling = false;
static uint32_t freeFallTime = 0;

// ---------- Audio ----------
static bool audioMode = false;
static const int AUDIO_SAMPLE_RATE = 16000;
static const int AUDIO_CHUNK_SAMPLES = 512;
static int16_t audioBuf[AUDIO_CHUNK_SAMPLES];

// ---------- Timing ----------
static uint32_t lastIMUms = 0;
static uint32_t lastUltraMs = 0;
static bool lastBtnA = false;

// ---------- Modulino I2C helpers (direct, bypasses Arduino_Modulino) ----------
static void vibroOn(uint8_t addr, uint32_t len_ms, int32_t power) {
    uint8_t buf[12];
    uint32_t freq = 1000;
    memcpy(&buf[0], &freq, 4);
    memcpy(&buf[4], &len_ms, 4);
    memcpy(&buf[8], &power, 4);
    Wire1.beginTransmission(addr);
    Wire1.write(buf, 12);
    Wire1.endTransmission();
}

static void vibroOff(uint8_t addr) {
    uint8_t buf[8] = { 0 };
    Wire1.beginTransmission(addr);
    Wire1.write(buf, 8);
    Wire1.endTransmission();
}

static void allMotorsOff() {
    for (int i = 0; i < 4; i++) vibroOff(MOTOR_ADDRS[i]);
}

// ---------- Ultrasonic ----------
static long pingEcho(int echoPin) {
    long dur = pulseIn(echoPin, HIGH, 30000UL);  // 30ms => ~5m range
    if (dur == 0) return -1;
    return (long)(dur * 0.0343f / 2.0f);         // cm
}

static void pingAllAndReport() {
    // Fire TRIG once, then read both echo pins sequentially.
    // Pair A = closest of sensors 1&2, Pair B = closest of sensors 3&4.
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(4);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);

    portDISABLE_INTERRUPTS();
    long a = pingEcho(PIN_ECHO_A);
    portENABLE_INTERRUPTS();
    // small gap to let sensors settle
    delayMicroseconds(200);

    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    portDISABLE_INTERRUPTS();
    long b = pingEcho(PIN_ECHO_B);
    portENABLE_INTERRUPTS();

    Serial.printf("D,%ld,%ld\n", a, b);
}

// ---------- Fall detection ----------
static void updateFall(float ax, float ay, float az) {
    float vectorSum = sqrtf(ax*ax + ay*ay + az*az);
    uint32_t now = millis();

    if (vectorSum < FREE_FALL_THRESHOLD && !isFalling) {
        isFalling = true;
        freeFallTime = now;
    }
    if (isFalling) {
        if (now - freeFallTime > MAX_FALL_WINDOW_MS) {
            isFalling = false;
        } else if (vectorSum > IMPACT_THRESHOLD) {
            Serial.println("F");
            M5.Display.fillScreen(TFT_RED);
            M5.Display.setCursor(10, 40);
            M5.Display.setTextColor(TFT_WHITE, TFT_RED);
            M5.Display.println("FALL!");
            if (!audioMode) {
                for (int i = 0; i < 4; i++) vibroOn(MOTOR_ADDRS[i], 500, 50);
            }
            isFalling = false;
        }
    }
}

// ---------- Audio mode ----------
static void startAudioMode() {
    if (audioMode) return;
    allMotorsOff();
    // Mic takes over G0, I2C on Wire1 becomes unusable until we restore it.
    M5.Mic.begin();
    audioMode = true;
    Serial.println("OK audio_on");
}

static void stopAudioMode() {
    if (!audioMode) return;
    M5.Mic.end();
    audioMode = false;
    // Restore Wire1 on our pins.
    Wire1.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire1.setClock(100000);
    Serial.println("AUDIO_END");
}

static void streamAudioChunk() {
    if (!M5.Mic.record(audioBuf, AUDIO_CHUNK_SAMPLES, AUDIO_SAMPLE_RATE)) return;
    // wait for buffer to fill
    while (M5.Mic.isRecording()) { delay(1); }
    size_t bytes = AUDIO_CHUNK_SAMPLES * sizeof(int16_t);
    Serial.printf("AUDIO_CHUNK %u\n", (unsigned)bytes);
    Serial.write((const uint8_t*)audioBuf, bytes);
    Serial.write('\n');
}

// ---------- Serial command parser ----------
static void handleCommand(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.startsWith("M,")) {
        int c1 = line.indexOf(',', 2);
        int c2 = line.indexOf(',', c1 + 1);
        if (c1 < 0 || c2 < 0) { Serial.println("ERR bad_motor"); return; }
        int i  = line.substring(2, c1).toInt();
        int p  = line.substring(c1 + 1, c2).toInt();
        int ms = line.substring(c2 + 1).toInt();
        if (i < 0 || i > 3) { Serial.println("ERR bad_motor_idx"); return; }
        if (audioMode) { Serial.println("ERR audio_mode"); return; }
        if (ms == 0) vibroOff(MOTOR_ADDRS[i]);
        else         vibroOn(MOTOR_ADDRS[i], (uint32_t)ms, (int32_t)p);
        Serial.println("OK motor");
    }
    else if (line.startsWith("MA,")) {
        int c1 = line.indexOf(',', 3);
        if (c1 < 0) { Serial.println("ERR bad_motor_all"); return; }
        int p  = line.substring(3, c1).toInt();
        int ms = line.substring(c1 + 1).toInt();
        if (audioMode) { Serial.println("ERR audio_mode"); return; }
        for (int i = 0; i < 4; i++) vibroOn(MOTOR_ADDRS[i], (uint32_t)ms, (int32_t)p);
        Serial.println("OK motor_all");
    }
    else if (line == "STOP") {
        if (!audioMode) allMotorsOff();
        Serial.println("OK stop");
    }
    else if (line == "AUDIO_ON")  { startAudioMode(); }
    else if (line == "AUDIO_OFF") { stopAudioMode(); }
    else if (line == "STATUS")    { Serial.println("OK ready"); }
    else {
        Serial.print("ERR unknown:");
        Serial.println(line);
    }
}

static void pollSerial() {
    static String buf;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') { handleCommand(buf); buf = ""; }
        else if (c != '\r') { buf += c; if (buf.length() > 128) buf = ""; }
    }
}

// ---------- Setup / loop ----------
void setup() {
    auto cfg = M5.config();
    cfg.internal_imu = true;
    cfg.internal_mic = true;
    M5.begin(cfg);
    Serial.begin(500000);
    delay(200);

    Wire1.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire1.setClock(100000);

    pinMode(PIN_TRIG, OUTPUT);
    digitalWrite(PIN_TRIG, LOW);
    pinMode(PIN_ECHO_A, INPUT);
    pinMode(PIN_ECHO_B, INPUT);

    M5.Display.setRotation(3);
    M5.Display.setTextSize(2);
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.println("Ready");

    allMotorsOff();
    Serial.println("R");
}

void loop() {
    M5.update();
    pollSerial();

    uint32_t now = millis();

    // IMU + fall detection (always on, even during audio mode)
    float ax, ay, az, gx, gy, gz;
    if (M5.Imu.getAccel(&ax, &ay, &az) && M5.Imu.getGyro(&gx, &gy, &gz)) {
        updateFall(ax, ay, az);
        if (now - lastIMUms >= 50) {  // 20 Hz
            lastIMUms = now;
            Serial.printf("I,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                          ax, ay, az, gx, gy, gz);
        }
    }

    // Button edge detection
    bool btnA = M5.BtnA.isPressed();
    if (btnA != lastBtnA) {
        lastBtnA = btnA;
        Serial.printf("B,%d\n", btnA ? 1 : 0);
        // Button A toggles audio capture locally (Rubik can also drive it via AUDIO_ON/OFF)
        if (btnA) startAudioMode();
        else      stopAudioMode();
    }

    if (audioMode) {
        streamAudioChunk();
        return;  // skip ultrasonic / telemetry while streaming audio
    }

    // Ultrasonic @ 5 Hz
    if (now - lastUltraMs >= 200) {
        lastUltraMs = now;
        pingAllAndReport();
    }
}
