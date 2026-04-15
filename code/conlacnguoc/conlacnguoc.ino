// ============================================================================
// CON LẮC NGƯỢC v2 — ESP32 Two-Wheeled Inverted Pendulum
// ============================================================================
// Architecture:
//   Core 1 — Real-time PID control loop @ 100Hz (highest priority)
//   Core 0 — AsyncWebServer + WebSocket broadcast + WiFi stack
//
// Safety:
//   ARMING_ZONE  1.5° — PID engages only when held near-vertical
//   HARD KILL   ±45°  — Immediate PWM=0, H-bridge off, integrals reset
//   Hysteresis state machine prevents arm/disarm chatter
//   I2C fault        → Motor shutdown + bus recovery
//   Frozen sensor    → Motor shutdown + bus recovery
// ============================================================================

#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <LittleFS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

// ============================================================================
// GLOBAL STATE
// ============================================================================

Preferences preferences;
volatile bool isCalibrating = false;

// --- WIFI AP CONFIG ---
const char *ssid     = "ConLacNguoc_ESP32";
const char *password = "12345678";

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// --- PIN DEFINITIONS ---
#define SDA_PIN 21
#define SCL_PIN 22
const int MPU_ADDR = 0x68;

#define ENCODER_A 18
#define ENCODER_B 19
volatile long encoderCount = 0;
long lastEncoderCount = 0;
float wheelSpeedPPS = 0;

#define PWM_PIN 25
#define IN1_PIN 26
#define IN2_PIN 27

// --- ANGLE LIMITS (degrees) ---
// Hysteresis state machine thresholds:
//   ARMING_ZONE_DEG  — must be within this to ARM the PID (IDLE → ACTIVE)
//   HARD_KILL_DEG    — exceeding this DISARMs the PID (ACTIVE → IDLE)
// The gap between 1.5° and 45° is the hysteresis band — once armed,
// the robot stays active through all normal balancing oscillations.
#define ARMING_ZONE_DEG  1.5f   // Tight zone for clean vertical hand-start
#define HARD_KILL_DEG   45.0f   // Absolute physical limit — immediate shutdown

// --- SENSOR & CONTROL VARIABLES ---
volatile float currentAngle = 0;
float angleOffset = 0.36;
volatile bool i2cError = false;

// Cascade PID tuning parameters (protected by pidMux)
volatile float Kp_vel = 0.500;
volatile float Ki_vel = 0.010;
volatile float Kd_vel = 0.0;

volatile float Kp_ang = 45.0;
volatile float Ki_ang = 0.0;
volatile float Kd_ang = 1.8;

portMUX_TYPE pidMux = portMUX_INITIALIZER_UNLOCKED;

float vel_PID_P = 0, vel_PID_I = 0, vel_PID_D = 0, target_angle = 0;
float ang_PID_P = 0, ang_PID_I = 0, ang_PID_D = 0, PWM_Value = 0;
float currentAppliedPWM = 0.0f; // Slew rate state — actual PWM being sent
const int DEADBAND_PWM = 30; // Static friction compensation

// --- MOTOR PROTECTION (TB6612FNG @ 11V) ---
#define MAX_SAFE_PWM             150   // Hard clamp: keeps TB6612FNG within 1.2A continuous
#define MAX_PWM_CHANGE_PER_CYCLE  15   // Slew rate: max PWM delta per 10ms cycle (1500/s)

// ============================================================================
// ENCODER ISR — Minimal, IRAM-resident
// ============================================================================
void IRAM_ATTR encoderISR() {
  if (digitalRead(ENCODER_A) == digitalRead(ENCODER_B))
    encoderCount++;
  else
    encoderCount--;
}

// ============================================================================
// I2C BUS RECOVERY — Hard reset via 9 clock pulses + STOP condition
// ============================================================================
void clearI2CBus(int sda, int scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(10);

  pinMode(scl, OUTPUT);
  pinMode(sda, OUTPUT);

  digitalWrite(sda, HIGH);
  digitalWrite(scl, HIGH);
  delayMicroseconds(5);

  // 9 clock pulses to release SDA if MPU6050 holds it low
  for (int i = 0; i < 9; i++) {
    digitalWrite(scl, LOW);
    delayMicroseconds(5);
    digitalWrite(scl, HIGH);
    delayMicroseconds(5);
  }

  // STOP condition: SCL high, then SDA low→high
  digitalWrite(scl, LOW);
  delayMicroseconds(5);
  digitalWrite(sda, LOW);
  delayMicroseconds(5);
  digitalWrite(scl, HIGH);
  delayMicroseconds(5);
  digitalWrite(sda, HIGH);
  delayMicroseconds(5);

  pinMode(sda, INPUT);
  pinMode(scl, INPUT);
}

// ============================================================================
// MOTOR EMERGENCY STOP — Cuts all outputs, resets integrators
// ============================================================================
static inline void emergencyMotorStop() {
  analogWrite(PWM_PIN, 0);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  vel_PID_I = 0;
  ang_PID_I = 0;
  currentAppliedPWM = 0.0f; // Reset slew state — ramp from zero on recovery
}

// ============================================================================
// MPU6050 RECOVERY — Full re-initialization after silent brownout/reset
// Clears I2C bus, restarts Wire peripheral, and force-wakes the sensor.
// Called from: I2C fault, frozen sensor, bad data, and NaN detection paths.
// ============================================================================
static bool recoverMPU6050() {
  Serial.println("[IMU] >>> MPU6050 recovery initiated <<<");

  // Step 1: Release stuck I2C slave via 9-clock-pulse + STOP protocol
  clearI2CBus(SDA_PIN, SCL_PIN);

  // Step 2: Full Wire peripheral restart with known-good config
  Wire.end();
  delay(5);  // Allow bus capacitance to discharge fully
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);  // 400kHz Fast Mode — must match setup()
  Wire.setTimeOut(10);    // 10ms timeout — matches setup()

  // Step 3: Force-wake MPU6050 from sleep mode
  // After a brownout, PWR_MGMT_1 (reg 0x6B) resets to 0x40 (SLEEP=1).
  // Writing 0x00 clears the SLEEP bit. See MPU-6000 Register Map §4.28.
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  uint8_t err = Wire.endTransmission(true);

  if (err != 0) {
    Serial.printf("[IMU] Recovery FAILED — I2C error %d\n", err);
    return false;
  }

  delay(3);  // MPU6050 needs ~3ms to exit sleep mode (datasheet §6.2)

  Serial.println("[IMU] Recovery OK — MPU6050 re-initialized");
  return true;
}

// ============================================================================
// WEBSOCKET EVENT HANDLER
// Protocol:
//   Client → Server:  "PID:Kpv,Kiv,Kdv,Kpa,Kia,Kda"   (PID update)
//   Client → Server:  "CAL"                              (trigger calibration)
//   Server → Client:  "D:angle,pwm,speed,status"         (telemetry @ 10Hz)
//   Server → Client:  "CAL_START" / "CAL_DONE"           (calibration status)
// ============================================================================
void onWsEvent(AsyncWebSocket *wsServer, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {

  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] Client #%u connected from %s\n",
                  client->id(), client->remoteIP().toString().c_str());

    // ---- SYNC current PID state TO newly connected client ----
    // Prevents the UI from displaying stale HTML defaults (zeroes)
    // and accidentally overwriting tuned RAM values on first slider event.
    // Uses printfAll so ALL clients stay in sync if multiple tabs are open.
    char syncBuf[96];
    portENTER_CRITICAL(&pidMux);
    float spv = Kp_vel, siv = Ki_vel, sdv = Kd_vel;
    float spa = Kp_ang, sia = Ki_ang, sda = Kd_ang;
    portEXIT_CRITICAL(&pidMux);
    snprintf(syncBuf, sizeof(syncBuf),
             "SYNC_PID:%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
             spv, siv, sdv, spa, sia, sda);
    client->text(syncBuf);  // Send only to THIS client, not broadcast

  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] Client #%u disconnected\n", client->id());

  } else if (type == WS_EVT_ERROR) {
    Serial.printf("[WS] Error client #%u: %u\n", client->id(), *((uint16_t *)arg));

  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;

    // Only process complete, single-frame text messages
    if (info->final && info->index == 0 && info->len == len
        && info->opcode == WS_TEXT) {
      data[len] = 0; // Null-terminate for string operations
      char *msg = (char *)data;

      // ---- PID PARAMETER UPDATE (RAM ONLY — no NVS write) ----
      // Hot path: fires on every slider input event (~50ms debounce).
      // Writing to NVS here would degrade flash and risk WDT panic.
      if (strncmp(msg, "PID:", 4) == 0) {
        float pv, iv, dv, pa, ia, da;
        if (sscanf(msg + 4, "%f,%f,%f,%f,%f,%f", &pv, &iv, &dv, &pa, &ia, &da) == 6) {
          portENTER_CRITICAL(&pidMux);
          Kp_vel = pv;  Ki_vel = iv;  Kd_vel = dv;
          Kp_ang = pa;  Ki_ang = ia;  Kd_ang = da;
          portEXIT_CRITICAL(&pidMux);

          Serial.printf("[PID] RAM updated: Vel(%.4f,%.4f,%.4f) Ang(%.4f,%.4f,%.4f)\n",
                        pv, iv, dv, pa, ia, da);
        }
      }

      // ---- SAVE PID TO NVS (explicit user action — cold path) ----
      // Triggered by dedicated "Save" button on Web UI.
      // Reads current RAM values and persists them to flash.
      else if (strncmp(msg, "SAVE", 4) == 0) {
        portENTER_CRITICAL(&pidMux);
        float sv_pv = Kp_vel, sv_iv = Ki_vel, sv_dv = Kd_vel;
        float sv_pa = Kp_ang, sv_ia = Ki_ang, sv_da = Kd_ang;
        portEXIT_CRITICAL(&pidMux);

        preferences.begin("pendulum", false);
        preferences.putFloat("Kp_vel", sv_pv);
        preferences.putFloat("Ki_vel", sv_iv);
        preferences.putFloat("Kd_vel", sv_dv);
        preferences.putFloat("Kp_ang", sv_pa);
        preferences.putFloat("Ki_ang", sv_ia);
        preferences.putFloat("Kd_ang", sv_da);
        preferences.end();

        Serial.printf("[NVS] PID Saved: Vel(%.4f,%.4f,%.4f) Ang(%.4f,%.4f,%.4f)\n",
                      sv_pv, sv_iv, sv_dv, sv_pa, sv_ia, sv_da);
        wsServer->textAll("NVS_SAVED");
      }

      // ---- CALIBRATION TRIGGER (button press on Web UI) ----
      else if (strncmp(msg, "CAL", 3) == 0) {
        if (!isCalibrating) {
          xTaskCreatePinnedToCore(
            [](void *pvParameters) {
              isCalibrating = true;
              ws.textAll("CAL_START");
              Serial.println("[CAL] Calibration started — hold robot still...");

              vTaskDelay(pdMS_TO_TICKS(500)); // Let user release hands

              // Sample 200 readings over ~2 seconds for accurate zero-line
              float sumAngle = 0.0;
              for (int i = 0; i < 200; i++) {
                sumAngle += (currentAngle + angleOffset);
                vTaskDelay(pdMS_TO_TICKS(10));
              }

              angleOffset = sumAngle / 200.0;

              // Persist to NVS so it survives power cycles
              preferences.begin("pendulum", false);
              preferences.putFloat("offset", angleOffset);
              preferences.end();

              Serial.printf("[CAL] New offset: %.2f° — saved to NVS\n", angleOffset);

              vel_PID_I = 0; // Reset integrators to prevent lurch
              ang_PID_I = 0;
              isCalibrating = false;

              ws.textAll("CAL_DONE");
              vTaskDelete(NULL);
            },
            "calib_task", 3072, NULL, 2, NULL,
            0 // Run on Core 0 — never interrupt PID on Core 1
          );
        }
      }
    }
  }
}

// ============================================================================
// WEBSOCKET BROADCAST TASK — Streams telemetry to all clients @ 10Hz
// Runs on Core 0, priority 1 (below WiFi stack priority 2-3)
// ============================================================================
void wsBroadcastTask(void *pvParameters) {
  for (;;) {
    if (ws.count() > 0) {
      char buf[80];
      snprintf(buf, sizeof(buf), "D:%.2f,%.2f,%.0f,%s",
               currentAngle, PWM_Value, wheelSpeedPPS,
               i2cError ? "ERR" : "OK");
      ws.textAll(buf);
    }
    vTaskDelay(pdMS_TO_TICKS(100)); // 10 Hz broadcast rate
  }
}

// ============================================================================
// REAL-TIME CONTROL LOOP — Multi-Rate Cascade PID on Core 1
//   Inner (Angle)    : 100Hz (10ms) — fast response to tilt
//   Outer (Velocity) :  20Hz (50ms) — slow dynamics speed regulation
//
// State Machine:
//   IDLE   → ACTIVE : |angle| < ARMING_ZONE_DEG  (hand-start near vertical)
//   ACTIVE → IDLE   : |angle| > HARD_KILL_DEG    (fell over — kill motors)
//   Hysteresis band (1.5°..45°) prevents arm/disarm chatter during balancing
// ============================================================================
void controlLoopTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(10); // Base tick = 10ms (100Hz)
  unsigned long lastTaskMicros = micros();

  // --- Multi-rate scheduling ---
  // Outer loop runs every 5th inner-loop cycle: 5 × 10ms = 50ms = 20Hz
  int outerLoopCounter = 0;
  const int OUTER_LOOP_DIVISOR = 5;
  float outer_dt = 0.0f;                 // Accumulated dt for outer loop
  unsigned long lastOuterMicros = micros();

  // --- Hysteresis State Machine ---
  // false = IDLE  (motors off, waiting for user to hold pendulum vertical)
  // true  = ACTIVE (PID running, balancing)
  // Transitions:
  //   IDLE→ACTIVE:   |angle| < ARMING_ZONE_DEG  (1.5°)
  //   ACTIVE→IDLE:   |angle| > HARD_KILL_DEG    (45°)
  static bool isBalancing = false;

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    unsigned long currentMicros = micros();
    float dt = (currentMicros - lastTaskMicros) / 1000000.0f;
    if (dt <= 0.0f) dt = 0.01f;
    lastTaskMicros = currentMicros;

    // ================================================================
    // 1. COMPUTE WHEEL VELOCITY (encoder delta / dt)
    // ================================================================
    long currentCount = encoderCount;
    wheelSpeedPPS = (currentCount - lastEncoderCount) / dt;
    lastEncoderCount = currentCount;

    static float last_wheelSpeedPPS = 0;
    float wheelAccel = (wheelSpeedPPS - last_wheelSpeedPPS) / dt;
    last_wheelSpeedPPS = wheelSpeedPPS;

    // ================================================================
    // 2. READ MPU6050 — 14 bytes (Accel + Temp + Gyro)
    // ================================================================
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);

    uint8_t bytesRead = Wire.requestFrom(MPU_ADDR, 14, true);
    if (bytesRead != 14) {
      // I2C FAULT — motor shutdown + full sensor re-initialization
      i2cError = true;
      emergencyMotorStop();
      isBalancing = false;  // Force re-arm from vertical
      recoverMPU6050();
      continue;
    }

    i2cError = false;

    int16_t AcX  = Wire.read() << 8 | Wire.read();
    int16_t AcY  = Wire.read() << 8 | Wire.read();
    int16_t AcZ  = Wire.read() << 8 | Wire.read();
    int16_t Temp = Wire.read() << 8 | Wire.read(); // Unused
    int16_t GyX  = Wire.read() << 8 | Wire.read(); // Unused
    int16_t GyY  = Wire.read() << 8 | Wire.read(); // Unused
    int16_t GyZ  = Wire.read() << 8 | Wire.read();

    // ================================================================
    // DATA SANITY CHECK — Detect silent MPU6050 brownout/reset
    //
    // After a micro-brownout, MPU6050 re-enters default sleep mode.
    // Wire.requestFrom STILL returns 14 bytes (device ACKs on I2C),
    // but all data registers read as 0x00.
    //
    // Gravity guarantees ≥1 accel axis reads ~16384 LSB (±2g range),
    // so all-zero across AcX/AcY/AcZ is PHYSICALLY IMPOSSIBLE and
    // confirms the sensor is in sleep mode or powered off.
    //
    // All-0xFFFF (-1 as int16_t) = I2C bus noise — SDA held low by
    // capacitive coupling or ringing on breadboard traces.
    // ===============================================================
    static int consecutiveBadReads = 0;

    bool allZero = (AcX == 0 && AcY == 0 && AcZ == 0);
    bool allOnes = (AcX == -1 && AcY == -1 && AcZ == -1);

    if (allZero || allOnes) {
      consecutiveBadReads++;
      if (consecutiveBadReads >= 3) {
        // 3 consecutive bad frames (30ms @ 100Hz) = confirmed fault
        Serial.printf("[IMU] SILENT RESET x%d — Raw accel: %d,%d,%d\n",
                      consecutiveBadReads, AcX, AcY, AcZ);
        emergencyMotorStop();
        isBalancing = false;  // Force re-arm from vertical
        recoverMPU6050();
        consecutiveBadReads = 0;
      }
      // Do NOT feed zeros into the complementary filter.
      // currentAngle holds its last valid value automatically.
      continue;
    }
    consecutiveBadReads = 0; // Valid data — reset fault counter

    // ================================================================
    // NaN-SAFE ANGLE COMPUTATION
    // atan2f(0,0) is implementation-defined (may return 0 or NaN).
    // Guard against degenerate inputs where both X,Y accel are near
    // zero (sensor oriented with gravity purely on Z-axis).
    // ================================================================
    float accAngle;
    float accelMagSq = (float)AcX * (float)AcX + (float)AcY * (float)AcY;

    if (accelMagSq < 1.0f) {
      // Both components near zero — atan2f result unreliable
      accAngle = currentAngle + angleOffset; // Hold previous estimate
    } else {
      accAngle = atan2f((float)AcX, (float)AcY) * 180.0f / (float)PI;
    }

    float gyroRate = GyZ / 131.0f;

    // Complementary filter (98% gyro, 2% accelerometer)
    float rawFiltered =
        0.98f * ((currentAngle + angleOffset) + gyroRate * dt) +
        0.02f * accAngle;

    // NaN/Inf FIREWALL — corrupted floats must NEVER reach motor output
    if (isnan(rawFiltered) || isinf(rawFiltered)) {
      Serial.println("[IMU] NaN/Inf in complementary filter — recovering");
      emergencyMotorStop();
      isBalancing = false;  // Force re-arm from vertical
      recoverMPU6050();
      // currentAngle retains its last valid value
      continue;
    }

    currentAngle = rawFiltered - angleOffset;

    // ================================================================
    // FROZEN SENSOR FAILSAFE — Detects stuck MPU6050 ADC
    // ================================================================
    static float lastValidAngle = 0;
    static int frozenCounter = 0;
    if (currentAngle == lastValidAngle) {
      frozenCounter++;
    } else {
      frozenCounter = 0;
      lastValidAngle = currentAngle;
    }

    if (frozenCounter > 10) { // Stuck for >100ms @ 100Hz
      Serial.println("[IMU] Frozen sensor — angle unchanged for 100ms");
      emergencyMotorStop();
      isBalancing = false;  // Force re-arm from vertical
      recoverMPU6050();
      frozenCounter = 0;
      continue;
    }

    // ================================================================
    // *** HYSTERESIS STATE MACHINE — Executes BEFORE PID math ***
    //
    // Replaces the single-threshold SOFT_LIMIT_DEG approach.
    //
    // Problem with single threshold:
    //   If SOFT_LIMIT = 1.5°, motor arms when held vertical (good),
    //   but ALSO kills at 1.6° during normal balancing (catastrophic).
    //
    // Solution: Two thresholds with a boolean latch.
    //   ARM   at  1.5° (tight — requires deliberate vertical hold)
    //   KILL  at 45.0° (wide — only fires when truly fallen over)
    //   The 1.5°–45° gap is the hysteresis band where the robot
    //   freely balances without state transitions.
    //
    // State diagram:
    //   ┌──────┐  |angle| < 1.5°   ┌────────┐
    //   │ IDLE │ ──────────────────→│ ACTIVE │
    //   │      │←──────────────────│        │
    //   └──────┘  |angle| > 45°    └────────┘
    // ================================================================

    // --- Transition A: IDLE → ACTIVE (Arming) ---
    // User holds pendulum within ±1.5° of vertical.
    // Clean start: all integrators and slew state zeroed to prevent lurch.
    if (!isBalancing && fabsf(currentAngle) < ARMING_ZONE_DEG) {
      isBalancing = true;
      ang_PID_I = 0;
      vel_PID_I = 0;
      currentAppliedPWM = 0.0f;
      target_angle = 0.0f;
      Serial.println("[FSM] ARMED — PID engaged (pendulum within arming zone)");
    }

    // --- Transition B: ACTIVE → IDLE (Hard Kill) ---
    // Pendulum exceeded ±45° — fallen over, impossible to recover.
    // Immediate motor shutdown, skip all PID math this cycle.
    if (isBalancing && fabsf(currentAngle) > HARD_KILL_DEG) {
      isBalancing = false;
      emergencyMotorStop();
      Serial.printf("[FSM] DISARMED — Hard kill at %.1f° (limit: ±%.0f°)\n",
                    currentAngle, HARD_KILL_DEG);
      continue; // Skip ALL PID computation this cycle
    }

    // ================================================================
    // EMA filter on gyro rate (anti-derivative-kick)
    // ================================================================
    static float filteredGyroRate = 0.0f;
    const float alpha = 0.2f;
    filteredGyroRate = (alpha * gyroRate) + ((1.0f - alpha) * filteredGyroRate);

    // ================================================================
    // COPY PID PARAMS — mutex-protected against WebSocket writes
    // ================================================================
    portENTER_CRITICAL(&pidMux);
    float local_Kp_vel = Kp_vel;
    float local_Ki_vel = Ki_vel;
    float local_Kd_vel = Kd_vel;
    float local_Kp_ang = Kp_ang;
    float local_Ki_ang = Ki_ang;
    float local_Kd_ang = Kd_ang;
    portEXIT_CRITICAL(&pidMux);

    // ================================================================
    // EXECUTION ROUTING — Hysteresis state determines motor behavior
    // ================================================================

    if (isBalancing) {
      // ==============================================================
      // ACTIVE STATE — Full Cascade PID + Motor Output
      // ==============================================================

      // ============================================================
      // 3. OUTER LOOP: VELOCITY CONTROLLER @ 20Hz
      //    Runs every OUTER_LOOP_DIVISOR ticks (50ms).
      //    Input: wheelSpeedPPS | Setpoint: 0.0
      //    Output: target_angle for inner loop (clamped ±5.0°)
      // ============================================================
      outerLoopCounter++;
      if (outerLoopCounter >= OUTER_LOOP_DIVISOR) {
        outerLoopCounter = 0;

        // Compute actual outer-loop dt from micros() for precision
        unsigned long nowOuter = micros();
        outer_dt = (nowOuter - lastOuterMicros) / 1000000.0f;
        if (outer_dt <= 0.0f) outer_dt = 0.05f;  // Fallback: nominal 50ms
        lastOuterMicros = nowOuter;

        float vel_error = 0.0f - wheelSpeedPPS;

        vel_PID_P = local_Kp_vel * vel_error;
        vel_PID_D = local_Kd_vel * (-wheelAccel);

        float cand_vel_I = vel_PID_I + (local_Ki_vel * vel_error * outer_dt);
        float cand_target_angle = vel_PID_P + cand_vel_I + vel_PID_D;

        // Dynamic anti-windup — clamp matches output clamp (±5.0°)
        if (cand_target_angle >= 5.0f && vel_error > 0) {
          // Positive saturation — freeze integrator
        } else if (cand_target_angle <= -5.0f && vel_error < 0) {
          // Negative saturation — freeze integrator
        } else {
          vel_PID_I = cand_vel_I;
        }
        vel_PID_I = constrain(vel_PID_I, -5.0f, 5.0f);

        target_angle = vel_PID_P + vel_PID_I + vel_PID_D;
        target_angle = constrain(target_angle, -5.0f, 5.0f);
      }
      // NOTE: target_angle retains its last value on non-outer-loop ticks,
      // so the inner loop always has a valid setpoint.

      // ============================================================
      // 4. INNER LOOP: ANGLE CONTROLLER @ 100Hz
      //    Input: currentAngle | Setpoint: target_angle
      // ============================================================
      float ang_error = target_angle - currentAngle;

      ang_PID_P = local_Kp_ang * ang_error;
      ang_PID_D = local_Kd_ang * (-filteredGyroRate);

      float cand_ang_I = ang_PID_I + (local_Ki_ang * ang_error * dt);
      float cand_PWM = -(ang_PID_P + cand_ang_I + ang_PID_D);

      // Dynamic anti-windup for inner loop — synced to MAX_SAFE_PWM
      // (Integrator must not wind up against a limit the slew limiter
      //  will never let it reach — otherwise recovery takes too long)
      if (cand_PWM >= (float)MAX_SAFE_PWM && ang_error < 0) {
        // Positive saturation — freeze integrator
      } else if (cand_PWM <= -(float)MAX_SAFE_PWM && ang_error > 0) {
        // Negative saturation — freeze integrator
      } else {
        ang_PID_I = cand_ang_I;
      }
      ang_PID_I = constrain(ang_PID_I, -(float)MAX_SAFE_PWM, (float)MAX_SAFE_PWM);

      PWM_Value = -(ang_PID_P + ang_PID_I + ang_PID_D);
      PWM_Value = constrain(PWM_Value, -(float)MAX_SAFE_PWM, (float)MAX_SAFE_PWM);

      // ============================================================
      // 5. MOTOR OUTPUT — Slew-Rate-Limited for TB6612FNG protection
      //
      // Problem: Instant PWM step changes (e.g. 0→150) cause motor
      // stall inrush current >2A, sagging the breadboard supply and
      // browning out the MPU6050.
      //
      // Solution: Ramp PWM at MAX_PWM_CHANGE_PER_CYCLE (15 per 10ms).
      // A 0→150 step now takes ~100ms to reach full output.
      // Direction reversals ramp through zero — no instant H-bridge
      // reversal at high duty cycle.
      // ============================================================

      if (isCalibrating) {
        // Calibration — immediate shutdown (safety override)
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, LOW);
        analogWrite(PWM_PIN, 0);
        currentAppliedPWM = 0.0f;
        vel_PID_I = 0;
        ang_PID_I = 0;

      } else {
        // ACTIVE ZONE — PID drives the motor through slew limiter

        // Target PWM is already clamped to ±MAX_SAFE_PWM above
        float targetPWM = PWM_Value;

        // --- SLEW RATE LIMITER ---
        // Ramps currentAppliedPWM toward targetPWM at controlled rate.
        // Handles direction reversals naturally: +100 → 0 → -100
        // takes ~14 cycles (140ms) instead of an instant flip.
        float delta = targetPWM - currentAppliedPWM;

        if (delta > (float)MAX_PWM_CHANGE_PER_CYCLE) {
          currentAppliedPWM += (float)MAX_PWM_CHANGE_PER_CYCLE;
        } else if (delta < -(float)MAX_PWM_CHANGE_PER_CYCLE) {
          currentAppliedPWM -= (float)MAX_PWM_CHANGE_PER_CYCLE;
        } else {
          currentAppliedPWM = targetPWM; // Within slew budget — apply directly
        }

        // --- DEADBAND + FINAL OUTPUT ---
        int pwmOut = abs((int)currentAppliedPWM);

        // Static friction compensation (only when motor should move)
        if (fabsf(currentAppliedPWM) > 0.01f) {
          pwmOut += DEADBAND_PWM;
        }
        pwmOut = constrain(pwmOut, 0, MAX_SAFE_PWM);

        // H-bridge direction control (based on ramped value, not raw PID)
        // NOTE: IN1/IN2 swapped vs. original — corrects physical wiring
        //       phase reversal that was driving INTO the fall (positive feedback).
        if (currentAppliedPWM > 0.01f) {
          digitalWrite(IN1_PIN, LOW);
          digitalWrite(IN2_PIN, HIGH);
        } else if (currentAppliedPWM < -0.01f) {
          digitalWrite(IN1_PIN, HIGH);
          digitalWrite(IN2_PIN, LOW);
        } else {
          // Near zero — coast (both LOW)
          digitalWrite(IN1_PIN, LOW);
          digitalWrite(IN2_PIN, LOW);
        }
        analogWrite(PWM_PIN, pwmOut);
      }

      // ============================================================
      // Z-N TUNING LOGGER — 20Hz CSV telemetry (every 5th cycle of 100Hz)
      // Non-blocking: Serial.printf is buffered, ~50µs worst-case.
      // Format: LOG,<seconds>,<angle>,<appliedPWM>
      // Capture with: picocom -b 115200 /dev/ttyUSB0 | tee zn_log.csv
      // ============================================================
      {
        static int logCounter = 0;
        if (++logCounter >= 5) {
          logCounter = 0;
          float timeSec = (float)micros() / 1000000.0f;
          Serial.printf("LOG,%.3f,%.2f,%.2f\n",
                        timeSec, currentAngle, currentAppliedPWM);
        }
      }

    } else {
      // ==============================================================
      // IDLE STATE — Ramp motors down to zero, coast to stop
      // PID is disengaged. Robot is either waiting for hand-start
      // or has fallen over and is coasting the flywheel down.
      // ==============================================================
      float delta = 0.0f - currentAppliedPWM;

      if (delta > (float)MAX_PWM_CHANGE_PER_CYCLE) {
        currentAppliedPWM += (float)MAX_PWM_CHANGE_PER_CYCLE;
      } else if (delta < -(float)MAX_PWM_CHANGE_PER_CYCLE) {
        currentAppliedPWM -= (float)MAX_PWM_CHANGE_PER_CYCLE;
      } else {
        currentAppliedPWM = 0.0f;
      }

      int pwmOut = abs((int)currentAppliedPWM);
      if (pwmOut < 1) {
        // Fully stopped — cut H-bridge, reset integrators
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, LOW);
        analogWrite(PWM_PIN, 0);
        vel_PID_I = 0;
        ang_PID_I = 0;
      } else {
        // Still ramping down — maintain direction
        // NOTE: IN1/IN2 swapped — matches ACTIVE state phase correction
        if (currentAppliedPWM > 0.0f) {
          digitalWrite(IN1_PIN, LOW);
          digitalWrite(IN2_PIN, HIGH);
        } else {
          digitalWrite(IN1_PIN, HIGH);
          digitalWrite(IN2_PIN, LOW);
        }
        analogWrite(PWM_PIN, constrain(pwmOut, 0, MAX_SAFE_PWM));
      }
    }
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== CON LAC NGUOC v2 — Starting ===");

  // ----------------------------------------------------------------
  // 0. LOAD CALIBRATION + PID GAINS FROM NVS (non-volatile storage)
  //    Persists across reboots. Recalibrate via "CAL" button on Web UI.
  //    PID gains are saved whenever updated via WebSocket.
  // ----------------------------------------------------------------
  preferences.begin("pendulum", true); // Read-only mode
  angleOffset = preferences.getFloat("offset", 0.0);

  // Load cascade PID gains — safe, pre-tested baseline defaults
  // Angle PID (Inner @ 100Hz): Aggressive proportional, zero integral, moderate damping
  Kp_ang = preferences.getFloat("Kp_ang", 45.0f);
  Ki_ang = preferences.getFloat("Ki_ang", 0.0f);
  Kd_ang = preferences.getFloat("Kd_ang", 1.8f);
  // Velocity PID (Outer @ 20Hz): Gentle corrections to avoid exciting inner loop
  Kp_vel = preferences.getFloat("Kp_vel", 0.500f);
  Ki_vel = preferences.getFloat("Ki_vel", 0.010f);
  Kd_vel = preferences.getFloat("Kd_vel", 0.0f);
  preferences.end();

  Serial.printf("[NVS] Loaded angleOffset: %.2f°\n", angleOffset);
  Serial.printf("[NVS] Loaded PID Ang(Kp=%.4f, Ki=%.4f, Kd=%.4f) @ 100Hz\n", Kp_ang, Ki_ang, Kd_ang);
  Serial.printf("[NVS] Loaded PID Vel(Kp=%.4f, Ki=%.4f, Kd=%.4f) @ 20Hz\n", Kp_vel, Ki_vel, Kd_vel);

  // ----------------------------------------------------------------
  // 1. WIFI ACCESS POINT
  // ----------------------------------------------------------------
  WiFi.softAP(ssid, password);
  Serial.printf("[WiFi] AP \"%s\" started — IP: %s\n",
                ssid, WiFi.softAPIP().toString().c_str());

  // ----------------------------------------------------------------
  // 2. MOUNT LITTLEFS — serves index.html + chart.min.js from Flash
  // ----------------------------------------------------------------
  if (!LittleFS.begin(true)) { // true = format on first boot
    Serial.println("[FS] FATAL: LittleFS mount failed!");
    // Continue anyway — WebSocket telemetry still works
  } else {
    Serial.println("[FS] LittleFS mounted successfully");

    // Verify critical files exist
    if (!LittleFS.exists("/index.html")) {
      Serial.println("[FS] WARNING: /index.html not found! Upload data/ folder.");
    }
    if (!LittleFS.exists("/chart.min.js")) {
      Serial.println("[FS] WARNING: /chart.min.js not found! Download Chart.js UMD.");
    }
  }

  // ----------------------------------------------------------------
  // 3. ASYNC WEBSERVER + WEBSOCKET
  // ----------------------------------------------------------------
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  // Serve all static files from LittleFS root (index.html, chart.min.js)
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");

  server.begin();
  Serial.println("[HTTP] AsyncWebServer started on port 80");

  // ----------------------------------------------------------------
  // 4. I2C + MPU6050 INITIALIZATION
  // ----------------------------------------------------------------
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // 400kHz I2C Fast Mode — MPU6050 max supported
  Wire.setTimeOut(10);   // 10ms I2C timeout

  // Wake up MPU6050 (clear sleep bit in PWR_MGMT_1)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
  Serial.println("[IMU] MPU6050 initialized @ 400kHz I2C Fast Mode");

  // ----------------------------------------------------------------
  // 5. ENCODER + MOTOR PIN SETUP
  // ----------------------------------------------------------------
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);

  // Ensure motors are OFF at boot
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(PWM_PIN, 0);

  // ----------------------------------------------------------------
  // 6. LAUNCH FREERTOS TASKS
  // ----------------------------------------------------------------

  // PID Control Loop — Core 1, priority 5 (real-time, highest)
  xTaskCreatePinnedToCore(
    controlLoopTask,
    "control_task", 
    4096,     // Stack: 4KB (verified safe for cascade PID + I2C)
    NULL,
    5,        // Priority 5 — above all Core 1 background tasks
    NULL,
    1         // Core 1 — dedicated to real-time control
  );

  // WebSocket Broadcast — Core 0, priority 1 (below WiFi)
  xTaskCreatePinnedToCore(
    wsBroadcastTask,
    "ws_broadcast",
    3072,     // Stack: 3KB (snprintf + ws.textAll)
    NULL,
    1,        // Priority 1 — lowest, yields to WiFi stack
    NULL,
    0         // Core 0 — shared with WiFi + WebServer
  );

  Serial.println("[RTOS] Tasks launched: control_task(Core1) + ws_broadcast(Core0)");
  Serial.println("=== System ready ===\n");
}

// ============================================================================
// LOOP — Core 0 housekeeping only
// AsyncWebServer handles HTTP/WS on its own LWIP task.
// ============================================================================
void loop() {
  ws.cleanupClients(); // Prune dead WebSocket connections
  vTaskDelay(pdMS_TO_TICKS(50));
}
