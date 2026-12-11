
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// -------------------- Pinout (Sesuai Skematik & diagram.json) --------------------
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;

constexpr int PIN_ENA = 25;  // PWM Motor Kiri (M1)
constexpr int PIN_IN1 = 26;
constexpr int PIN_IN2 = 27;

constexpr int PIN_ENB = 14;  // PWM Motor Kanan (M2)
constexpr int PIN_IN3 = 32;
constexpr int PIN_IN4 = 33;

// -------------------- Konstanta Sistem --------------------
constexpr uint8_t  IMU_ADDR          = 0x68;
constexpr uint32_t I2C_CLOCK_HZ      = 400000;  // I2C 400 kHz
constexpr uint32_t PWM_FREQ_HZ       = 20000;   // PWM 20 kHz
constexpr uint8_t  PWM_RES_BITS      = 8;       // 0 - 255
constexpr uint8_t  CH_ENA            = 0;
constexpr uint8_t  CH_ENB            = 1;

constexpr uint32_t LOOP_PERIOD_US    = 5000;    // 200 Hz (dt = 5 ms)
constexpr float    COMP_ALPHA        = 0.98f;   // 98% Gyro + 2% Accel
constexpr float    FALL_ANGLE_DEG    = 45.0f;   // Cutoff saat jatuh
constexpr float    RECOVER_ANGLE_DEG = 15.0f;   // Auto-aktif saat ditegakkan lagi
constexpr int      MIN_PWM_DEAD      = 25;      // Kompensasi deadband motor DC
constexpr int      CALIB_SAMPLES     = 300;     // 300 x 5ms = 1.5 detik

// -------------------- Wi-Fi AP (Core 0) --------------------
const char* AP_SSID = "Aaa";
const char* AP_PASS = "12345678";
WebServer server(80);

// -------------------- Objek IMU --------------------
Adafruit_MPU6050 mpu;

// -------------------- Shared State (Thread-Safe Core 0 <-> Core 1) --------------------
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

float g_kp = 24.0f;
float g_ki = 0.8f;
float g_kd = 1.2f;

float g_moveOffset      = 0.0f;   // +Maju / -Mundur (derajat)
float g_steerCmd        = 0.0f;   // +Kanan / -Kiri (PWM diferensial)
float g_pitchZeroOffset = 0.0f;   // Offset sudut tegak hasil auto-kalibrasi
float g_gyroBiasY       = 0.0f;   // Bias gyro hasil auto-kalibrasi
float g_autoTrim        = 0.0f;   // Penyesuaian titik seimbang otomatis

float g_pitchAngle      = 0.0f;
float g_pidOutput       = 0.0f;
bool  g_imuReady        = false;
bool  g_isFallen        = false;
bool  g_recalibrateReq  = false;

// -------------------- Abstraksi PWM (Kompatibel ESP32 Core 2.x & 3.x) --------------------
void initMotorPWM() {
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
  ledcSetup(CH_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(CH_ENB, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_ENA, CH_ENA);
  ledcAttachPin(PIN_ENB, CH_ENB);
#endif
}

void writeMotorPWM(int pin, uint8_t channel, int duty) {
  duty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void driveMotor(int inA, int inB, int enPin, uint8_t ch, float cmd) {
  if (fabs(cmd) < 1.0f) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    writeMotorPWM(enPin, ch, 0);
    return;
  }

  int pwm = constrain((int)fabs(cmd) + MIN_PWM_DEAD, 0, 255);
  if (cmd > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  }
  writeMotorPWM(enPin, ch, pwm);
}

void stopAllMotors() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  writeMotorPWM(PIN_ENA, CH_ENA, 0);
  writeMotorPWM(PIN_ENB, CH_ENB, 0);
}

// -------------------- Auto-Kalibrasi IMU (Zero-Angle + Gyro Bias) --------------------
void calibrateIMU() {
  stopAllMotors();
  Serial.println("[IMU] Auto-kalibrasi... Tahan robot pada posisi tegak (1.5 detik).");

  double sumPitch = 0.0;
  double sumGyroY = 0.0;

  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float rawPitch = atan2(a.acceleration.x, a.acceleration.z) * 180.0f / PI;
    float rawGyroY = g.gyro.y * 180.0f / PI;

    sumPitch += rawPitch;
    sumGyroY += rawGyroY;
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  float zeroPitch = (float)(sumPitch / CALIB_SAMPLES);
  float biasGyro  = (float)(sumGyroY / CALIB_SAMPLES);

  portENTER_CRITICAL(&stateMux);
  g_pitchZeroOffset = zeroPitch;
  g_gyroBiasY       = biasGyro;
  g_autoTrim        = 0.0f;
  g_pitchAngle      = 0.0f;
  g_isFallen        = false;
  g_recalibrateReq  = false;
  portEXIT_CRITICAL(&stateMux);

  Serial.printf("[IMU] Kalibrasi selesai | ZeroPitch: %.2f deg | GyroBiasY: %.3f deg/s\n",
                zeroPitch, biasGyro);
}

// -------------------- Halaman Web Remote HP (192.168.4.1) --------------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>Remote Balancing Robot</title>
<style>
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  body { font-family: sans-serif; text-align: center; background: #0f172a; color: #f8fafc; margin: 0; padding: 14px; }
  h2 { margin: 4px 0 8px; font-size: 20px; }
  #status { font-size: 14px; color: #93c5fd; margin-bottom: 14px; }
  .pad { display: grid; grid-template-columns: repeat(3, 96px); gap: 10px; justify-content: center; margin: 14px auto; }
  button {
    height: 70px; font-size: 16px; font-weight: bold; border: none; border-radius: 14px;
    background: #2563eb; color: #fff; touch-action: none; user-select: none; cursor: pointer;
  }
  button:active { background: #1d4ed8; transform: scale(0.96); }
  .stop { background: #dc2626; }
  .calib { background: #059669; height: 46px; width: 100%; max-width: 308px; margin: 8px auto; display: block; }
  .card { max-width: 310px; margin: 12px auto; background: #1e293b; padding: 12px; border-radius: 12px; }
  input { width: 68px; padding: 6px; margin: 4px; border-radius: 6px; border: 1px solid #475569; background: #0f172a; color: #fff; text-align: center; }
  .save { height: 40px; padding: 0 20px; margin-top: 8px; background: #4f46e5; }
</style>
</head>
<body>
  <h2>Balancing Robot Remote</h2>
  <div id="status">Pitch: -- &deg; | Trim: -- | Mode: --</div>

  <div class="pad">
    <div></div>
    <button data-dir="fwd">MAJU</button>
    <div></div>
    <button data-dir="left">KIRI</button>
    <button class="stop" onclick="sendCmd('stop')">STOP</button>
    <button data-dir="right">KANAN</button>
    <div></div>
    <button data-dir="rev">MUNDUR</button>
    <div></div>
  </div>

  <button class="calib" onclick="calibIMU()">Kalibrasi IMU Otomatis (Set 0&deg;)</button>

  <div class="card">
    <div><b>Tuning PID Live</b></div>
    Kp <input id="kp" type="number" step="0.5" value="24">
    Ki <input id="ki" type="number" step="0.1" value="0.8">
    Kd <input id="kd" type="number" step="0.1" value="1.2"><br>
    <button class="save" onclick="updatePID()">Simpan PID</button>
  </div>

<script>
  function sendCmd(c) { fetch('/cmd?dir=' + c).catch(() => {}); }
  function calibIMU() { fetch('/calib').catch(() => {}); }
  function updatePID() {
    const kp = document.getElementById('kp').value;
    const ki = document.getElementById('ki').value;
    const kd = document.getElementById('kd').value;
    fetch(`/pid?kp=${kp}&ki=${ki}&kd=${kd}`).catch(() => {});
  }

  // Tekan-tahan untuk gerak, lepas jari otomatis berhenti
  document.querySelectorAll('button[data-dir]').forEach(btn => {
    const dir = btn.dataset.dir;
    btn.addEventListener('pointerdown', e => { e.preventDefault(); sendCmd(dir); });
    btn.addEventListener('pointerup',     e => { e.preventDefault(); sendCmd('stop'); });
    btn.addEventListener('pointerleave',  e => { sendCmd('stop'); });
    btn.addEventListener('pointercancel', e => { sendCmd('stop'); });
  });

  setInterval(() => {
    fetch('/status')
      .then(r => r.text())
      .then(t => document.getElementById('status').innerText = t)
      .catch(() => {});
  }, 300);
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCmd() {
  String dir = server.arg("dir");
  float move = 0.0f;
  float steer = 0.0f;

  if (dir == "fwd")        move = 2.5f;
  else if (dir == "rev")   move = -2.5f;
  else if (dir == "left")  steer = -50.0f;
  else if (dir == "right") steer = 50.0f;

  portENTER_CRITICAL(&stateMux);
  g_moveOffset = move;
  g_steerCmd   = steer;
  portEXIT_CRITICAL(&stateMux);

  server.send(200, "text/plain", "OK:" + dir);
}

void handleCalib() {
  portENTER_CRITICAL(&stateMux);
  g_recalibrateReq = true;
  portEXIT_CRITICAL(&stateMux);
  server.send(200, "text/plain", "Kalibrasi dimulai");
}

void handlePID() {
  portENTER_CRITICAL(&stateMux);
  if (server.hasArg("kp")) g_kp = server.arg("kp").toFloat();
  if (server.hasArg("ki")) g_ki = server.arg("ki").toFloat();
  if (server.hasArg("kd")) g_kd = server.arg("kd").toFloat();
  portEXIT_CRITICAL(&stateMux);

  server.send(200, "text/plain", "PID Updated");
}

void handleStatus() {
  float pitch, trim;
  bool fallen;
  portENTER_CRITICAL(&stateMux);
  pitch  = g_pitchAngle;
  trim   = g_autoTrim;
  fallen = g_isFallen;
  portEXIT_CRITICAL(&stateMux);

  char buf[80];
  snprintf(buf, sizeof(buf), "Pitch: %.2f deg | Trim: %.2f | %s",
           pitch, trim, fallen ? "JATUH (Tegakkan)" : "AKTIF");
  server.send(200, "text/plain", buf);
}

// -------------------- Task Core 0: Wi-Fi AP "Aaa" & Web Server --------------------
void webServerTask(void* pvParameters) {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/calib", handleCalib);
  server.on("/pid", handlePID);
  server.on("/status", handleStatus);
  server.begin();

  Serial.printf("[Core 0] Wi-Fi AP '%s' aktif -> http://%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());

  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// -------------------- Task Core 1: IMU Auto-Adjust + PID 200 Hz --------------------
void pidControlTask(void* pvParameters) {
  float pitch = 0.0f;
  float integral = 0.0f;
  float prevError = 0.0f;
  unsigned long lastLoopUs = micros();
  unsigned long lastPrintMs = millis();

  for (;;) {
    // Cek permintaan re-kalibrasi dari HP
    bool doCalib = false;
    portENTER_CRITICAL(&stateMux);
    doCalib = g_recalibrateReq;
    portEXIT_CRITICAL(&stateMux);

    if (doCalib && g_imuReady) {
      calibrateIMU();
      pitch = 0.0f;
      integral = 0.0f;
      prevError = 0.0f;
      lastLoopUs = micros();
      continue;
    }

    unsigned long nowUs = micros();
    if (nowUs - lastLoopUs < LOOP_PERIOD_US) {
      vTaskDelay(1);
      continue;
    }
    float dt = (nowUs - lastLoopUs) * 1e-6f;
    lastLoopUs = nowUs;

    if (!g_imuReady) {
      stopAllMotors();
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    // 1. Baca IMU & terapkan offset auto-kalibrasi
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float zeroOffset, gyroBias, kp, ki, kd, moveCmd, steer, autoTrim;
    bool fallen;
    portENTER_CRITICAL(&stateMux);
    zeroOffset = g_pitchZeroOffset;
    gyroBias   = g_gyroBiasY;
    kp         = g_kp;
    ki         = g_ki;
    kd         = g_kd;
    moveCmd    = g_moveOffset;
    steer      = g_steerCmd;
    autoTrim   = g_autoTrim;
    fallen     = g_isFallen;
    portEXIT_CRITICAL(&stateMux);

    float accelPitch = (atan2(a.acceleration.x, a.acceleration.z) * 180.0f / PI) - zeroOffset;
    float gyroRate   = (g.gyro.y * 180.0f / PI) - gyroBias;

    // 2. Complementary Filter (98% Gyro + 2% Accel)
    pitch = COMP_ALPHA * (pitch + gyroRate * dt) + (1.0f - COMP_ALPHA) * accelPitch;

    // 3. Auto-Cutoff & Auto-Recovery
    if (fabs(pitch) > FALL_ANGLE_DEG) {
      fallen = true;
    } else if (fallen && fabs(pitch) < RECOVER_ANGLE_DEG) {
      fallen = false;
      integral = 0.0f;
      prevError = 0.0f;
    }

    float pidOut = 0.0f;
    if (fallen) {
      integral = 0.0f;
      prevError = 0.0f;
      stopAllMotors();
    } else {
      // 4. Kontroler PID dengan Setpoint + Auto-Trim
      float targetSetpoint = autoTrim + moveCmd;
      float error = targetSetpoint - pitch;

      integral = constrain(integral + error * dt, -60.0f, 60.0f);
      float derivative = (error - prevError) / dt;
      prevError = error;

      pidOut = constrain(kp * error + ki * integral + kd * derivative, -255.0f, 255.0f);

      // Auto-Trim lambat saat diam agar robot tidak meluncur sendiri
      if (moveCmd == 0.0f && steer == 0.0f) {
        autoTrim = constrain(autoTrim - (pidOut * 0.00015f * dt), -3.0f, 3.0f);
      }

      float leftCmd  = constrain(pidOut + steer, -255.0f, 255.0f);
      float rightCmd = constrain(pidOut - steer, -255.0f, 255.0f);

      driveMotor(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA, leftCmd);
      driveMotor(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB, rightCmd);
    }

    // 5. Simpan state terbaru untuk Core 0
    portENTER_CRITICAL(&stateMux);
    g_pitchAngle = pitch;
    g_pidOutput  = pidOut;
    g_autoTrim   = autoTrim;
    g_isFallen   = fallen;
    portEXIT_CRITICAL(&stateMux);

    if (millis() - lastPrintMs >= 250) {
      lastPrintMs = millis();
      Serial.printf("[Core 1] Pitch: %6.2f | Trim: %5.2f | PID: %6.1f | %s\n",
                    pitch, autoTrim, pidOut, fallen ? "JATUH" : "AKTIF");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  initMotorPWM();
  stopAllMotors();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_CLOCK_HZ);

  if (mpu.begin(IMU_ADDR, &Wire)) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    g_imuReady = true;
    calibrateIMU();  // Auto-kalibrasi saat nyala
  } else {
    Serial.println("[ERROR] IMU 0x68 tidak terdeteksi! Cek kabel SDA=21, SCL=22.");
  }

  xTaskCreatePinnedToCore(webServerTask,  "WebServer_Core0", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(pidControlTask, "PIDLoop_Core1",   4096, NULL, 2, NULL, 1);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}