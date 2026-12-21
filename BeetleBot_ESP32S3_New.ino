
/*
  Hexapod Robot V1.0
  Controller: ESP32-S3 N16R8
  Servo Driver: PCA9685
  IMU: MPU6050
  Ultrasonic: HC-SR04

  Legs:
  0 Left Front
  1 Left Middle
  2 Left Rear
  3 Right Front
  4 Right Middle
  5 Right Rear

  PCA9685:
  LF: CH0 Hip, CH1 Knee
  LM: CH2 Hip, CH3 Knee
  LR: CH4 Hip, CH5 Knee
  RF: CH6 Hip, CH7 Knee
  RM: CH8 Hip, CH9 Knee
  RR: CH10 Hip, CH11 Knee
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// =================================================
// 1. Hardware
// =================================================

#define SDA_PIN 3
#define SCL_PIN 2

#define TRIG_PIN 20
#define ECHO_PIN 21

#define PCA_ADDRESS 0x40
#define MPU_ADDRESS 0x68

Adafruit_PWMServoDriver pwm(PCA_ADDRESS);
WebServer server(80);

// =================================================
// 2. WiFi AP
// =================================================

const char* AP_SSID = "BeetleBot";
const char* AP_PASSWORD = "12345678";

// =================================================
// 3. Robot geometry
// =================================================

const float L1 = 40.0f;
const float L2 = 58.0f;

// Leg order:
// LF, LM, LR, RF, RM, RR

const int HIP_CHANNEL[6] = {
  11, 13, 15, 1, 3, 5
};

const int KNEE_CHANNEL[6] = {
  10, 12, 14, 0, 2, 4
};

// Calibrated servo directions

const int hipDirection[6] = {
  1, 1, 1, -1, -1, -1
};

const int kneeDirection[6] = {
  -1, -1, -1, 1, 1, 1
};

// All servo center positions

const float HIP_CENTER[6] = {
  90, 100, 95, 110, 100, 100
};

const float KNEE_CENTER[6] = {
  135, 100, 100, 90, 110, 100
};

// =================================================
// 4. Servo settings
// =================================================

#define SERVO_FREQ 50

// Adjust according to actual servo specifications.
// Do not assume every servo supports the full range.

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

const float SERVO_MIN_ANGLE = 50.0f;
const float SERVO_MAX_ANGLE = 160.0f;

// =================================================
// 5. Gait parameters
// =================================================

// Start with conservative values.

// Default gait parameters (also used by the web reset button)
const float DEFAULT_STRIDE_AMPLITUDE = 38.0f;
const float DEFAULT_LIFT_AMPLITUDE = 32.0f;
const float DEFAULT_GAIT_PERIOD = 600.0f;
const float DEFAULT_SWING_RATIO = 0.35f;
const float DEFAULT_GAIT_SPEED = 1.0f;

float strideAmplitude = DEFAULT_STRIDE_AMPLITUDE;
float liftAmplitude = DEFAULT_LIFT_AMPLITUDE;
float gaitPeriod = DEFAULT_GAIT_PERIOD;
float swingRatio = DEFAULT_SWING_RATIO;

// Logical positive hip angle is the initial
// forward direction assumption.
// Reverse this sign if the robot walks backward.

float HIP_FORWARD_SIGN = 1.0f;

// Logical positive knee angle lifts the foot.

float KNEE_LIFT_SIGN = 1.0f;

// =================================================
// 6. Robot state
// =================================================

enum RobotMode {
  MODE_STOP,
  MODE_FORWARD,
  MODE_BACKWARD,
  MODE_LEFT,
  MODE_RIGHT,
  MODE_AVOID
};

RobotMode robotMode = MODE_STOP;

bool balanceEnabled = false;
bool avoidanceEnabled = false;

bool gaitRunning = false;

// Static crouch/stand posture, expressed as logical knee angles.
// Negative knee angles fold the lower legs slightly to lower the body.
const float CROUCH_KNEE_ANGLE = 75.0f;
const float POSTURE_STEP_DEG = 1.0f;
float postureKneeAngle = 0.0f;
float targetPostureKneeAngle = 0.0f;

float gaitSpeed = 1.0f;

unsigned long gaitStartTime = 0;
unsigned long lastServoUpdate = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastImuUpdate = 0;
unsigned long lastDebugTime = 0;

const unsigned long SERVO_UPDATE_MS = 10;
const unsigned long SENSOR_UPDATE_MS = 100;
const unsigned long IMU_UPDATE_MS = 10;

// =================================================
// 7. MPU6050 state
// =================================================

float pitch = 0;
float roll = 0;

float gyroPitch = 0;
float gyroRoll = 0;

float accelPitch = 0;
float accelRoll = 0;

float balancePitchCorrection = 0;
float balanceRollCorrection = 0;

unsigned long lastImuMicros = 0;

bool imuReady = false;

// Conservative experimental posture trim.
// This is NOT a full dynamic self-balancing controller.
const float BALANCE_GAIN = 1.0f;
const float MAX_BALANCE_CORRECTION = 40.0f;
const float BALANCE_FILTER_ALPHA = 1.0f;

float pitchZeroOffset = 0.0f;
float rollZeroOffset = 0.0f;
bool imuCalibrated = false;

// =================================================
// 8. Ultrasonic state
// =================================================

float distanceCM = 999.0f;
bool obstacleDetected = false;

const float OBSTACLE_DISTANCE = 20.0f;

// =================================================
// 9. Utility
// =================================================

float clampFloat(float value, float minimum,
                 float maximum) {
  return constrain(value, minimum, maximum);
}

float radiansToDegrees(float value) {
  return value * 180.0f / PI;
}

float degreesToRadians(float value) {
  return value * PI / 180.0f;
}

// =================================================
// 10. PCA9685 servo control
// =================================================

uint16_t microsecondsToTicks(float us) {
  return (uint16_t)(
    us * SERVO_FREQ * 4096.0f / 1000000.0f
  );
}

void writeServo(int channel, float angle) {

  angle = clampFloat(
    angle,
    SERVO_MIN_ANGLE,
    SERVO_MAX_ANGLE
  );

  float pulse =
    SERVO_MIN_US +
    (angle / 180.0f) *
    (SERVO_MAX_US - SERVO_MIN_US);

  uint16_t ticks = microsecondsToTicks(pulse);

  pwm.setPWM(channel, 0, ticks);
}

void setLegAngles(
  int leg,
  float hipAngle,
  float kneeAngle
) {

  // Apply the same posture correction in both STOP and gait modes.
  // The correction is added once here, not in calculateLegMotion().
  if (balanceEnabled && imuReady && imuCalibrated) {
    float frontRearSign =
      (leg == 0 || leg == 3) ? 1.0f :
      (leg == 2 || leg == 5) ? -1.0f : 0.0f;

    float leftRightSign =
      (leg < 3) ? 1.0f : -1.0f;

    kneeAngle -=
      balancePitchCorrection * frontRearSign +
      balanceRollCorrection * leftRightSign;

    kneeAngle = clampFloat(kneeAngle, -35.0f, 35.0f);
  }

  float actualHip =
    HIP_CENTER[leg] +
    hipDirection[leg] * hipAngle;

  float actualKnee =
    KNEE_CENTER[leg] +
    kneeDirection[leg] * kneeAngle;

  writeServo(HIP_CHANNEL[leg], actualHip);

  writeServo(KNEE_CHANNEL[leg], actualKnee);
}

// =================================================
// 11. HOME
// =================================================

void homeRobot() {

  for (int i = 0; i < 6; i++) {

    setLegAngles(i, 0, 0);

  }

  delay(500);
}

// =================================================
// 12. MPU6050
// =================================================

bool initMPU6050() {

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Accelerometer: +/- 2g

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // Gyroscope: +/- 250 degrees/s

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(100);

  return true;
}

bool readMPU6050(
  int16_t &ax,
  int16_t &ay,
  int16_t &az,
  int16_t &gx,
  int16_t &gy,
  int16_t &gz
) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDRESS, 14) != 14) return false;

  // MPU6050 order: Accel XYZ, temperature, Gyro XYZ
  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());

  Wire.read();
  Wire.read();

  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());

  return true;
}

void updateIMU() {
  unsigned long now = micros();
  float dt = 0.01f;

  if (lastImuMicros != 0) {
    dt = (now - lastImuMicros) / 1000000.0f;
  }
  lastImuMicros = now;
  dt = clampFloat(dt, 0.001f, 0.05f);

  int16_t ax, ay, az, gx, gy, gz;
  if (!readMPU6050(ax, ay, az, gx, gy, gz)) return;

  float axg = ax / 16384.0f;
  float ayg = ay / 16384.0f;
  float azg = az / 16384.0f;
  float gxDps = gx / 131.0f;
  float gyDps = gy / 131.0f;

  float measuredRoll = atan2(ayg, azg) * 180.0f / PI;
  Serial.printf("AX=%.3f AY=%.3f AZ=%.3f | RollRaw=%.2f | Zero=%.2f | Roll=%.2f\n",
                 axg, ayg, azg,
                 atan2(ayg,azg)*180.0f/PI,
                 rollZeroOffset,
                 roll);
  float measuredPitch =
    atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0f / PI;

  measuredRoll -= rollZeroOffset;
  measuredPitch -= pitchZeroOffset;

  roll = 0.98f * (roll + gxDps * dt) + 0.02f * measuredRoll;
  pitch = 0.98f * (pitch + gyDps * dt) + 0.02f * measuredPitch;

  if (balanceEnabled && imuReady && imuCalibrated) {
    float targetPitch =
      clampFloat(-pitch * BALANCE_GAIN,
                 -MAX_BALANCE_CORRECTION, MAX_BALANCE_CORRECTION);
    float targetRoll =
      clampFloat(-roll * BALANCE_GAIN,
                 -MAX_BALANCE_CORRECTION, MAX_BALANCE_CORRECTION);

    balancePitchCorrection +=
      (targetPitch - balancePitchCorrection) * BALANCE_FILTER_ALPHA;
    balanceRollCorrection +=
      (targetRoll - balanceRollCorrection) * BALANCE_FILTER_ALPHA;
  } else {
    balancePitchCorrection = 0.0f;
    balanceRollCorrection = 0.0f;
  }
}

// Run with the robot stationary and its body approximately level.
// The startup pose becomes the zero-angle reference.
bool calibrateIMULevel() {
  const int samples = 100;
  float pitchSum = 0.0f;
  float rollSum = 0.0f;
  int validSamples = 0;

  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readMPU6050(ax, ay, az, gx, gy, gz)) {
      float axg = ax / 16384.0f;
      float ayg = ay / 16384.0f;
      float azg = az / 16384.0f;

      pitchSum +=
        atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 180.0f / PI;
      rollSum += atan2(ayg, azg) * 180.0f / PI;
      validSamples++;
    }
    delay(5);
  }

  if (validSamples < 80) {
    imuCalibrated = false;
    return false;
  }

  pitchZeroOffset = pitchSum / validSamples;
  rollZeroOffset = rollSum / validSamples;
  pitch = 0.0f;
  roll = 0.0f;
  balancePitchCorrection = 0.0f;
  balanceRollCorrection = 0.0f;
  lastImuMicros = micros();
  imuCalibrated = true;
  return true;
}

// =================================================
// 13. Ultrasonic
// =================================================

float readDistance() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 8000);

  if (duration == 0) {
    return 999.0f;
  }

  return duration * 0.0343f / 2.0f;
}

void updateUltrasonic() {

  distanceCM = readDistance();
  obstacleDetected = (distanceCM < OBSTACLE_DISTANCE);

  if (
    avoidanceEnabled &&
    robotMode == MODE_FORWARD &&
    distanceCM < OBSTACLE_DISTANCE
  ) {

    robotMode = MODE_STOP;
    gaitRunning = false;
    targetPostureKneeAngle = 0.0f;
    postureKneeAngle = 0.0f;
    homeRobot();

  }
}

// =================================================
// 14. Tripod gait
// =================================================

// Group A: LF, LR, RM
// Group B: LM, RF, RR

const int tripodGroup[6] = {
  0, 1, 0, 1, 0, 1
};

float getMotionDirection() {

  switch (robotMode) {

    case MODE_FORWARD:
      return 1.0f;

    case MODE_BACKWARD:
      return -1.0f;

    default:
      return 0.0f;
  }
}

float getTurningDirection() {

  switch (robotMode) {

    case MODE_LEFT:
      return -1.0f;

    case MODE_RIGHT:
      return 1.0f;

    default:
      return 0.0f;
  }
}

float getLegPhase(int leg, unsigned long now) {

  float period = gaitPeriod / gaitSpeed;

  float phase =
    fmod(
      (now - gaitStartTime) / period,
      1.0f
    );

  if (tripodGroup[leg] == 1) {
    phase = fmod(phase + 0.5f, 1.0f);
  }

  return phase;
}

void calculateLegMotion(
  int leg,
  unsigned long now,
  float &hip,
  float &knee
) {

  float phase = getLegPhase(leg, now);

  float motionDirection = getMotionDirection();

  float turningDirection = getTurningDirection();

  // Swing: foot moves forward while lifted.
  // Stance: foot moves backward while supporting.

  float normalizedHip;

  if (phase < swingRatio) {

    float t = phase / swingRatio;

    normalizedHip = -0.5f + t;

    knee = liftAmplitude *
      sin(PI * t);

  } else {

    float t =
      (phase - swingRatio) /
      (1.0f - swingRatio);

    normalizedHip = 0.5f - t;

    knee = 0;

  }

  hip =
    normalizedHip *
    strideAmplitude *
    motionDirection *
    HIP_FORWARD_SIGN;

  // Turning: opposite directions on left/right sides.

  if (robotMode == MODE_LEFT ||
      robotMode == MODE_RIGHT) {

    float sideSign = (leg < 3) ? 1.0f : -1.0f;

    hip +=
      normalizedHip *
      strideAmplitude *
      turningDirection *
      sideSign;

  }

  knee *= KNEE_LIFT_SIGN;

  // IMU posture correction is applied centrally in setLegAngles()
  // so it also works while the robot is in MODE_STOP.

  hip = clampFloat(hip, -25.0f, 25.0f);

  knee = clampFloat(knee, -25.0f, 25.0f);
}

// =================================================
// 15. Motion update
// =================================================

void updateGait() {

  unsigned long now = millis();

  if (robotMode == MODE_STOP) {

    if (gaitRunning) {
      // Return from gait motion to the neutral starting posture.
      homeRobot();
      gaitRunning = false;
      postureKneeAngle = 0.0f;
      lastServoUpdate = millis();
    }

    if (now - lastServoUpdate >= SERVO_UPDATE_MS) {
      lastServoUpdate = now;

      // Move gradually between standing and crouching postures.
      if (postureKneeAngle < targetPostureKneeAngle) {
        postureKneeAngle = min(
          postureKneeAngle + POSTURE_STEP_DEG,
          targetPostureKneeAngle
        );
      } else if (postureKneeAngle > targetPostureKneeAngle) {
        postureKneeAngle = max(
          postureKneeAngle - POSTURE_STEP_DEG,
          targetPostureKneeAngle
        );
      }

      for (int leg = 0; leg < 6; leg++) {
        setLegAngles(leg, 0.0f, postureKneeAngle);
      }
    }

    return;
  }

  gaitRunning = true;

  if (now - lastServoUpdate < SERVO_UPDATE_MS) {
    return;
  }

  lastServoUpdate = now;

  for (int leg = 0; leg < 6; leg++) {

    float hip = 0;
    float knee = 0;

    calculateLegMotion(
      leg,
      now,
      hip,
      knee
    );

    setLegAngles(leg, hip, knee);

    // 仅监测左前腿
    if (leg == 0 && now - lastDebugTime >= 200) {

      lastDebugTime = now;

      float actualKnee =
        KNEE_CENTER[0] +
        kneeDirection[0] * knee;

      Serial.printf(
        "[LF] Phase: %.2f | Knee Logic: %.1f | Servo: %.1f\n",
        getLegPhase(0, now),
        knee,
        actualKnee
      );
    }

  }
}

// =================================================
// 16. Web page
// =================================================

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="UTF-8">
<meta name="viewport"
 content="width=device-width,initial-scale=1">

<title>Hexapod Robot</title>

<style>
body {
  margin:0;
  background:#101820;
  color:#fff;
  font-family:Arial,sans-serif;
  text-align:center;
}
.container {
  max-width:500px;
  margin:auto;
  padding:20px;
}
h1 {
  font-size:25px;
}
.status {
  background:#1d2b36;
  padding:15px;
  border-radius:12px;
  margin:15px 0;
}
.grid {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:10px;
}
button {
  border:0;
  border-radius:12px;
  padding:20px 8px;
  font-size:18px;
  font-weight:bold;
  color:white;
  background:#246b91;
  cursor:pointer;
}
button:active {
  background:#43a4d5;
}
.stop {
  background:#b73535;
}
.updown {
  background:#D99A2B;
}
.toggle {
  background:#405466;
}
input {
  width:90%;
  accent-color:#43a4d5;
}
.param {
  background:#1d2b36;
  padding:8px 12px 14px;
  margin:12px 0;
  border-radius:10px;
  text-align:left;
}
.param p {
  margin:6px 0 10px;
}
.param strong {
  float:right;
  color:#65c7ff;
}
.small {
  font-size:13px;
  color:#aab8c2;
}
.reset {
  background:#687785;
  margin-top:10px;
  width:100%;
}
.status-line {
  margin:7px 0;
}
.status-value {
  font-weight:bold;
  color:#65c7ff;
}
.status-on { color:#58d68d; }
.status-off { color:#ffb86b; }
.status-warn { color:#ff6868; }
</style>
</head>

<body>
<div class="container">

<h1>HEXAPOD ROBOT</h1>
<p class="small">ESP32-S3 Wireless Control</p>

<div class="status">
  <div id="state" class="status-line">状态：停止</div>
  <div id="distance" class="status-line">距离：-- cm</div>
  <div id="avoidStatus" class="status-line">避障功能：--</div>
  <div id="obstacleStatus" class="status-line">障碍物：--</div>
  <div id="imu" class="status-line">姿态：--</div>
  <div id="balanceStatus" class="status-line">自平衡（实验）：--</div>
</div>

<h3>运动控制</h3>

<div class="grid">
  <button class="toggle" id="avoidButton" onclick="cmd('avoid')">避障模式</button>
  <button onclick="cmd('forward')">▲<br>前进</button>
  <button class="toggle" id="balanceButton" onclick="cmd('balance')">自平衡</button>

  <button onclick="cmd('left')">◀<br>左转</button>
  <button class="stop" onclick="cmd('stop')">
    ■<br>停止
  </button>
  <button onclick="cmd('right')">▶<br>右转</button>

  <button class="updown" onclick="cmd('down')">趴下</button>
  <button onclick="cmd('backward')">▼<br>后退</button>
  <button class="updown" onclick="cmd('stand')">起立</button>
</div>


<h3>步态参数调整</h3>

<div class="param">
  <p>前后步幅：<strong><span id="strideValue">38</span>°</strong></p>
  <input type="range" min="5" max="45" step="1"
   value="38" oninput="setParam('stride',this.value)">
</div>

<div class="param">
  <p>抬腿高度：<strong><span id="liftValue">32</span>°</strong></p>
  <input type="range" min="5" max="40" step="1"
   value="32" oninput="setParam('lift',this.value)">
</div>

<div class="param">
  <p>步态周期：<strong><span id="periodValue">600</span> ms</strong></p>
  <input type="range" min="300" max="1200" step="50"
   value="600" oninput="setParam('period',this.value)">
</div>

<div class="param">
  <p>摆动比例：<strong><span id="swingValue">35</span>%</strong></p>
  <input type="range" min="20" max="50" step="1"
   value="35" oninput="setParam('swing',this.value)">
</div>

<div class="param">
  <p>速度倍率：<strong><span id="speedValue">1.0</span>x</strong></p>
  <input type="range" min="0.5" max="2" step="0.1"
   value="1.0" oninput="setParam('speed',this.value)">
</div>

<button class="reset" onclick="resetParams()">
 ↺ 恢复默认参数
</button>

</div>

<script>
function cmd(action) {
 fetch('/cmd?action='+action, {cache:'no-store'})
 .then(() => updateStatus())
 .catch(console.error);
}

async function resetParams() {
  try {
    const r = await fetch('/reset', {method:'POST', cache:'no-store'});
    if (!r.ok) throw new Error('HTTP ' + r.status);
    // Reset every slider and its displayed value to firmware defaults.
    const defaults = {stride:38, lift:32, period:600, swing:35, speed:1.0};
    const ids = {stride:'strideValue', lift:'liftValue', period:'periodValue', swing:'swingValue', speed:'speedValue'};
    document.querySelectorAll('input[type="range"]').forEach((el) => {
      const key = Object.keys(ids).find(k => ids[k] === el.parentElement.querySelector('span')?.id);
      if (key && defaults[key] !== undefined) el.value = defaults[key];
    });
    Object.keys(ids).forEach(key => {
      const el = document.getElementById(ids[key]);
      if (el) el.textContent = defaults[key];
    });
    await updateStatus();
  } catch (e) {
    console.log('恢复默认参数失败:', e);
    alert('恢复默认参数失败，请检查机器人连接');
  }
}

function setParam(name, value) {
  const displayMap = {
    stride: "strideValue",
    lift: "liftValue",
    period: "periodValue",
    swing: "swingValue",
    speed: "speedValue"
  };

  const display = document.getElementById(displayMap[name]);
  if (display) {
    display.textContent = value;
  }

  fetch('/param?' + encodeURIComponent(name) + '=' +
        encodeURIComponent(value), { cache: 'no-store' })
    .then(response => {
      if (!response.ok) {
        throw new Error('HTTP ' + response.status);
      }
    })
    .catch(err => console.log("参数发送失败:", err));
}

async function updateStatus() {
 try {
  const r=await fetch('/status', {cache:'no-store'});
  const d=await r.json();

  document.getElementById('state').innerText=
   '状态：'+d.mode;

  document.getElementById('distance').innerText=
   '距离：'+d.distance+' cm';

  document.getElementById('imu').innerText=
   '俯仰：'+d.pitch+'°  横滚：'+d.roll+'°';

  const avoidEl = document.getElementById('avoidStatus');
  avoidEl.innerHTML = '避障功能：<span class="status-value ' +
    (d.avoidanceEnabled ? 'status-on' : 'status-off') + '">' +
    (d.avoidanceEnabled ? '已开启' : '已关闭') + '</span>';

  const obstacleEl = document.getElementById('obstacleStatus');
  obstacleEl.innerHTML = '障碍物：<span class="status-value ' +
    (d.obstacleDetected ? 'status-warn' : 'status-on') + '">' +
    (d.obstacleDetected ? '检测到障碍物' : '未检测到') + '</span>';

  const avoidButton = document.getElementById('avoidButton');
  avoidButton.innerText = d.avoidanceEnabled ? '关闭避障模式' : '开启避障模式';

  const balanceEl = document.getElementById('balanceStatus');
  const balanceButton = document.getElementById('balanceButton');

  if (!d.imuReady) {
    balanceEl.innerHTML = '自平衡：<span class="status-value status-warn">MPU6050未连接</span>';
    balanceButton.innerText = '自平衡不可用（检查IMU）';
  } else if (!d.imuCalibrated) {
    balanceEl.innerHTML = '自平衡：<span class="status-value status-warn">尚未校准</span>';
    balanceButton.innerText = '自平衡尚未校准';
  } else {
    balanceEl.innerHTML = '自平衡：<span class="status-value ' +
      (d.balanceEnabled ? 'status-on' : 'status-off') + '">' +
      (d.balanceEnabled ? '已开启' : '已关闭') + '</span>';
    balanceButton.innerText = d.balanceEnabled ? '关闭自平衡' : '开启自平衡';
  }

 } catch(e) {}
}

setInterval(updateStatus,500);
</script>

</body>
</html>
)rawliteral";

// =================================================
// 17. Web commands
// =================================================

String getModeName() {

  if (robotMode == MODE_STOP) {
    if (abs(postureKneeAngle - targetPostureKneeAngle) > 0.5f) {
      return targetPostureKneeAngle < 0 ? "正在趴下" : "正在起立";
    }
    if (postureKneeAngle <= CROUCH_KNEE_ANGLE + 0.5f) {
      return "趴下";
    }
    if (postureKneeAngle >= -0.5f) {
      return "停止 / 站立";
    }
    return "低姿态";
  }

  switch (robotMode) {
    case MODE_FORWARD: return "前进";
    case MODE_BACKWARD: return "后退";
    case MODE_LEFT: return "原地左扭";
    case MODE_RIGHT: return "原地右扭";
    case MODE_AVOID: return "避障";
    default: return "停止";
  }
}

void handleRoot() {

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");

  server.send_P(
    200,
    "text/html; charset=utf-8",
    PAGE
  );

}

void handleCommand() {

  String action = server.arg("action");

  if (action == "forward") {
    if (abs(postureKneeAngle) < 0.5f &&
        abs(targetPostureKneeAngle) < 0.5f) {
      robotMode = MODE_FORWARD;
      gaitStartTime = millis();
    }
  }

  else if (action == "backward") {
    if (abs(postureKneeAngle) < 0.5f &&
        abs(targetPostureKneeAngle) < 0.5f) {
      robotMode = MODE_BACKWARD;
      gaitStartTime = millis();
    }
  }

  else if (action == "left") {
    if (abs(postureKneeAngle) < 0.5f &&
        abs(targetPostureKneeAngle) < 0.5f) {
      robotMode = MODE_LEFT;
      gaitStartTime = millis();
    }
  }

  else if (action == "right" ) {
    // Existing left/right turning gait turns the robot in place.
    if (abs(postureKneeAngle) < 0.5f &&
        abs(targetPostureKneeAngle) < 0.5f) {
      robotMode = MODE_RIGHT;
      gaitStartTime = millis();
    }
  }

  else if (action == "down") {
    // Stop walking first, then smoothly fold all six knees.
    // Leave gaitRunning set so updateGait() performs its normal
    // return-to-home sequence before beginning the posture change.
    robotMode = MODE_STOP;
    targetPostureKneeAngle = CROUCH_KNEE_ANGLE;
  }

  else if (action == "stand") {
    // Smoothly return all knees to the calibrated neutral angle.
    robotMode = MODE_STOP;
    targetPostureKneeAngle = 0.0f;
  }

  else if (action == "stop") {
    robotMode = MODE_STOP;
    // updateGait() will home the robot if a gait was running.
  }

  else if (action == "avoid") {
    avoidanceEnabled = !avoidanceEnabled;
  }

  else if (action == "balance") {
    // For the first hardware tests, only allow switching while stopped.
    if (robotMode == MODE_STOP && imuReady && imuCalibrated) {
      balanceEnabled = !balanceEnabled;
      if (!balanceEnabled) {
        balancePitchCorrection = 0.0f;
        balanceRollCorrection = 0.0f;
      }
    }
  }

  server.send(200, "text/plain", "OK");
}

void handleParam() {
  if (server.hasArg("stride")) {
    strideAmplitude = server.arg("stride").toFloat();
    strideAmplitude = constrain(strideAmplitude, 5.0f, 45.0f);
  }

  if (server.hasArg("lift")) {
    liftAmplitude = server.arg("lift").toFloat();
    liftAmplitude = constrain(liftAmplitude, 5.0f, 40.0f);
  }

  if (server.hasArg("period")) {
    gaitPeriod = server.arg("period").toFloat();
    gaitPeriod = constrain(gaitPeriod, 300.0f, 1200.0f);
  }

  if (server.hasArg("swing")) {
    swingRatio = server.arg("swing").toFloat() / 100.0f;
    swingRatio = constrain(swingRatio, 0.20f, 0.50f);
  }

  if (server.hasArg("speed")) {
    gaitSpeed = server.arg("speed").toFloat();
    gaitSpeed = constrain(gaitSpeed, 0.5f, 2.0f);
  }

  server.send(200, "text/plain", "OK");
}

void handleResetParams() {
  strideAmplitude = DEFAULT_STRIDE_AMPLITUDE;
  liftAmplitude = DEFAULT_LIFT_AMPLITUDE;
  gaitPeriod = DEFAULT_GAIT_PERIOD;
  swingRatio = DEFAULT_SWING_RATIO;
  gaitSpeed = DEFAULT_GAIT_SPEED;

  server.send(200, "text/plain", "DEFAULTS_RESTORED");
}

void handleStatus() {

  String json = "{";

  json += "\"mode\":\"" + getModeName() + "\",";

  json += "\"distance\":\"";
  json += String(distanceCM, 1);
  json += "\",";

  json += "\"pitch\":\"";
  json += String(pitch, 1);
  json += "\",";

  json += "\"roll\":\"";
  json += String(roll, 1);
  json += "\",";

  json += "\"avoidanceEnabled\":";
  json += avoidanceEnabled ? "true" : "false";
  json += ",";

  json += "\"obstacleDetected\":";
  json += obstacleDetected ? "true" : "false";
  json += ",";

  json += "\"balanceEnabled\":";
  json += balanceEnabled ? "true" : "false";
  json += ",";

  json += "\"imuReady\":";
  json += imuReady ? "true" : "false";
  json += ",";

  json += "\"imuCalibrated\":";
  json += imuCalibrated ? "true" : "false";
  json += ",";

  json += "\"pitchCorrection\":";
  json += String(balancePitchCorrection, 2);
  json += ",";

  json += "\"rollCorrection\":";
  json += String(balanceRollCorrection, 2);

  json += "}";

  server.send(
    200,
    "application/json",
    json
  );

}

// =================================================
// 18. Setup
// =================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("==============================");
  Serial.println(" HEXAPOD ROBOT V1.0");
  Serial.println("==============================");

  // I2C

  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.setClock(400000);

  // PCA9685

  pwm.begin();

  pwm.setPWMFreq(SERVO_FREQ);

  delay(100);

  // Sensor pins

  pinMode(TRIG_PIN, OUTPUT);

  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // MPU6050

  imuReady = initMPU6050();

  if (imuReady) {
    Serial.println("[OK] MPU6050");
    Serial.println("[IMU] Keep robot still and level: calibrating...");
    if (calibrateIMULevel()) {
      Serial.println("[OK] MPU6050 level calibration complete");
    } else {
      Serial.println("[WARNING] MPU6050 calibration failed");
      imuReady = false;
    }
  } else {
    Serial.println("[WARNING] MPU6050 not found");
  }

  // Servo home

  homeRobot();

  // WiFi AP

  WiFi.mode(WIFI_AP);

  WiFi.softAP(
    AP_SSID,
    AP_PASSWORD
  );

  Serial.print("[WiFi] SSID: ");
  Serial.println(AP_SSID);

  Serial.print("[WiFi] IP: ");
  Serial.println(WiFi.softAPIP());

  // Web server

  server.on("/", handleRoot);

  server.on("/cmd", handleCommand);

  server.on("/param", handleParam);

  server.on("/reset", HTTP_POST, handleResetParams);

  server.on("/status", handleStatus);

  server.begin();

  Serial.println("[OK] Web server started");

  Serial.println("Robot ready.");

}

// =================================================
// 19. Main loop
// =================================================

void loop() {

  server.handleClient();

  unsigned long now = millis();

  if (
    imuReady &&
    now - lastImuUpdate >= IMU_UPDATE_MS
  ) {

    lastImuUpdate = now;

    updateIMU();

  }

  if (
    now - lastSensorUpdate >= SENSOR_UPDATE_MS
  ) {

    lastSensorUpdate = now;

    updateUltrasonic();

  }

  updateGait();

}
