#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_VL53L0X.h>
#include <esp_system.h>
#include <math.h>
#include <ctype.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

// ESP32-S3, Arduino-ESP32 Core 3.x. PROPELLERS OFF.
// Four conventional unidirectional 50 Hz ESCs. Never drive motors directly.
// X forward, Y left, Z up; MPU mounted level in this orientation.
// This is an experimental bench controller, NOT flight-qualified firmware.
constexpr uint8_t MOTOR_PIN[4] = {5, 6, 7, 11}; // FL, FR, RR, RL
constexpr uint8_t SDA_PIN = 8, SCL_PIN = 9;
constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;
constexpr uint32_t PWM_STEPS = 1UL << PWM_BITS;
constexpr uint32_t PWM_PERIOD_US = 20000;
constexpr uint32_t IDLE_US = 1000, MAX_US = 2000;
constexpr uint32_t ARM_MS = 4000, MANUAL_MS = 10000;
constexpr uint32_t ESC_UPDATE_US = 20000;
constexpr float RAMP_PER_SEC = 0.05f; // 5 percentage points/sec

constexpr float MAX_POWER = 1.0f; // manual ESC command range
constexpr float STAB_MAX_POWER = 0.40f; // preserve original stabilization limit
constexpr float MAX_BASE = 0.30f; // 1300 us, leave mixer headroom
constexpr float CONTROL_MIN = 0.06f;
constexpr uint32_t PERIOD_US = 4000; // 250 Hz target
constexpr uint32_t LINK_TIMEOUT_MS = 1000;
constexpr uint32_t TEST_MS = 10000;
constexpr uint32_t LOG_INTERVAL_MS = 2000;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr float TILT_LIMIT = 40.0f;
constexpr float DEG = 57.2957795f;

struct Sample { float ax, ay, az, gx, gy, gz; };
Sample rawSample={}; bool rawSampleValid=false; uint32_t rawSampleAt=0; float rawTempC=0;
struct PID {
  float kp, ki, kd, limit, integral, previous;
  bool initialized;
  void reset() { integral = previous = 0; initialized = false; }
  float update(float error, float dt) {
    float derivative = initialized ? (error - previous) / dt : 0;
    previous = error; initialized = true;
    // Conditional integration; freeze when saturation would worsen.
    float candidate = constrain(integral + ki * error * dt, -limit, limit);
    float raw = kp * error + candidate + kd * derivative;
    if (fabsf(raw) <= limit || raw * error < 0) integral = candidate;
    return constrain(kp * error + integral + kd * derivative, -limit, limit);
  }
};
// Illustrative, conservative normalized-duty / (deg/s) rate gains.
// No PID gains can be validated without the actual frame and motor response.
PID rollPID  = {0.0007f, 0.0002f, 0.0f, 0.055f, 0, 0, false};
PID pitchPID = {0.0007f, 0.0002f, 0.0f, 0.055f, 0, 0, false};
PID yawPID   = {0.0005f, 0.0001f, 0.0f, 0.035f, 0, 0, false};
constexpr float ANGLE_KP = 4.0f;

enum Mode { DISARMED, ARMING, READY, MANUAL, ARMED, MOTOR_TEST, PWM_FAULT };
Mode mode = DISARMED;
bool attached[4] = {}, imuOK = false, calibrated = false;
uint8_t imuAddr = 0, imuID = 0;
float biasX = 0, biasY = 0, biasZ = 0;
float roll = 0, pitch = 0, yawRate = 0;
float targetRoll = 0, targetPitch = 0, targetYawRate = 0, throttle = 0;
float motorPower[4] = {};
uint32_t lastControl = 0, lastLink = 0, testStarted = 0, lastReport = 0;
bool telemetry = true;
uint32_t armStart=0, testDuration=TEST_MS, lastESC=0;
float requestedThrottle=0, manualPower=0;
bool benchRun=false;
// ESC readiness is elapsed time only; operator must verify arming tones.

bool wireReady = false;
char line[80]; size_t lineLen = 0; bool discardLine = false;

// Direct serial output, matching the known-good single ESC sketch.
// USB timeout is configured in setup without templates or decltype.
void logf(const char* fmt, ...) {
  char message[256]; va_list ap; va_start(ap,fmt);
  vsnprintf(message,sizeof(message),fmt,ap); va_end(ap);
  Serial.print(message);
}
void logln(const char* msg) { Serial.println(msg); }
void serviceSerialTx() {} // no availableForWrite gate
uint32_t pulseDuty(uint32_t us) { return (us*PWM_STEPS+PWM_PERIOD_US/2)/PWM_PERIOD_US; }
uint32_t pulseFor(float p) { return IDLE_US+(uint32_t)lroundf(p*(MAX_US-IDLE_US)); }

const char* modeName() {
  switch (mode) {
    case ARMING: return "ARMING";
    case READY: return "READY";
    case MANUAL: return "MANUAL";
    case ARMED: return "STABILIZED";
    case MOTOR_TEST: return "MOTOR_TEST";
    case PWM_FAULT: return "PWM_FAULT";
    default: return "DISARMED";
  }
}

void resetControl() {
  throttle = requestedThrottle = manualPower = targetRoll = targetPitch = targetYawRate = 0;
  benchRun=false;
  rollPID.reset(); pitchPID.reset(); yawPID.reset();
}

// Send idle pulse on every attached ESC, even after a channel failure.
void stopAll(const char* reason, bool fault = false) {
  bool bad = fault || mode == PWM_FAULT;
  for (int i = 0; i < 4; ++i) {
    if (attached[i] && !ledcWrite(MOTOR_PIN[i], pulseDuty(IDLE_US))) {
      ledcDetach(MOTOR_PIN[i]); attached[i] = false; bad = true;
    }
    if (!attached[i]) {
      pinMode(MOTOR_PIN[i], OUTPUT); digitalWrite(MOTOR_PIN[i], LOW);
    }
    motorPower[i] = 0;
  }
  resetControl();
  mode = bad ? PWM_FAULT : DISARMED;
  logf("[STOP] %s | %s\n", reason, modeName());
}

bool writeMotors(const float values[4]) {
  if (mode == PWM_FAULT) return false;
  for (int i = 0; i < 4; ++i) {
    if (!isfinite(values[i]) || !attached[i]) {
      stopAll("Invalid output or missing channel", true); return false;
    }
    float p = constrain(values[i], 0.0f, MAX_POWER);
    uint32_t duty = pulseDuty(pulseFor(p));
    if (!ledcWrite(MOTOR_PIN[i], duty)) {
      stopAll("LEDC write failure; disconnect battery", true); return false;
    }
    motorPower[i] = p;
  }
  return true;
}

bool regWrite(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool regRead(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t count) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) data[i] = (uint8_t)Wire.read();
  return true;
}

int16_t wordBE(const uint8_t* b) {
  return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

bool readIMU(Sample &s) {
  uint8_t b[14];
  if (!imuAddr || !regRead(imuAddr, 0x3B, b, sizeof(b))) { rawSampleValid=false; return false; }
  s.ax = wordBE(b) / 16384.0f; s.ay = wordBE(b+2) / 16384.0f;
  s.az = wordBE(b+4) / 16384.0f;
  s.gx = wordBE(b+8) / 65.5f; s.gy = wordBE(b+10) / 65.5f;
  s.gz = wordBE(b+12) / 65.5f;
  rawSample=s; rawSampleAt=millis(); rawSampleValid=true;
  rawTempC=(imuID==0x68 || imuID==0x69) ? wordBE(b+6)/340.0f+36.53f : wordBE(b+6)/333.87f+21.0f;
  return true;
}

bool initIMU() {
  calibrated = false; imuAddr = 0;
  if (!wireReady) {
    wireReady = Wire.begin(SDA_PIN, SCL_PIN, 400000);
    if (!wireReady) { logln("[IMU] Wire.begin failed"); return false; }
    Wire.setTimeOut(5);
  }
  const uint8_t addresses[] = {0x68, 0x69, 0x71};
  for (uint8_t a : addresses) {
    uint8_t id = 0;
    if (regRead(a, 0x75, &id, 1)) {
      logf("[IMU] I2C=0x%02X WHO_AM_I=0x%02X\n", a, id);
      // MPU6050 and common register-compatible MPU6500/925x IDs.
      if (id == 0x68 || id == 0x69 || id == 0x70 || id == 0x71 || id == 0x73) {
        imuAddr = a; imuID = id; break;
      }
    }
  }
  if (!imuAddr) return false;
  if (!regWrite(imuAddr, 0x6B, 0x01)) return false; // Wake; gyro clock
  delay(100);
  return regWrite(imuAddr, 0x6C, 0x00) &&
         regWrite(imuAddr, 0x1A, 0x03) && // DLPF ~44 Hz
         regWrite(imuAddr, 0x19, 0x03) && // 1 kHz / 4 = 250 Hz
         regWrite(imuAddr, 0x1B, 0x08) && // gyro +/-500 deg/s
         regWrite(imuAddr, 0x1C, 0x00);   // accel +/-2g
}

bool calibrate() {
  if (mode != DISARMED && mode != READY) return false;
  calibrated = false;
  logln("[CAL] Keep frame stationary, level, Z up. Motors OFF.");
  serviceSerialTx();
  if (!initIMU()) { imuOK = false; return false; }
  float sx=0, sy=0, sz=0, ax=0, ay=0, az=0;
  float sqx=0, sqy=0, sqz=0;
  constexpr int N = 400;
  for (int i=0; i<N; ++i) {
    Sample s;
    if (!readIMU(s)) { imuOK=false; return false; }
    float g = sqrtf(s.ax*s.ax+s.ay*s.ay+s.az*s.az);
    if (g < 0.85f || g > 1.15f || fabsf(s.gx)>20 || fabsf(s.gy)>20 || fabsf(s.gz)>20) {
      logln("[CAL] Movement detected"); return false;
    }
    sx+=s.gx; sy+=s.gy; sz+=s.gz;
    sqx+=s.gx*s.gx; sqy+=s.gy*s.gy; sqz+=s.gz*s.gz;
    ax+=s.ax; ay+=s.ay; az+=s.az;
    serviceSerialTx();
    delay(4);
  }
  biasX=sx/N; biasY=sy/N; biasZ=sz/N;
  if (sqx/N-biasX*biasX > 2.25f || sqy/N-biasY*biasY > 2.25f || sqz/N-biasZ*biasZ > 2.25f) {
    logln("[CAL] Excessive gyro variation"); return false;
  }
  roll = atan2f(ay,az)*DEG;
  pitch = atan2f(-ax,sqrtf(ay*ay+az*az))*DEG;
  logf("[CAL] Mean accel X=%+.3f Y=%+.3f Z=%+.3f g | roll=%+.1f pitch=%+.1f deg\n", ax/N, ay/N, az/N, roll, pitch);
  if (az <= 0 || fabsf(roll)>10 || fabsf(pitch)>10) {
    logln("[CAL] Frame not level or IMU upside down"); return false;
  }
  yawRate=0; imuOK=calibrated=true;
  logf("[CAL OK] gyro offsets %.3f %.3f %.3f deg/s\n",biasX,biasY,biasZ);
  return true;
}

// X mixer: positive roll = right side down; positive pitch = nose down;
// positive yaw = CCW viewed from above. M1 and M3 spin CW.
void mix(float t, float r, float p, float y, float out[4]) {
  float c[4] = {r-p+y, -r-p-y, -r+p+y, r+p-y};
  float scale=1.0f;
  // Scale corrections together, keeping collective throttle constant.
  for (int i=0;i<4;i++) {
    if (c[i]>0) scale=fminf(scale,(STAB_MAX_POWER-t)/c[i]);
    if (c[i]<0) scale=fminf(scale,t/(-c[i]));
  }
  for (int i=0;i<4;i++) out[i]=constrain(t+scale*c[i],0.0f,STAB_MAX_POWER);
  // Avoid integrator buildup when motor headroom is exhausted.
  if (scale < 0.999f) { rollPID.integral=0; pitchPID.integral=0; yawPID.integral=0; }
}

void control(float dt) {
  if (!calibrated || mode==MANUAL || mode==MOTOR_TEST || mode==ARMING) return;
  Sample s;
  if (!readIMU(s)) {
    imuOK=calibrated=false;
    if (mode==ARMED) stopAll("IMU read failure");
    else logln("[IMU] Read failure; send CAL");
    return;
  }
  float gx=s.gx-biasX, gy=s.gy-biasY, gz=s.gz-biasZ;
  float norm=sqrtf(s.ax*s.ax+s.ay*s.ay+s.az*s.az);
  float aRoll=atan2f(s.ay,s.az)*DEG;
  float aPitch=atan2f(-s.ax,sqrtf(s.ay*s.ay+s.az*s.az))*DEG;
  // Small-angle complementary filter; reject non-gravity acceleration.
  roll+=gx*dt; pitch+=gy*dt;
  if (norm>0.85f && norm<1.15f) {
    float alpha=0.5f/(0.5f+dt);
    roll=alpha*roll+(1-alpha)*aRoll;
    pitch=alpha*pitch+(1-alpha)*aPitch;
  }
  yawRate=gz;
  if (mode!=ARMED) return;
  if (requestedThrottle == 0) throttle=0;
  else throttle += constrain(requestedThrottle-throttle,-RAMP_PER_SEC*dt,RAMP_PER_SEC*dt);
  if (!isfinite(roll) || !isfinite(pitch) || fabsf(roll)>TILT_LIMIT || fabsf(pitch)>TILT_LIMIT) {
    stopAll("Tilt/attitude fault"); return;
  }
  uint32_t tick=micros();
  if (tick-lastESC < ESC_UPDATE_US) return;
  float outputDt=fminf((tick-lastESC)*0.000001f,0.04f);
  lastESC=tick;
  if (throttle < CONTROL_MIN) {
    rollPID.reset(); pitchPID.reset(); yawPID.reset();
    const float out[4]={throttle,throttle,throttle,throttle};
    writeMotors(out); return;
  }
  float desiredRollRate=constrain(ANGLE_KP*(targetRoll-roll),-80.0f,80.0f);
  float desiredPitchRate=constrain(ANGLE_KP*(targetPitch-pitch),-80.0f,80.0f);
  float r=rollPID.update(desiredRollRate-gx,outputDt);
  float p=pitchPID.update(desiredPitchRate-gy,outputDt);
  float y=yawPID.update(targetYawRate-gz,outputDt);
  float out[4]; mix(throttle,r,p,y,out); writeMotors(out);
}

// Sensor diagnostics are read-only and never feed GPS/ToF into motor control.
// Slow I2C operations and extra telemetry are allowed only at idle.
TinyGPSPlus gps;
Adafruit_VL53L0X tof;
constexpr uint8_t GPS_RX=18, GPS_TX=21, TOF_RX=16, TOF_TX=17;
bool gpsStarted=false, rawIMUEnabled=false, sensorLogs=true;
enum ToFMode { TOF_OFF, TOF_I2C, TOF_UART };
ToFMode tofMode=TOF_OFF;
bool tofSeen=false, tofValid=false;
uint16_t tofMM=0; int tofStatus=-1;
uint32_t tofAt=0, tofBytes=0, tofFrames=0, tofBad=0, tofBaud=9600;
uint32_t lastRawPoll=0, lastTofPoll=0;
uint8_t tofFrame[8]; size_t tofLen=0;

bool sensorsIdle() { return mode==DISARMED || mode==READY || mode==PWM_FAULT; }
bool ensureWire() {
  if(!wireReady) { wireReady=Wire.begin(SDA_PIN,SCL_PIN,400000); if(wireReady) Wire.setTimeOut(5); }
  return wireReady;
}
void startGPS() {
  if(!gpsStarted) { Serial2.setRxBufferSize(2048); Serial2.begin(9600,SERIAL_8N1,GPS_RX,GPS_TX); gpsStarted=true; }
  logln("[GPS] UART2 RX18 TX21 9600; waiting for NMEA");
}
void startRawIMU() {
  rawIMUEnabled=false;
  if(calibrated && imuOK) rawIMUEnabled=true;
  else { rawSampleValid=false; rawIMUEnabled=initIMU(); imuOK=false; }
  logln(rawIMUEnabled?"[IMU] raw readings enabled; CAL separately for stabilization":"[IMU] initialization failed");
}
void stopToF() {
  if(tofMode==TOF_UART) Serial1.end();
  tofMode=TOF_OFF; tofSeen=tofValid=false; tofStatus=-1; tofLen=0;
}
void startToFI2C() {
  stopToF();
  if(!ensureWire()) { logln("[TOF] I2C unavailable"); return; }
  Wire.beginTransmission(0x29);
  if(Wire.endTransmission()!=0) { logln("[TOF] no I2C device at 0x29; check module/interface"); return; }
  if(!tof.begin(0x29,false,&Wire)) { logln("[TOF] VL53L0X init failed"); return; }
  Wire.setTimeOut(5);
  tofMode=TOF_I2C; logln("[TOF] VL53L0X I2C 0x29 initialized");
}
void startToFUart(uint32_t baud) {
  stopToF(); tofBaud=baud; tofBytes=tofFrames=tofBad=0;
  Serial1.setRxBufferSize(1024); Serial1.begin(baud,SERIAL_8N1,TOF_RX,TOF_TX);
  tofMode=TOF_UART;
  const uint8_t cmd[]={0xA5,0x45,0xEA}; Serial1.write(cmd,sizeof(cmd));
  logf("[TOF] GY-53 UART1 RX16 TX17 %lu; continuous request, not saved\n",(unsigned long)baud);
}
void decodeToF(uint8_t b) {
  // Sliding 8-byte window, resynchronizes after corrupt frames.
  if(tofLen==8) { memmove(tofFrame,tofFrame+1,7); tofLen=7; }
  tofFrame[tofLen++]=b;
  if(tofLen!=8 || tofFrame[0]!=0x5A || tofFrame[1]!=0x5A || tofFrame[2]!=0x15 || tofFrame[3]!=3) return;
  uint8_t sum=0; for(int i=0;i<7;i++) sum+=tofFrame[i];
  if(sum!=tofFrame[7]) { ++tofBad; return; }
  tofMM=((uint16_t)tofFrame[4]<<8)|tofFrame[5]; tofStatus=tofFrame[6];
  tofValid=tofStatus>=0 && tofStatus<=3 && tofMM>0 && tofMM<=(tofStatus==0?2000:1200);
  tofSeen=true; tofAt=millis(); ++tofFrames; tofLen=0;
}
void serviceSensorData() {
  // Drain serial receivers continuously with bounded work per iteration.
  if(gpsStarted) for(int i=0;i<128 && Serial2.available();i++) gps.encode((char)Serial2.read());
  if(tofMode==TOF_UART) for(int i=0;i<128 && Serial1.available();i++) { ++tofBytes; decodeToF((uint8_t)Serial1.read()); }
  if(!sensorsIdle()) return;
  uint32_t now=millis();
  if(rawIMUEnabled && !calibrated && now-lastRawPoll>=100) {
    lastRawPoll=now; Sample s; if(!readIMU(s)) rawSampleValid=false;
  }
  if(tofMode==TOF_I2C && now-lastTofPoll>=250) {
    lastTofPoll=now; VL53L0X_RangingMeasurementData_t m={};
    // Deliberately idle-only: library ranging calls may block.
    VL53L0X_Error e=tof.rangingTest(&m,false);
    tofAt=millis(); tofSeen=true; tofMM=m.RangeMilliMeter; tofStatus=m.RangeStatus;
    tofValid=(e==0 && m.RangeStatus==0 && tofMM>0 && tofMM<=2000);
    if(e!=0) tofStatus=(int)e;
  }
}
void printIMUData() {
  if(!rawSampleValid || millis()-rawSampleAt>1000) { logln("[IMU DATA] NO_FRESH_SAMPLE; send IMU INIT"); return; }
  const Sample &s=rawSample;
  float ar=atan2f(s.ay,s.az)*DEG, ap=atan2f(-s.ax,sqrtf(s.ay*s.ay+s.az*s.az))*DEG;
  logf("[IMU DATA] addr=0x%02X id=0x%02X ACC_g=%+.3f,%+.3f,%+.3f GYRO_RAW_dps=%+.2f,%+.2f,%+.2f TEMP_C=%.2f\n",imuAddr,imuID,s.ax,s.ay,s.az,s.gx,s.gy,s.gz,rawTempC);
  if(calibrated && imuOK) logf("[ATTITUDE] FUSED roll=%+.2f pitch=%+.2f yawRate=%+.2f deg/s\n",roll,pitch,yawRate);
  else logf("[ATTITUDE] ACCEL_ONLY roll=%+.2f pitch=%+.2f | UNCALIBRATED; yaw angle unavailable\n",ar,ap);
}
void printGPSData() {
  if(!gpsStarted) { logln("[GPS DATA] OFF; send GPS INIT"); return; }
  bool fix=gps.location.isValid() && gps.location.age()<3000;
  logf("[GPS DATA] %s chars=%lu good=%lu bad=%lu\n",fix?"FIX":gps.charsProcessed()==0?"NO_UART_DATA":"NO_FRESH_FIX",(unsigned long)gps.charsProcessed(),(unsigned long)gps.passedChecksum(),(unsigned long)gps.failedChecksum());
  if(gps.satellites.isValid() && gps.satellites.age()<3000) logf("[GPS] satellites=%lu\n",(unsigned long)gps.satellites.value());
  if(gps.hdop.isValid() && gps.hdop.age()<3000) logf("[GPS] HDOP=%.2f\n",gps.hdop.hdop());
  if(!fix) return;
  logf("[GPS] lat=%.7f lon=%.7f age_ms=%lu\n",gps.location.lat(),gps.location.lng(),(unsigned long)gps.location.age());
  if(gps.altitude.isValid() && gps.altitude.age()<3000) logf("[GPS] MSL_alt_m=%.2f\n",gps.altitude.meters());
  if(gps.speed.isValid() && gps.speed.age()<3000) logf("[GPS] speed_kmh=%.2f\n",gps.speed.kmph());
  if(gps.course.isValid() && gps.course.age()<3000) logf("[GPS] course_deg=%.2f\n",gps.course.deg());
  if(gps.time.isValid() && gps.time.age()<3000) logf("[GPS] UTC=%02u:%02u:%02u\n",gps.time.hour(),gps.time.minute(),gps.time.second());
}
void printToFData() {
  if(tofMode==TOF_OFF) { logln("[TOF DATA] OFF; send TOF I2C or TOF UART 9600"); return; }
  bool fresh=tofSeen && millis()-tofAt<1500;
  if(fresh && tofValid) logf("[TOF DATA] %s distance=%u mm (%.1f cm) %s=%d age_ms=%lu\n",tofMode==TOF_I2C?"I2C":"UART",tofMM,tofMM/10.0f,tofMode==TOF_I2C?"range_status":"measurement_mode",tofStatus,(unsigned long)(millis()-tofAt));
  else logf("[TOF DATA] %s %s status=%d\n",tofMode==TOF_I2C?"I2C":"UART",fresh?"INVALID_RANGE":"NO_FRESH_SAMPLE",tofStatus);
  if(tofMode==TOF_UART) logf("[TOF UART] baud=%lu bytes=%lu valid_frames=%lu checksum_errors=%lu\n",(unsigned long)tofBaud,(unsigned long)tofBytes,(unsigned long)tofFrames,(unsigned long)tofBad);
}
void printSensors() { printIMUData(); printGPSData(); printToFData(); }
void scanI2C() {
  if(!ensureWire()) { logln("[I2C] init failed"); return; }
  unsigned n=0;
  for(uint8_t a=1;a<127;a++) { Wire.beginTransmission(a); if(Wire.endTransmission()==0) { logf("[I2C] ACK 0x%02X\n",a); ++n; } }
  logf("[I2C] devices=%u\n",n);
}
bool sensorCommand(const char* text) {
  bool known=!strcmp(text,"SENS INIT")||!strcmp(text,"IMU INIT")||!strcmp(text,"GPS INIT")||!strcmp(text,"SENS")||!strcmp(text,"IMU")||!strcmp(text,"GPS")||!strcmp(text,"TOF")||!strcmp(text,"TOF I2C")||!strcmp(text,"TOF UART 9600")||!strcmp(text,"TOF UART 115200")||!strcmp(text,"TOF OFF")||!strcmp(text,"SENS LOG 0")||!strcmp(text,"SENS LOG 1")||!strcmp(text,"SCAN");
  if(!known) return false;
  if(!sensorsIdle()) { logln("[SENS] STOP first; sensor diagnostics are idle-only"); return true; }
  if(!strcmp(text,"SENS INIT")) { startGPS(); startRawIMU(); }
  else if(!strcmp(text,"IMU INIT")) startRawIMU();
  else if(!strcmp(text,"GPS INIT")) startGPS();
  else if(!strcmp(text,"SENS")) printSensors();
  else if(!strcmp(text,"IMU")) printIMUData();
  else if(!strcmp(text,"GPS")) printGPSData();
  else if(!strcmp(text,"TOF")) printToFData();
  else if(!strcmp(text,"TOF I2C")) startToFI2C();
  else if(!strcmp(text,"TOF UART 9600")) startToFUart(9600);
  else if(!strcmp(text,"TOF UART 115200")) startToFUart(115200);
  else if(!strcmp(text,"TOF OFF")) { stopToF(); logln("[TOF] OFF"); }
  else if(!strcmp(text,"SENS LOG 0")) { sensorLogs=false; logln("[SENS LOG] OFF"); }
  else if(!strcmp(text,"SENS LOG 1")) { sensorLogs=true; logln("[SENS LOG] ON (idle only, 2s)"); }
  else if(!strcmp(text,"SCAN")) scanI2C();
  return true;
}

void report() {
  logf("[%lus] %s IMU=%s R=%+.1f P=%+.1f Yrate=%+.1f | target=%.1f%% actual=%.1f%% | M1=%u M2=%u M3=%u M4=%u us\n",
    (unsigned long)(millis()/1000),modeName(),calibrated&&imuOK?"OK":"NOT_READY",roll,pitch,yawRate,
    requestedThrottle*100,throttle*100,(unsigned)pulseFor(motorPower[0]),(unsigned)pulseFor(motorPower[1]),
    (unsigned)pulseFor(motorPower[2]),(unsigned)pulseFor(motorPower[3]));
}
// Read-only LEDC diagnostics; does not change motor outputs.
void reportPWM() {
  for (int i=0; i<4; ++i) {
    if (!attached[i]) { logf("[PWM] M%d NOT_ATTACHED\n", i+1); continue; }
    uint32_t f=ledcReadFreq(MOTOR_PIN[i]);
    uint32_t d=ledcRead(MOTOR_PIN[i]);
    logf("[PWM] M%d GPIO%u freq=%lu Hz duty=%lu expected=%lu reset=%d\n",
      i+1, MOTOR_PIN[i], (unsigned long)f, (unsigned long)d,
      (unsigned long)pulseDuty(pulseFor(motorPower[i])), (int)esp_reset_reason());
  }
}

void menu() {
  logln("=== QuadESC V2.2 Diagnostic | PROPELLERS OFF | newline ===");
  logln("A / ARM: idle 8 s, then READY (confirm ESC tones)");
  logln("T / 1 / 2 / 3: ALL 1150/1150/1250/1400 us (T=2s, others=10s)");
  logln("M 1 15 / ALL 15: motor or all, 0..100%, 2s");
  logln("PULSE 1000..2000: all ESCs in us, 10s; + / -: 25us steps");
  logln("UP 0.5 / DOWN 0.5: adjust manual throttle percentage points");
  logln("CAL: calibrate IMU at idle. STAB: enable stabilized mode at zero");
  logln("SET 15 0 0 0: collective 0..30%, roll/pitch +/-10deg, yaw +/-30deg/s");
  logln("BENCH 15 0 0 0: stabilized test, hard 2s limit");
  logln("K: keepalive for STAB/SET (1s timeout). STOP/S: idle/disarm; ! immediate");
  logln("D: disarm; STATUS (includes PWM readback); PING; LOG 0/1; HELP/H");
  logln("SENS INIT; IMU INIT; GPS INIT; SCAN; TOF I2C; TOF UART 9600/115200; TOF OFF");
  logln("SENS; IMU; GPS; TOF; SENS LOG 0/1 (diagnostics at idle only)");
}
bool idleReady() { return mode==READY || mode==MANUAL || mode==MOTOR_TEST; }
void startArm() {
  if (mode==PWM_FAULT) return;
  stopAll("Arming"); if(mode==PWM_FAULT) return;
  mode=ARMING; armStart=millis(); logln("[ARMING] 1000us for 4 seconds");
}
void testMotors(int idx,float pct,uint32_t duration,bool manual) {
  if(!idleReady() || idx<0 || idx>4 || !isfinite(pct) || pct<0 || pct>100) {
    logln("[REJECT] Need READY (A, wait 8s); power 0..100"); return;
  }
  float out[4]={0,0,0,0};
  for(int i=0;i<4;i++) if(idx==0 || idx==i+1) out[i]=pct/100;
  mode=manual?MANUAL:MOTOR_TEST; manualPower=idx==0?pct/100:0;
  requestedThrottle=throttle=manualPower; testStarted=millis(); testDuration=duration;
  if(writeMotors(out)) logf("[TEST] motor=%d pulse=%u us duration=%lu ms\n",idx,(unsigned)pulseFor(pct/100),(unsigned long)duration);
}
void finishTest() {
  const float zero[4]={0,0,0,0};
  if(writeMotors(zero)) {resetControl();mode=READY;logln("[READY] Test ended; all ESCs idle");}
}
bool canStab() {return mode==READY && imuOK && calibrated && fabsf(roll)<=10 && fabsf(pitch)<=10;}
void command(char* text) {
  while(isspace((unsigned char)*text)) ++text;
  size_t n=strlen(text);
  while(n && isspace((unsigned char)text[n-1])) text[--n]=0;
  for(size_t i=0;i<n;i++) text[i]=(char)toupper((unsigned char)text[i]);
  if(!n) return;
  if(!strcmp(text,"STOP")||!strcmp(text,"S")||!strcmp(text,"D")) {stopAll("Manual stop/disarm");return;}
  if(!strcmp(text,"HELP")||!strcmp(text,"H")){menu();return;}
  if(!strcmp(text,"STATUS")){report();reportPWM();return;}
  if(!strcmp(text,"PING")){logln("PONG");return;}
  if(!strcmp(text,"LOG 0")){telemetry=false;logln("[LOG] OFF");return;}
  if(!strcmp(text,"LOG 1")){telemetry=true;lastReport=millis();logln("[LOG] ON 2000ms");return;}
  if(sensorCommand(text)) return;
  if(mode==PWM_FAULT){logln("[FAULT] Disconnect battery and reset");return;}
  if(!strcmp(text,"A")||!strcmp(text,"ARM")){startArm();return;}
  if(!strcmp(text,"CAL")) {
    if(mode!=DISARMED && mode!=READY){logln("[REJECT] STOP first");return;}
    imuOK=calibrate();lastControl=micros();
    if(!imuOK) logln("[CAL FAILED] Check IMU wiring/orientation");
    return;
  }
  if(!strcmp(text,"STAB")) {
    if(!canStab()){logln("[REJECT] Need READY, CAL and level IMU");return;}
    resetControl();mode=ARMED;lastLink=millis();lastESC=micros();logln("[STAB] zero throttle; SET/K within 1s");return;
  }
  if(!strcmp(text,"K")){if(mode==ARMED && !benchRun)lastLink=millis();return;}
  if(n==1 && strchr("T123+-",text[0])) {
    float p=0;uint32_t d=MANUAL_MS;
    switch(text[0]){
      case 'T':p=15;d=TEST_MS;break;case '1':p=15;break;case '2':p=25;break;case '3':p=40;break;
      case '+':p=fminf(100,manualPower*100+2.5f);break;
      case '-':p=fmaxf(0,manualPower*100-2.5f);break;
    }
    testMotors(0,p,d,true);return;
  }
  float t,r,p,y;int idx;char extra;
  bool bench=sscanf(text,"BENCH %f %f %f %f %c",&t,&r,&p,&y,&extra)==4;
  if(bench || sscanf(text,"SET %f %f %f %f %c",&t,&r,&p,&y,&extra)==4){
    if((bench?!canStab():(mode!=ARMED || benchRun)) || !isfinite(t)||!isfinite(r)||!isfinite(p)||!isfinite(y)||t<0||t>30||fabsf(r)>10||fabsf(p)>10||fabsf(y)>30){logln("[REJECT] Need STAB or READY+CAL for BENCH; invalid limits");return;}
    if(bench){resetControl();mode=ARMED;benchRun=true;testStarted=millis();lastESC=micros();}
    requestedThrottle=t/100;targetRoll=r;targetPitch=p;targetYawRate=y;lastLink=millis();
    if(t==0){const float zero[4]={0,0,0,0};throttle=0;writeMotors(zero);}
    return;
  }
  if(sscanf(text,"M %d %f %c",&idx,&t,&extra)==2 && idx>=1 && idx<=4){testMotors(idx,t,TEST_MS,false);return;}
  if(sscanf(text,"ALL %f %c",&t,&extra)==1){testMotors(0,t,TEST_MS,false);return;}
  if(sscanf(text,"PULSE %f %c",&t,&extra)==1 && isfinite(t) && t>=1000 && t<=MAX_US){testMotors(0,(t-1000)/10,MANUAL_MS,true);return;}
  bool up=sscanf(text,"UP %f %c",&t,&extra)==1;
  if(up || sscanf(text,"DOWN %f %c",&t,&extra)==1){
    if(!isfinite(t)||t<=0||t>5){logln("[REJECT] Step 0..5 percentage points");return;}
    testMotors(0,constrain(manualPower*100+(up?t:-t),0.0f,100.0f),MANUAL_MS,true);return;
  }
  logln("[REJECT] Unknown/invalid command. Send HELP.");
}
void readSerial(){
  for(int i=0;i<64 && Serial.available();i++){
    char c=(char)Serial.read();
    if(c=='!' ){stopAll("Emergency !");lineLen=0;discardLine=true;}
    else if(c=='\r'||c=='\n'){if(!discardLine&&lineLen){line[lineLen]=0;command(line);}lineLen=0;discardLine=false;}
    else if(!discardLine){if(lineLen<sizeof(line)-1)line[lineLen++]=c;else{lineLen=0;discardLine=true;stopAll("Serial line overflow");}}
  }
}

#include "Telemetry.h"
void setup(){
  Serial.begin(SERIAL_BAUD);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(5);
#endif
  for(uint8_t pin:MOTOR_PIN){pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
  for(int i=0;i<4;i++){
    attached[i]=ledcAttach(MOTOR_PIN[i],PWM_HZ,PWM_BITS);
    if(!attached[i]||!ledcWrite(MOTOR_PIN[i],pulseDuty(IDLE_US))){stopAll("PWM initialization failure",true);return;}
  }
  delay(300);
  logln("[BOOT] QuadESC V2.2 Diagnostic | 50 Hz / 14 bits / 1000 us idle");
  esp_reset_reason_t resetReason = esp_reset_reason();
  logf("[BOOT] Reset reason=%d%s\n", (int)resetReason,
       resetReason == ESP_RST_BROWNOUT ? " (BROWNOUT) - inspect power supply" : "");
  bool validPWM = true;
  for(int i=0;i<4;i++) {
    uint32_t freq = ledcReadFreq(MOTOR_PIN[i]);
    uint32_t duty = ledcRead(MOTOR_PIN[i]);
    bool ok = freq == PWM_HZ && duty == pulseDuty(IDLE_US);
    logf("[PWM %s] M%d GPIO%u freq=%lu duty=%lu\n",ok?"OK":"FAULT",i+1,MOTOR_PIN[i],(unsigned long)freq,(unsigned long)duty);
    validPWM = validPWM && ok;
  }
  if (!validPWM) {stopAll("PWM readback mismatch; verify signals", true); return;}
  logln("[READY FOR COMMANDS] Connect ESC battery; A then wait for tones. HELP for commands.");
  lastControl=micros();lastReport=millis();
  telemetryBegin();
}
void loop(){
  uint32_t now=millis();
  if(mode==ARMING && now-armStart>=ARM_MS){mode=READY;logln("[READY] Arming delay elapsed; confirm all ESC tones");}
  if(mode==ARMED && (benchRun ? now-testStarted>=TEST_MS : now-lastLink>=LINK_TIMEOUT_MS))stopAll("Stabilization timeout");
  if((mode==MANUAL || mode==MOTOR_TEST) && now-testStarted>=testDuration)finishTest();
  uint32_t us=micros(),elapsed=us-lastControl;
  if(elapsed>=PERIOD_US){lastControl=us;if(elapsed>20000 && mode==ARMED)stopAll("Control-loop deadline missed");control(fminf(elapsed*0.000001f,0.020f));}
  readSerial();
  serviceSensorData();
  telemetryTick();
  if(telemetry && millis()-lastReport>=LOG_INTERVAL_MS){lastReport=millis();report();if(sensorLogs && sensorsIdle() && (gpsStarted || rawIMUEnabled || tofMode!=TOF_OFF || calibrated)) printSensors();}
  delay(1);
}