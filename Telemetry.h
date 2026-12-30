#pragma once
#include <WiFi.h>
#include <WiFiUdp.h>
// Include after existing sensor declarations/functions. Bench, idle-only.
static WiFiUDP teleUdp;
static bool teleStarted=false;
static uint32_t teleLast=0, teleSeq=0;
static void telemetryBegin(){
  WiFi.mode(WIFI_AP);
  teleStarted=WiFi.softAP("DroneTelemetry", "BenchOnly2026");
  if(teleStarted) teleUdp.begin(5006);
}
static String teleNum(bool valid,double v,int digits=3){return valid && isfinite(v)?String(v,digits):String("null");}
static void telemetryTick(){
  if(!teleStarted || !sensorsIdle() || mode==PWM_FAULT) return;
  uint32_t now=millis(); if(now-teleLast<100) return; teleLast=now;
  bool i=rawSampleValid && now-rawSampleAt<500;
  bool g=gpsStarted && gps.location.isValid() && gps.location.age()<3000;
  bool t=tofSeen && tofValid && now-tofAt<1500;
  const Sample &s=rawSample;
  String j; j.reserve(900);
  j="{\"schema\":1,\"seq\":"+String(teleSeq++)+",\"ms\":"+String(now);
  j+=",\"imu_valid\":"+String(i?"true":"false");
  j+=",\"ax\":"+teleNum(i,s.ax)+",\"ay\":"+teleNum(i,s.ay)+",\"az\":"+teleNum(i,s.az);
  j+=",\"gx\":"+teleNum(i,s.gx)+",\"gy\":"+teleNum(i,s.gy)+",\"gz\":"+teleNum(i,s.gz);
  j+=",\"temp_c\":"+teleNum(i,rawTempC);
  j+=",\"roll\":"+teleNum(i,atan2f(s.ay,s.az)*DEG)+",\"pitch\":"+teleNum(i,atan2f(-s.ax,sqrtf(s.ay*s.ay+s.az*s.az))*DEG);
  j+=",\"yaw\":null,\"gps_fix\":"+String(g?"true":"false");
  j+=",\"lat\":"+teleNum(g,gps.location.lat(),7)+",\"lon\":"+teleNum(g,gps.location.lng(),7);
  j+=",\"alt_m\":"+teleNum(g && gps.altitude.isValid() && gps.altitude.age()<3000,gps.altitude.meters());
  j+=",\"speed_kmh\":"+teleNum(g && gps.speed.isValid() && gps.speed.age()<3000,gps.speed.kmph());
  j+=",\"satellites\":"+teleNum(gpsStarted && gps.satellites.isValid() && gps.satellites.age()<3000,gps.satellites.value(),0);
  j+=",\"tof_mm\":"+teleNum(t,tofMM,0)+"}";
  int started = teleUdp.beginPacket(IPAddress(192,168,4,255),5008);
  size_t bytes = teleUdp.print(j);
  int result = teleUdp.endPacket();

  Serial.printf("[UDP] Start=%d | Result=%d | Bytes=%u | Clients=%d\n",
              started, result, (unsigned)bytes, WiFi.softAPgetStationNum());
}
