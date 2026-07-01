#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <TMCStepper.h>
#include <MPU9250.h>
#include <MadgwickAHRS.h>
#include <esp_now.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <FastLED.h>
#include "pins_r3.h"
#include "packets.h"
#include "espnow_receive.h"

void balanceTask(void *param);

#define WIFI_SSID         "CellusTuner"
#define WIFI_PASS         "cellus123"
#define FILTER_SETTLE_MS  1000

uint8_t bridgeMAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

float Kp = 150.0f, Ki = 0.0f, Kd = 3.5f;
float Kp_vel = 0.04f, Ki_vel = 0.001f;
float maxTiltAdjust = 15.0f, targetAngle = 0.0f, integralLimit = 500.0f;
float gyroLpf = 0.3f, tipAngle = 45.0f, errorScaleFactor = 0.02f;
int maxSpeed = 5000, minStep = 0;

#include "webpage.h"

enum RobotState { STATE_BALANCING = 0, STATE_RUNNING = 1, STATE_TIPPING = 5 };
enum PIDMode { PID_GO = 0, PID_STAY = 1 };

volatile RobotState robotState = STATE_BALANCING;
volatile PIDMode pidMode = PID_GO;
volatile int32_t stepCountL = 0, stepCountR = 0;
volatile int cmdLeft = 0, cmdRight = 0;
volatile int speedOffsetFwd = 0, speedOffsetTurn = 0;
volatile bool hasRemoteCmd = false;
volatile uint32_t lastCmdMs = 0;
volatile uint8_t currentLedEffect = 0;
volatile float posX = 0, posY = 0, posHeading = 0;

// ESP-NOW Debug Variables
volatile uint32_t espNowPacketCount = 0;
volatile int16_t lastEspNowFwd = 0;
volatile int16_t lastEspNowTurn = 0;
volatile uint32_t lastEspNowMs = 0;

float pidIntegral = 0, balanceOutput = 0, pitch = 0;
float filteredSpeed = 0.0f, posIntegral = 0.0f, smoothGyro = 0.0f;

MPU9250 mpu;
Madgwick filter;
HardwareSerial motorSerial1(1);
HardwareSerial motorSerial2(2);
TMC2209Stepper driver1(&motorSerial1, R_SENSE, 0b00);
TMC2209Stepper driver2(&motorSerial2, R_SENSE, 0b00);

U8G2_SH1106_128X64_NONAME_F_SW_I2C leftEye(U8G2_R0, LEFT_EYE_SCL, LEFT_EYE_SDA, U8X8_PIN_NONE);
U8G2_SH1106_128X64_NONAME_F_SW_I2C rightEye(U8G2_R0, RIGHT_EYE_SCL, RIGHT_EYE_SDA, U8X8_PIN_NONE);

CRGB leds[NUM_LEDS];
AsyncWebServer httpServer(80);
Preferences prefs;

#define LOG_MSG_LEN 96
QueueHandle_t logQueue;

static inline void logMsg(const char *msg) {
  char buf[LOG_MSG_LEN];
  strncpy(buf, msg, LOG_MSG_LEN - 1);
  buf[LOG_MSG_LEN - 1] = '\0';
  xQueueSend(logQueue, buf, 0);
}

void enableMotors(bool en) {
  digitalWrite(EN1_PIN, en ? LOW : HIGH);
  digitalWrite(EN2_PIN, en ? LOW : HIGH);
}

static inline int applyDeadband(int val) {
  if (minStep == 0 || val == 0) return val;
  if (val > 0 && val < minStep) return minStep;
  if (val < 0 && val > -minStep) return -minStep;
  return val;
}

void loadPrefs() {
  prefs.begin("cellus", true);
  Kp = prefs.getFloat("kp", Kp);
  Ki = prefs.getFloat("ki", Ki);
  Kd = prefs.getFloat("kd", Kd);
  targetAngle = prefs.getFloat("angle", targetAngle);
  gyroLpf = prefs.getFloat("lpf", gyroLpf);
  integralLimit = prefs.getFloat("il", integralLimit);
  tipAngle = prefs.getFloat("ta", tipAngle);
  maxSpeed = prefs.getInt("ms", maxSpeed);
  minStep = prefs.getInt("mn", minStep);
  Kp_vel = prefs.getFloat("kpv", Kp_vel);
  Ki_vel = prefs.getFloat("kiv", Ki_vel);
  prefs.end();
}

void savePrefs() {
  prefs.begin("cellus", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("angle", targetAngle);
  prefs.putFloat("lpf", gyroLpf);
  prefs.putFloat("il", integralLimit);
  prefs.putFloat("ta", tipAngle);
  prefs.putInt("ms", maxSpeed);
  prefs.putInt("mn", minStep);
  prefs.putFloat("kpv", Kp_vel);
  prefs.putFloat("kiv", Ki_vel);
  prefs.end();
  logMsg("PID prefs saved.");
}

void sendTelemetry() {
  TelemetryPacket pkt;
  pkt.robotID = MY_ROBOT_ID;
  pkt.pitch = pitch;
  pkt.accelAngle = pitch;
  pkt.balanceOutput = balanceOutput;
  pkt.x = posX;
  pkt.y = posY;
  pkt.heading = posHeading;
  pkt.batteryVoltage = 0.0f;
  pkt.motorSpeedL = (int16_t)cmdLeft;
  pkt.motorSpeedR = (int16_t)cmdRight;
  pkt.state = (uint8_t)robotState;
  esp_now_send(bridgeMAC, (uint8_t*)&pkt, sizeof(pkt));
}

void drawEye(U8G2 &d, int px, int py, bool blink, bool alert) {
  d.clearBuffer();
  d.setDisplayRotation(U8G2_R1);
  if (blink) {
    d.drawHLine(31, 24, 80);
    d.drawHLine(32, 24, 80);
    d.drawHLine(33, 24, 80);
  } else if (alert) {
    d.drawCircle(32, 64, 30);
    d.drawHLine(3, 34, 60);
    d.drawHLine(61, 34, 60);
    d.drawDisc(32+py, 64-px, 10);
    d.setDrawColor(0);
    d.drawDisc(32+py, 64-px, 5);
    d.setDrawColor(1);
  } else {
    d.drawCircle(32, 64, 28);
    d.drawDisc(32+py, 64-px, 14);
    d.setDrawColor(0);
    d.drawDisc(32+py, 64-px, 7);
    d.setDrawColor(1);
    d.drawDisc(32+py+4, 64-px-4, 3);
  }
  d.sendBuffer();
  d.setDisplayRotation(U8G2_R0);
}

void applyLedEffect(uint8_t effect, uint32_t nowMs) {
  if (robotState == STATE_TIPPING) {
    fill_solid(leds, NUM_LEDS, CRGB::Red);
    FastLED.show();
    return;
  }
  
  static uint32_t lastEffectUpdate = 0;
  static uint8_t effectStep = 0;
  
  // Update effects at 30Hz
  if (nowMs - lastEffectUpdate < 33) return;
  lastEffectUpdate = nowMs;
  effectStep++;
  
  switch (effect) {
    case 0:  // Balance-based (default)
      {
        float errorFromTarget = pitch - targetAngle;
        if (abs(errorFromTarget) < 3.0f) fill_solid(leds, NUM_LEDS, CRGB::Green);
        else if (abs(errorFromTarget) < 8.0f) fill_solid(leds, NUM_LEDS, CRGB::Yellow);
        else fill_solid(leds, NUM_LEDS, CRGB::Orange);
      }
      break;
    
    case 1:  // Rainbow cycle
      for (int i = 0; i < NUM_LEDS; i++) {
        uint8_t hue = (effectStep * 3 + i * 5) % 255;
        leds[i] = CHSV(hue, 255, 200);
      }
      break;
    
    case 2:  // Solid color (robot ID based)
      {
        CRGB colors[] = {CRGB::Purple, CRGB::Blue, CRGB::Red, CRGB::Green};
        uint8_t idx = MY_ROBOT_ID - 1;
        if (idx > 3) idx = 0;
        fill_solid(leds, NUM_LEDS, colors[idx]);
      }
      break;
    
    case 3:  // Pulse (brightness oscillates)
      {
        uint8_t brightness = (sin8(effectStep * 8) / 2) + 64;
        CRGB color = CRGB::White;
        for (int i = 0; i < NUM_LEDS; i++) {
          leds[i] = color;
          leds[i].nscale8(brightness);
        }
      }
      break;
    
    case 4:  // Sparkle (random twinkling)
      {
        // Fade all LEDs
        for (int i = 0; i < NUM_LEDS; i++) {
          leds[i].nscale8(200);
        }
        // Random sparkle
        if (random(100) < 30) {
          int idx = random(NUM_LEDS);
          leds[idx] = CHSV(random(255), 255, 255);
        }
      }
      break;
    
    case 255:  // Beat flash (one-shot)
      {
        static uint32_t flashStart = 0;
        static bool flashing = false;
        
        if (!flashing) {
          flashStart = nowMs;
          flashing = true;
        }
        
        if (nowMs - flashStart < 100) {
          // Flash white for 100ms
          fill_solid(leds, NUM_LEDS, CRGB::White);
        } else {
          // Return to default
          flashing = false;
          float errorFromTarget = pitch - targetAngle;
          if (abs(errorFromTarget) < 3.0f) fill_solid(leds, NUM_LEDS, CRGB::Green);
          else if (abs(errorFromTarget) < 8.0f) fill_solid(leds, NUM_LEDS, CRGB::Yellow);
          else fill_solid(leds, NUM_LEDS, CRGB::Orange);
        }
      }
      break;
    
    default:  // Unknown effect, turn off
      fill_solid(leds, NUM_LEDS, CRGB::Black);
      break;
  }
  
  FastLED.show();
}

void displayTask(void *param) {
  uint32_t lastEye = 0, lastLED = 0, lastBlink = 0, blinkStart = 0;
  uint32_t blinkInterval = 4000;
  bool blinking = false;
  float pupilX = 0, pupilY = 0, targetPX = 0, targetPY = 0;
  
  while (true) {
    uint32_t now = millis();
    if (now - lastEye >= 50) {
      lastEye = now;
      if (abs(balanceOutput) > 150) {
        targetPX = constrain(balanceOutput / 100.0f * 10.0f, -10.0f, 10.0f);
        targetPY = 0;
      } else {
        targetPX = random(-5, 5);
        targetPY = random(-3, 3);
      }
      pupilX += (targetPX - pupilX) * 0.15f;
      pupilY += (targetPY - pupilY) * 0.15f;
      
      if (!blinking && now - lastBlink > blinkInterval) {
        blinking = true;
        blinkStart = now;
        blinkInterval = random(3000, 6000);
      }
      if (blinking && now - blinkStart > 120) {
        blinking = false;
        lastBlink = now;
      }
      
      drawEye(leftEye, (int)pupilX, (int)pupilY, blinking, (robotState == STATE_RUNNING));
      drawEye(rightEye, (int)-pupilX, (int)pupilY, blinking, (robotState == STATE_RUNNING));
    }
    if (now - lastLED >= 50) {
      lastLED = now;
      applyLedEffect(currentLedEffect, now);
    }
    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

void commsTask(void *param) {
  uint32_t lastTelemetry = 0;
  while (true) {
    uint32_t now = millis();
    if (now - lastTelemetry >= 200) {
      lastTelemetry = now;
      sendTelemetry();
    }
    if (hasRemoteCmd && (now - lastCmdMs) > 1300) {
      speedOffsetFwd = 0;
      speedOffsetTurn = 0;
      hasRemoteCmd = false;
    }
    vTaskDelay(2 / portTICK_PERIOD_MS);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== CELLUS ROBOT — INITIALIZING ===");
  logQueue = xQueueCreate(20, LOG_MSG_LEN);
  
  pinMode(BOOT_BUTTON, INPUT_PULLUP);
  pinMode(STEP1_PIN, OUTPUT);
  pinMode(DIR1_PIN, OUTPUT);
  pinMode(EN1_PIN, OUTPUT);
  pinMode(STEP2_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(EN2_PIN, OUTPUT);
  enableMotors(false);
  
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setBrightness(20);
  fill_solid(leds, NUM_LEDS, CRGB::Blue);
  FastLED.show();
  
  loadPrefs();
  
  Wire.end();
  delay(50);
  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(400000);
  
  if (!mpu.setup(MPU9250_ADDR)) {
    Serial.println("ERROR: MPU9250 connection failed!");
    while (1) {
      fill_solid(leds, NUM_LEDS, CRGB::Red);
      FastLED.show();
      delay(100);
    }
  }
  
  Serial.println("Calibrating... keep still.");
  mpu.calibrateAccelGyro();
  filter.begin(200);
  
  Serial.println("Warming up filter...");
  uint32_t warmupStart = millis();
  while (millis() - warmupStart < FILTER_SETTLE_MS) {
    if (mpu.update()) {
      filter.updateIMU(mpu.getGyroX(), mpu.getGyroY(), mpu.getGyroZ(),
                       mpu.getAccX(), mpu.getAccY(), mpu.getAccZ());
      pitch = filter.getPitch();
    }
    delay(5);
  }
  Serial.printf("Filter ready. Initial Pitch = %.2f°\n", pitch);
  
  motorSerial1.begin(115200, SERIAL_8N1, DUMMY_RX, UART1_TX);
  motorSerial2.begin(115200, SERIAL_8N1, DUMMY_RX, UART2_TX);
  
  driver1.begin();
  driver1.I_scale_analog(false);
  driver1.internal_Rsense(false);
  driver1.toff(4);
  driver1.blank_time(24);
  driver1.rms_current(1400);
  driver1.microsteps(MICROSTEPS);
  driver1.pwm_autoscale(false);
  driver1.en_spreadCycle(true);
  
  driver2.begin();
  driver2.I_scale_analog(false);
  driver2.internal_Rsense(false);
  driver2.toff(4);
  driver2.blank_time(24);
  driver2.rms_current(1400);
  driver2.microsteps(MICROSTEPS);
  driver2.pwm_autoscale(false);
  driver2.en_spreadCycle(true);
  
  enableMotors(true);
  leftEye.begin();
  rightEye.begin();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS, 1);
  
  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW init failed!");
    while (1) delay(1000);
  }
  
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, bridgeMAC, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
  }
  
  esp_now_register_recv_cb(onEspNowRecv);
  Serial.println("ESP-NOW initialized on Channel 1");
  
  // Web Server
  httpServer.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send(200, "text/html", buildPage());
  });
  
  httpServer.on("/set", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (req->hasParam("kp")) Kp = req->getParam("kp")->value().toFloat();
    if (req->hasParam("kd")) Kd = req->getParam("kd")->value().toFloat();
    if (req->hasParam("ki")) Ki = req->getParam("ki")->value().toFloat();
    if (req->hasParam("angle")) targetAngle = req->getParam("angle")->value().toFloat();
    if (req->hasParam("lpf")) gyroLpf = req->getParam("lpf")->value().toFloat();
    if (req->hasParam("il")) integralLimit = req->getParam("il")->value().toFloat();
    if (req->hasParam("ta")) tipAngle = req->getParam("ta")->value().toFloat();
    if (req->hasParam("ms")) maxSpeed = req->getParam("ms")->value().toInt();
    if (req->hasParam("mn")) minStep = req->getParam("mn")->value().toInt();
    if (req->hasParam("kpv")) Kp_vel = req->getParam("kpv")->value().toFloat();
    if (req->hasParam("kiv")) Ki_vel = req->getParam("kiv")->value().toFloat();
    savePrefs();
    req->send(200, "text/plain", "OK");
  });
  
  httpServer.on("/steer", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (req->hasParam("fwd")) speedOffsetFwd = req->getParam("fwd")->value().toInt();
    if (req->hasParam("turn")) speedOffsetTurn = req->getParam("turn")->value().toInt();
    hasRemoteCmd = true;
    lastCmdMs = millis();
    req->send(200, "text/plain", "OK");
  });
  
  httpServer.on("/status", HTTP_GET, [](AsyncWebServerRequest *req) {
    String modeStr = (pidMode == PID_GO) ? "PID_GO" : "PID_STAY";
    uint32_t timeSince = (millis() - lastEspNowMs) / 1000;
    String json = "{\"pitch\":" + String(pitch, 2) +
                  ",\"pid\":" + String(balanceOutput, 0) +
                  ",\"state\":" + String(robotState) +
                  ",\"mode\":\"" + modeStr + "\"" +
                  ",\"cmdL\":" + String(cmdLeft) +
                  ",\"cmdR\":" + String(cmdRight) +
                  ",\"espNowPkts\":" + String(espNowPacketCount) +
                  ",\"espNowFwd\":" + String(lastEspNowFwd) +
                  ",\"espNowTurn\":" + String(lastEspNowTurn) +
                  ",\"espNowSec\":" + String(timeSince) + "}";
    req->send(200, "application/json", json);
  });
  
  httpServer.on("/resetpid", HTTP_GET, [](AsyncWebServerRequest *req) {
    pidIntegral = 0;
    posIntegral = 0;
    req->send(200, "text/plain", "OK");
  });
  
  httpServer.on("/save", HTTP_GET, [](AsyncWebServerRequest *req) {
    savePrefs();
    req->send(200, "text/plain", "Saved");
  });
  
  httpServer.on("/defaults", HTTP_GET, [](AsyncWebServerRequest *req) {
    Kp = 150.0f; Ki = 0.0f; Kd = 3.5f;
    Kp_vel = 0.0f; Ki_vel = 0.0f;
    targetAngle = 0.0f; gyroLpf = 0.3f; integralLimit = 500.0f;
    tipAngle = 45.0f; maxSpeed = 5000; minStep = 0;
    savePrefs();
    req->send(200, "text/plain", "Defaults loaded");
  });
  
  httpServer.begin();
  
  esp_task_wdt_config_t wdt = {
    .timeout_ms = 10000,
    .idle_core_mask = 0,
    .trigger_panic = false
  };
  esp_task_wdt_reconfigure(&wdt);
  
  xTaskCreatePinnedToCore(balanceTask, "Balance", 8192, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(displayTask, "Display", 6144, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(commsTask, "Comms", 4096, NULL, 1, NULL, 0);
  
  Serial.println("All systems running.");
}

void loop() {
  char logBuf[LOG_MSG_LEN];
  while (xQueueReceive(logQueue, logBuf, 0) == pdTRUE) {
    Serial.println(logBuf);
  }
  
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.printf("Pitch:%+.2f PID:%+.0f L:%+d R:%+d Fwd:%d Turn:%d\n",
                  pitch, balanceOutput, cmdLeft, cmdRight,
                  speedOffsetFwd, speedOffsetTurn);
  }
  delay(10);
}

// BALANCING TASK
void balanceTask(void *param) {
  esp_task_wdt_add(NULL);
  const int64_t IMU_INTERVAL_US = 5000;
  int64_t nextLoopUs = esp_timer_get_time() + IMU_INTERVAL_US;
  static float smoothTargetAngle = targetAngle;
  
  while (true) {
    int64_t nowUs = esp_timer_get_time();
    int64_t delayUs = nextLoopUs - nowUs;
    if (delayUs > 0) {
      if (delayUs > 1000) delay(delayUs / 1000);
      else ets_delay_us(delayUs);
    }
    nextLoopUs += IMU_INTERVAL_US;
    esp_task_wdt_reset();
    
    if (!mpu.update()) continue;
    
    filter.updateIMU(mpu.getGyroX(), mpu.getGyroY(), mpu.getGyroZ(),
                     mpu.getAccX(), mpu.getAccY(), mpu.getAccZ());
    pitch = filter.getPitch();
    
    float rawGyro = mpu.getGyroX();
    smoothGyro = (gyroLpf * smoothGyro) + ((1.0f - gyroLpf) * rawGyro);
    
    // TIPPING DETECTION
    if (abs(pitch) > tipAngle) {
      if (robotState != STATE_TIPPING) {
        robotState = STATE_TIPPING;
        
        driver1.VACTUAL(0);
        driver2.VACTUAL(0);
        delay(10);
        
        enableMotors(false);
        
        pidIntegral = 0;
        posIntegral = 0;
        filteredSpeed = 0;
        cmdLeft = 0;
        cmdRight = 0;
        smoothTargetAngle = targetAngle;
        smoothGyro = 0;
      }
      continue;
    }

    // RECOVERY FROM TIPPING
    if (robotState == STATE_TIPPING && abs(pitch) < 5.0f) {
      robotState = STATE_BALANCING;
      
      cmdLeft = 0;
      cmdRight = 0;
      filteredSpeed = 0;
      smoothTargetAngle = targetAngle;
      pidIntegral = 0;
      posIntegral = 0;
      
      enableMotors(true);
      delay(50);
    }
    
    filteredSpeed = (0.90f * filteredSpeed) + (0.10f * balanceOutput);
    
    float targetVelocity = speedOffsetFwd * 1.5f;
    float velocityError = targetVelocity - filteredSpeed;
    float tiltProp = Kp_vel * velocityError;
    
    if (abs(tiltProp) < (maxTiltAdjust * 0.8f)) {
      posIntegral += velocityError;
    }
    posIntegral = constrain(posIntegral, -5000.0f, 5000.0f);
    
    float tiltAdjust = tiltProp + (Ki_vel * posIntegral);
    tiltAdjust = constrain(tiltAdjust, -maxTiltAdjust, maxTiltAdjust);
    
    float desiredTargetAngle = targetAngle + tiltAdjust;
    smoothTargetAngle += (desiredTargetAngle - smoothTargetAngle) * 0.15f;
    
    float pidError = pitch - smoothTargetAngle;
    
    if (Ki > 0.0f) {
      pidIntegral += pidError * 0.005f;
      pidIntegral = constrain(pidIntegral, -integralLimit, integralLimit);
    }
    
    balanceOutput = (Kp * pidError) + (Ki * pidIntegral) + (Kd * smoothGyro);
    float errorScale = 1.0f + (abs(pidError) * errorScaleFactor);
    
    int rawLeft = (int)constrain((balanceOutput * errorScale) + speedOffsetTurn, -maxSpeed, maxSpeed);
    int rawRight = (int)constrain((balanceOutput * errorScale) - speedOffsetTurn, -maxSpeed, maxSpeed);
    
    int targetLeft = applyDeadband(rawLeft);
    int targetRight = applyDeadband(rawRight);
    
    cmdLeft = ((cmdLeft * 3) + targetLeft) >> 2;
    cmdRight = ((cmdRight * 3) + targetRight) >> 2;
    
    if (robotState != STATE_TIPPING) {
      driver1.shaft(cmdLeft < 0);
      driver2.shaft(cmdRight >= 0);
      driver1.VACTUAL(abs(cmdLeft));
      driver2.VACTUAL(abs(cmdRight));
    }
  }
}