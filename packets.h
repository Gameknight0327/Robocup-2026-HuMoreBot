#pragma once
#include <stdint.h>

// ================================================================
//  PACKETS.H — Shared ESP-NOW data structures
//  Used by both ESP32-S3 robots and ESP32-C3 bridge
// ================================================================

// Sent by ESP32-C3 bridge → all robots (position from RPi camera)
struct PositionPacket {
  uint8_t  robotID;
  float    x;           // metres from stage corner
  float    y;
  float    heading;     // degrees
  uint32_t timestamp;   // milliseconds
};

// Sent by RPi choreography orchestrator → bridge → robots
struct CommandPacket {
  uint8_t  packetType;  // 0xCC identifier
  uint8_t  robotID;     // 0xFF = broadcast all
  int16_t  fwdSpeed;    // steps/sec offset
  int16_t  turnSpeed;   // steps/sec differential
  uint8_t  ledEffect;
};

// Sent by Dashboard → Bridge → Robot for live tuning
struct TuningPacket {
  uint8_t  packetType;   // 0xDD identifier
  uint8_t  robotID;
  float    Kp;
  float    Ki;
  float    Kd;
  float    targetAngle;  // balance offset
  int16_t  maxSpeed;
  uint8_t  saveToMcu;    // 1 = persist to Preferences
};

// Sent by each robot → ESP32-C3 bridge → RPi telemetry
struct TelemetryPacket {
  uint8_t  robotID;
  float    pitch;
  float    accelAngle;
  float    balanceOutput;
  float    x, y, heading;
  float    batteryVoltage;
  int16_t  motorSpeedL;
  int16_t  motorSpeedR;
  uint8_t  state;        // RobotState enum value
};

// Robot → robot: sync facial expressions
struct EmotionPacket {
  uint8_t robotID;
  uint8_t emotion;
};

// Choreography system → all robots: move to waypoint
struct WaypointPacket {
  uint8_t  robotID;         // 0xFF = all robots
  uint32_t waypointIndex;
  float    x, y, heading;
  float    speed;
  uint8_t  ledState;
  uint32_t timestamp;
};

// Broadcast: start simultaneous playback
struct StartPacket {
  uint8_t  packetType;      // 0xAA = start
  uint32_t startTimestamp;
};

// ── Emotion values ───────────────────────────────────────────────
#define EMOTION_NEUTRAL   0
#define EMOTION_HAPPY     1
#define EMOTION_ALERT     2
#define EMOTION_SLEEPY    3
