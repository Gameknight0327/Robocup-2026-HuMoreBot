#ifndef ESPNOW_RECEIVE_H
#define ESPNOW_RECEIVE_H

#include <Arduino.h>
#include <esp_now.h>
#include "packets.h"

// External variables that need to be accessible
extern volatile int speedOffsetFwd;
extern volatile int speedOffsetTurn;
extern volatile uint8_t currentLedEffect;
extern volatile bool hasRemoteCmd;
extern volatile uint32_t lastCmdMs;
extern volatile uint32_t espNowPacketCount;
extern volatile int16_t lastEspNowFwd;
extern volatile int16_t lastEspNowTurn;
extern volatile uint32_t lastEspNowMs;
extern float Kp, Ki, Kd, targetAngle;
extern int maxSpeed;

void savePrefs();

// ESP-NOW Receive Callback
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len < 1) return;
  uint8_t pktType = data[0];
  
  if (pktType == 0xCC && len >= (int)sizeof(CommandPacket)) {
    CommandPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    
    if (pkt.robotID != MY_ROBOT_ID && pkt.robotID != 0xFF) return;
    
    // Track stats for Web UI
    espNowPacketCount++;
    lastEspNowFwd = pkt.fwdSpeed;
    lastEspNowTurn = pkt.turnSpeed;
    lastEspNowMs = millis();
    
    // Apply command
    speedOffsetFwd = pkt.fwdSpeed;
    speedOffsetTurn = pkt.turnSpeed;
    currentLedEffect = pkt.ledEffect;
    hasRemoteCmd = true;
    lastCmdMs = millis();
    
    Serial.printf("[ESP-NOW] Robot %d | Fwd:%d Turn:%d\n", 
                  pkt.robotID, pkt.fwdSpeed, pkt.turnSpeed);
    return;
  }
  
  if (pktType == 0xDD && len >= (int)sizeof(TuningPacket)) {
    TuningPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    
    if (pkt.robotID != MY_ROBOT_ID && pkt.robotID != 0xFF) return;
    
    Kp = pkt.Kp;
    Ki = pkt.Ki;
    Kd = pkt.Kd;
    targetAngle = pkt.targetAngle;
    maxSpeed = pkt.maxSpeed;
    
    if (pkt.saveToMcu) savePrefs();
    return;
  }
}

#endif