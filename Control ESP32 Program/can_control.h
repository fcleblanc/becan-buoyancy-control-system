// Author: Francis Le Blanc
// can_control.h
#pragma once
#include <Arduino.h>
#include <driver/twai.h>

// Initializes CAN communication protocol
void can_init(uint8_t tx_gpio = 22, uint8_t rx_gpio = 21);

// Parses CAN messages and updates internal system state
void can_update();

// Packs and transmits telemetry data to PC interface
bool can_send_message(const twai_message_t &msg, uint32_t timeout_ms = 10);