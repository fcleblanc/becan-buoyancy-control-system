// Author: Francis Le Blanc
// main.cpp
// Main entry point for the ESP32 control node.
//
// This file initializes all control-node subsystems at startup and runs the
// top-level update loop for communication, sensing, fault detection, control,
// telemetry, and data logging.

#include <Arduino.h>
#include "system_data.h"
#include "local_sensors.h"
#include "can_control.h"
#include "can_protocol.h"
#include "telemetry.h"
#include "faults.h"
#include "control.h"
#include "logger.h"

// RX/TX Pins for CAN
static constexpr uint8_t CAN_TX_GPIO = 22;
static constexpr uint8_t CAN_RX_GPIO = 21;


// Initialize subsystems in dependency order so sensing, communications,
// fault handling, control, telemetry, and logging start in a known state.
void setup()
{
  Serial.begin(115200);
  delay(200);

  // Set system state defaults
  live_data.state = STATE_IDLE;
  live_data.command_active = false;
  live_data.motor_on = false;
  live_data.valve_open = false;

  // Initialize local modules and sensors
  sensor_init();

  // Initialize CAN
  can_init(CAN_TX_GPIO, CAN_RX_GPIO);

  // Initialize telemetry receiving
  telemetry_init();

  // Initialize logging
  logger_init();

  // Initialize fault detection
  faults_init();

  // Initialize actuator control state
  control_init();

  Serial.println("Setup complete.");
}

void loop()
{
  // Check for CAN commands/telemetry
  can_update();

  // Update local sensors
  sensor_update();

  // Check for faults
  faults_update();

  // Update control logic
  control_update();

  // Transmit telemegry to PC interface
  telemetry_update();

  // Log live data once per second
  logger_update(live_data);

  // small delay to avoid blocking low-level system functions
  delay(1);
}