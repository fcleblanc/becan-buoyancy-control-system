// Author: Francis Le Blanc
// system_data.h

#pragma once
#include <Arduino.h>

struct SystemData
{
    // Motor characteristics
    float est_motor_current = 0.0f;
    float est_motor_shunt_voltage = 0.0f;
    float est_motor_bus_voltage = 0.0f;
    float est_motor_power = 0.0f;
    float motor_driver_temp_C = 0.0f;
    uint16_t rpm = 0;
    uint32_t hall_pulses = 0;
    uint16_t motor_duty = 0;

    // Solenoid characteristics
    float valve_current = 0.0f;
    float valve_shunt_voltage = 0.0f;
    float valve_bus_voltage = 0.0f;
    float valve_power = 0.0f;

    // Battery characteristics
    float battery_current = 0.0f;
    float battery_shunt_voltage = 0.0f;
    float battery_bus_voltage = 0.0f;
    float battery_power = 0.0f;
    float battery_temp_C = 0.0f;

    // Waterproof enclosure
    float box_temp_C = 0.0f;
    float box_humidity_percent = 0.0f;
    float depth_m = 0.0f;

    // bool comparator_fault = false;   Removed

    // Pressure sensors / raw depth from SENSE node
    float ext_pressure_psi = 0.0f;
    float int_pressure_psi = 0.0f;
    float depth_ft = 0.0f;             // most recent decoded depth sample
    uint32_t sense_last_update_ms = 0; // most recent TELEM_A receive time

    // Depth control/ estimation
    float depth_target_ft = 0.0f;
    bool depth_target_active = false;

    float depth_filtered_ft = 0.0f; // filtered depth for control
    float depth_rate_ft_s = 0.0f;   // filtered d(depth)/dt, + means going deeper

    bool depth_filter_valid = false;
    bool depth_rate_valid = false;

    // Tank
    float est_weight_lbs = 0.0f;
    float weight_target_lbs = 0.0f;

    // Baseline internal air/tank weight
    float baseline_int_pressure_psi = 0.0f;
    bool baseline_valid = false;
    float baseline_weight_lbs = 0.0f;

    // Explicit EMPTY command variables
    bool empty_cmd_active = false;
    uint32_t empty_cmd_started_ms = 0;

    // State variables
    bool motor_on = false;
    bool valve_open = false;
    bool leak = false;
    bool command_active = false;

    uint8_t state = 0;              // IDLE, RUNNING, EMPTYING, FAULT
    uint8_t sense_health_flags = 0; // from SENSE_TELEM_B flags byte
    uint16_t fault_code = 0;        // 0 = none
    uint16_t fault_detail = 0;
    uint32_t fault_flags = 0;
    uint32_t sense_last_health_ms = 0; // last time TELEM_B was received
};

extern SystemData live_data;