// Author: Francis Le Blanc
// faults.cpp
// Fault detection and latching logic for the ESP32 control node.
//
// This module monitors live system data for unsafe operating conditions,
// latches faults once detected, selects a primary fault code for reporting,
// and updates the shared system state used by the controller and telemetry.

#include <Arduino.h>
#include "faults.h"
#include "system_data.h"
#include "can_protocol.h"

// Fault detection thresholds and timeout requirements
static constexpr float TANK_OVERPRESSURE_PSI = 80.0f; // max allowable system pressure
static constexpr float MOTOR_OVERCURRENT_A = 20.0f;   // max allowable motor current
static constexpr float MOTOR_OVERTEMP_C = 145.0f;     // max allowable motor temp (unused)
static constexpr float BATT_OVERTEMP_C = 55.0f;       // max allowable battery temp (unused)
static constexpr uint32_t SENSE_TIMEOUT_MS = 1000;    // max time since last TELEM_A heartbeat

/* Sensor health requirements (from SENSE_TELEM_B flags)
   flags bits:
     bit0 = leak
     bit1 = ADS ok (internal tank pressure via ADS1115)
     bit2 = MS ok  (depth/external pressure via MS5837)
     bit3 = SHT ok (temp/RH via SHT3x)
*/
static constexpr uint8_t REQUIRED_SENSE_HEALTH_MASK = (0x04u | 0x02u); // Internal air pressure/external water pressure sensor required
static constexpr uint32_t SENSE_HEALTH_FRESH_MS = 3000;                // TELEM_B received within this time windows considered valid

// Latched fault state retained until explicitly cleared
static uint32_t s_latched_flags = 0;
static uint16_t s_latched_code = FAULT_NONE;
static uint16_t s_latched_detail = 0;

// Helpers for encoding fault detail values into compact u16 telemetry/log values
static inline uint16_t u16_clamp_i32(int32_t x)
{
    if (x < 0)
        return 0;
    if (x > 65535)
        return 65535;
    return (uint16_t)x;
}

static inline uint16_t psi_to_dpsi(float psi)
{
    return u16_clamp_i32((int32_t)lroundf(psi * 10.0f));
}

static inline uint16_t amps_to_dA(float a)
{
    return u16_clamp_i32((int32_t)lroundf(a * 10.0f));
}

static inline uint16_t c_to_dC(float c)
{
    return u16_clamp_i32((int32_t)lroundf(c * 10.0f));
}

static inline uint16_t ms_to_u16(uint32_t ms)
{
    return u16_clamp_i32((int32_t)ms);
}

// Choose which fault becomes the primary fault code to display.
// Fault priority is determined by the order of checks below.
static inline void choose_primary_fault(uint32_t flags, uint16_t &code, uint16_t &detail)
{
    if (flags == 0)
    {
        code = FAULT_NONE;
        detail = 0;
        return;
    }

    // Priority
    if (flags & FF_TANK_OVERPRESSURE)
    {
        code = FAULT_TANK_OVERPRESSURE;
        detail = psi_to_dpsi(live_data.int_pressure_psi);
        return;
    }
    if (flags & FF_LEAK)
    {
        code = FAULT_LEAK;
        detail = 1;
        return;
    }
    if (flags & FF_MOTOR_OVERCURRENT)
    {
        code = FAULT_MOTOR_OVERCURRENT;
        detail = amps_to_dA(live_data.est_motor_current);
        return;
    }
    if (flags & FF_MOTOR_OVERTEMP)
    {
        code = FAULT_MOTOR_OVERTEMP;
        detail = c_to_dC(live_data.motor_driver_temp_C);
        return;
    }
    if (flags & FF_BATT_OVERTEMP)
    {
        code = FAULT_BATT_OVERTEMP;
        detail = c_to_dC(live_data.battery_temp_C);
        return;
    }
    if (flags & FF_SENSOR_HEALTH)
    {
        code = FAULT_SENSOR_HEALTH;
        detail = (uint16_t)live_data.sense_health_flags;
        return;
    }
    if (flags & FF_SENSOR_TIMEOUT)
    {
        code = FAULT_SENSOR_TIMEOUT;
        uint32_t age = millis() - live_data.sense_last_update_ms;
        detail = ms_to_u16(age);
        return;
    }

    // default
    code = FAULT_SENSOR_TIMEOUT;
    detail = 0;
}

// Initializes fault states
void faults_init()
{
    s_latched_flags = 0;
    s_latched_code = FAULT_NONE;
    s_latched_detail = 0;

    live_data.fault_flags = 0;
    live_data.fault_code = FAULT_NONE;
    live_data.fault_detail = 0;
}

// Clear all latched and reported faults and return to IDLE if currently faulted.
void faults_clear()
{
    s_latched_flags = 0;
    s_latched_code = FAULT_NONE;
    s_latched_detail = 0;

    live_data.fault_flags = 0;
    live_data.fault_code = FAULT_NONE;
    live_data.fault_detail = 0;

    if (live_data.state == STATE_FAULT)
    {
        live_data.state = STATE_IDLE;
    }
}

// Evaluate current system conditions, latch any detected faults, update the
// reported fault code/detail, and force the system into FAULT state if needed.
void faults_update()
{
    uint32_t flags = s_latched_flags;

    // Detect conditions

    // Water leak
    if (live_data.leak)
    {
        flags |= FF_LEAK;
    }

    // Tank overpressure from internal air pressure
    if (live_data.int_pressure_psi >= TANK_OVERPRESSURE_PSI)
    {
        flags |= FF_TANK_OVERPRESSURE;
    }

    // Motor overcurrent from estimated motor current
    if (live_data.est_motor_current >= MOTOR_OVERCURRENT_A)
    {
        flags |= FF_MOTOR_OVERCURRENT;
    }

    // Temperature
    if (live_data.motor_driver_temp_C >= MOTOR_OVERTEMP_C)
    {
        flags |= FF_MOTOR_OVERTEMP;
    }

    if (live_data.battery_temp_C >= BATT_OVERTEMP_C)
    {
        flags |= FF_BATT_OVERTEMP;
    }

    // Sensor timeout
    if (live_data.sense_last_update_ms != 0)
    {
        uint32_t ageA = millis() - live_data.sense_last_update_ms;
        if (ageA >= SENSE_TIMEOUT_MS)
        {
            flags |= FF_SENSOR_TIMEOUT;
        }
    }

    // Before receiving TELEM_B: DO NOT latch health fault (avoid startup false fault).
    // After TELEM_B has been received at least once:
    //      if TELEM_B is fresh and required bits are missing: LATCH FF_SENSOR_HEALTH.
    if (live_data.sense_last_health_ms != 0)
    {
        const uint32_t ageB = millis() - live_data.sense_last_health_ms;

        // Only trust health if the health message itself is recent
        if (ageB < SENSE_HEALTH_FRESH_MS)
        {
            const uint8_t have = live_data.sense_health_flags;
            if ((have & REQUIRED_SENSE_HEALTH_MASK) != REQUIRED_SENSE_HEALTH_MASK)
            {
                // Latch permanently if true timeout
                flags |= FF_SENSOR_HEALTH;
            }
        }

        // TELEM_A timeout is the primary heartbeat.
    }

    // Latch faults
    s_latched_flags = flags;

    choose_primary_fault(flags, s_latched_code, s_latched_detail);

    live_data.fault_flags = s_latched_flags;
    live_data.fault_code = s_latched_code;
    live_data.fault_detail = s_latched_detail;

    // If any fault, set state FAULT and stop current command
    if (s_latched_flags != 0)
    {
        live_data.state = STATE_FAULT;
        live_data.command_active = false;
    }
}