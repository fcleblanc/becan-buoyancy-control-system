// Author: Francis Le Blanc
// local_sensors.cpp
// Local sensor and hardware acquisition layer for the ESP32 control node.
//
// This module initializes and polls sensors connected directly to the control
// node, including INA226 current sensors, the RTC, and the hall-effect RPM
// sensor. It converts raw hardware readings into filtered/usable estimates and
// stores them in the shared live_data structure for control, fault handling,
// logging, and telemetry.

#include <Arduino.h>
#include <INA226.h>
#include <Wire.h>
#include <RTClib.h>
#include <driver/pcnt.h>
#include "local_sensors.h"
#include "system_data.h"

/* VARIABLES & CONSTANTS*/

// I2C Bus / Mux
static constexpr int SDA_PIN = 16;
static constexpr int SCL_PIN = 17;
static constexpr uint8_t I2C_BUS_ADDRESS = 0x70;
static constexpr int BATTERY_CH = 1;
static constexpr int VALVE_CH = 2;
static constexpr int MOTOR_CH = 3;
static constexpr int RTC_CH = 7;

// Current sensors
static constexpr uint8_t MOTOR_INA_ADDRESS = 0x41;
static constexpr uint8_t VALVE_INA_ADDRESS = 0x40;
static constexpr uint8_t BATTERY_INA_ADDRESS = 0x40;      // same address ok because different mux channel
static constexpr float MOTOR_SHUNT_RESISTANCE = 0.003f;   // 3 mOhm
static constexpr float MOTOR_MAX_CURRENT = 14.0f;         // For electrical characteristics scaling
static constexpr float VALVE_SHUNT_RESISTANCE = 0.003f;   // 3 mOhm
static constexpr float VALVE_MAX_CURRENT = 1.0f;          // For electrical characteristics scaling
static constexpr float BATTERY_SHUNT_RESISTANCE = 0.003f; // 3 mOhm
static constexpr float BATTERY_MAX_CURRENT = 10.0f;       // For electrical characteristics scaling

INA226 MOTOR_CURRENT_SENSOR(MOTOR_INA_ADDRESS, &Wire);
INA226 VALVE_CURRENT_SENSOR(VALVE_INA_ADDRESS, &Wire);
INA226 BATTERY_CURRENT_SENSOR(BATTERY_INA_ADDRESS, &Wire);

// Hall sensor
static constexpr int HALL_SENSOR = 27;
static constexpr int PULSES_PER_REV = 4;

// PCNT (hardware counter) configuration
static constexpr pcnt_unit_t HALL_PCNT_UNIT = PCNT_UNIT_0;
static constexpr pcnt_channel_t HALL_PCNT_CH = PCNT_CHANNEL_0;

// Sampling periods
static uint32_t last_sample = 0;
static constexpr uint32_t SAMPLE_PERIOD = 20;

// RPM measurement (fixed window)
static float s_rpm_ema = 0.0f;
static uint32_t s_last_good_rpm_ms = 0;

static constexpr uint32_t RPM_WINDOW_MS = 500; // Hall pulse averaging window
static constexpr uint32_t RPM_HOLD_MS = 2500;  // hold last good rpm briefly if pulses are missed
static constexpr float RPM_EMA_ALPHA = 0.25f;  // RPM averaging EMA constant
static constexpr float MAX_PLAUSIBLE_RPM = 2200.0f;

// Interrupt flags
static volatile bool temp_overcurrent = false;

// EMA smoothing factor for INA226 electrical estimates
static constexpr float INA_ALPHA = 0.20f;

// Motor filtered values
static bool motor_ina_init = false;
static float motor_I = 0.0f;
static float motor_Vbus = 0.0f;
static float motor_Vsh = 0.0f;
static float motor_P = 0.0f;

// Real Time Clock
static RTC_DS3231 rtc;
static bool s_rtc_ok = false;

/* FUNCTIONS */

// Comparator ISR (unused)
static void IRAM_ATTR compISR() { temp_overcurrent = true; }

// Select the active I2C multiplexer channel before accessing a device on the shared bus.
static bool select_bus_channel(uint8_t ch)
{
    if (ch > 7)
        return false;
    Wire.beginTransmission(I2C_BUS_ADDRESS);
    Wire.write(uint8_t(1u << ch));
    return (Wire.endTransmission() == 0);
}

// Initialize the RTC on its mux channel.
// If backup power was lost, the clock is reset to the firmware compile time
// so timestamped logs remain usable.
bool rtc_init()
{
    if (!select_bus_channel(RTC_CH))
    {
        s_rtc_ok = false;
        return false;
    }

    if (!rtc.begin())
    {
        s_rtc_ok = false;
        return false;
    }

    if (rtc.lostPower())
    {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }

    s_rtc_ok = true;
    return true;
}

// Read the current RTC timestamp for logging or telemetry use.
bool rtc_get_datetime(RtcDateTime &out)
{
    if (!s_rtc_ok)
        return false;

    if (!select_bus_channel(RTC_CH))
        return false;

    DateTime now = rtc.now();
    out.year = now.year();
    out.month = now.month();
    out.day = now.day();
    out.hour = now.hour();
    out.minute = now.minute();
    out.second = now.second();
    return true;
}

// Calculates an exponential moving average
static inline float ema(float prev, float x, float alpha) { return prev + alpha * (x - prev); }

// Not meaningfully implemented
static inline void publish_isr_state()
{
    bool oc;
    noInterrupts();
    oc = temp_overcurrent;
    interrupts();
    // live_data.comparator_fault = oc;
}

// Configure the ESP32 pulse counter peripheral to count hall-sensor pulses
// for motor RPM estimation without relying on software timing alone.
static bool hall_pcnt_init()
{
    // Count FALLING edges on HALL_SENSOR
    pcnt_config_t cfg{};
    cfg.pulse_gpio_num = HALL_SENSOR;
    cfg.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    cfg.channel = HALL_PCNT_CH;
    cfg.unit = HALL_PCNT_UNIT;

    cfg.pos_mode = PCNT_COUNT_DIS; // ignore rising edges
    cfg.neg_mode = PCNT_COUNT_INC; // count falling edges

    cfg.lctrl_mode = PCNT_MODE_KEEP;
    cfg.hctrl_mode = PCNT_MODE_KEEP;

    cfg.counter_h_lim = 32767;
    cfg.counter_l_lim = -32768;

    if (pcnt_unit_config(&cfg) != ESP_OK)
        return false;

    // Enable glitch filter
    pcnt_set_filter_value(HALL_PCNT_UNIT, 1023);
    pcnt_filter_enable(HALL_PCNT_UNIT);

    pcnt_counter_pause(HALL_PCNT_UNIT);
    pcnt_counter_clear(HALL_PCNT_UNIT);
    pcnt_counter_resume(HALL_PCNT_UNIT);
    return true;
}

// Read and reset the hall-sensor pulse count for the current RPM measurement window.
static inline uint32_t pcnt_fetch_and_clear()
{
    int16_t c = 0;
    pcnt_get_counter_value(HALL_PCNT_UNIT, &c);
    pcnt_counter_clear(HALL_PCNT_UNIT);
    if (c < 0)
        c = 0;
    return (uint32_t)c;
}

// Estimate motor RPM using a fixed pulse-count window backed by the ESP32
// PCNT peripheral. This reduces sensitivity to CPU stalls and short blocking
// events compared with edge timing in software.
static inline void update_rpm_estimate(uint32_t now_ms)
{
    static uint32_t window_start_ms = 0;
    if (window_start_ms == 0)
        window_start_ms = now_ms;

    const uint32_t elapsed = now_ms - window_start_ms;
    if (elapsed < RPM_WINDOW_MS)
        return;

    const uint32_t windows = elapsed / RPM_WINDOW_MS;
    window_start_ms += windows * RPM_WINDOW_MS;

    // If motor is OFF, set 0 immediately and clear pulses
    if (!live_data.motor_on || live_data.motor_duty == 0)
    {
        s_rpm_ema = 0.0f;
        live_data.rpm = 0;
        (void)pcnt_fetch_and_clear();
        return;
    }

    const uint32_t pulses = pcnt_fetch_and_clear();
    live_data.hall_pulses += pulses;

    if (PULSES_PER_REV == 0)
        return;

    const float dt_ms_eff = (float)RPM_WINDOW_MS * (float)windows;
    if (dt_ms_eff <= 0.0f)
        return;

    if (pulses == 0)
    {
        if (now_ms - s_last_good_rpm_ms <= RPM_HOLD_MS)
        {
            live_data.rpm = (uint16_t)(s_rpm_ema + 0.5f);
            return;
        }

        else
        {
            s_rpm_ema *= 0.6f;
            if (s_rpm_ema < 1.0f)
                s_rpm_ema = 0.0f;
            live_data.rpm = (uint16_t)(s_rpm_ema + 0.5f);
            return;
        }
    }

    const float rpm_f = ((float)pulses * 60000.0f) / ((float)PULSES_PER_REV * dt_ms_eff);

    if (rpm_f < 0.0f || rpm_f > MAX_PLAUSIBLE_RPM)
    {
        if (now_ms - s_last_good_rpm_ms <= RPM_HOLD_MS)
            live_data.rpm = (uint16_t)(s_rpm_ema + 0.5f);

        else
        {
            s_rpm_ema = 0.0f;
            live_data.rpm = 0;
        }

        return;
    }

    s_rpm_ema = ema(s_rpm_ema, rpm_f, RPM_EMA_ALPHA);
    s_last_good_rpm_ms = now_ms;
    live_data.rpm = (uint16_t)(s_rpm_ema + 0.5f);
}

// Read local INA226 sensors and update electrical estimates for the motor,
// valve, and battery branches. Motor measurements are smoothed with an EMA
// before being published to live_data.
static inline void update_ina226_estimates()
{
    // Motor
    if (select_bus_channel(MOTOR_CH) && MOTOR_CURRENT_SENSOR.waitConversionReady(0))
    {
        float vb = MOTOR_CURRENT_SENSOR.getBusVoltage();
        float i = MOTOR_CURRENT_SENSOR.getCurrent();
        float p = MOTOR_CURRENT_SENSOR.getPower();
        float vsh = MOTOR_CURRENT_SENSOR.getShuntVoltage();

        if (!motor_ina_init)
        {
            motor_ina_init = true;
            motor_Vbus = vb;
            motor_I = i;
            motor_P = p;
            motor_Vsh = vsh;
        }

        else
        {
            motor_Vbus = ema(motor_Vbus, vb, INA_ALPHA);
            motor_I = ema(motor_I, i, INA_ALPHA);
            motor_P = ema(motor_P, p, INA_ALPHA);
            motor_Vsh = ema(motor_Vsh, vsh, INA_ALPHA);
        }

        live_data.est_motor_bus_voltage = motor_Vbus;
        live_data.est_motor_current = motor_I;
        live_data.est_motor_power = motor_P;
        live_data.est_motor_shunt_voltage = motor_Vsh;
    }

    // Valve
    if (select_bus_channel(VALVE_CH) && VALVE_CURRENT_SENSOR.waitConversionReady(0))
    {
        live_data.valve_bus_voltage = VALVE_CURRENT_SENSOR.getBusVoltage();
        live_data.valve_current = VALVE_CURRENT_SENSOR.getCurrent();
        live_data.valve_power = VALVE_CURRENT_SENSOR.getPower();
        live_data.valve_shunt_voltage = VALVE_CURRENT_SENSOR.getShuntVoltage();
    }

    // Battery
    if (select_bus_channel(BATTERY_CH) && BATTERY_CURRENT_SENSOR.waitConversionReady(0))
    {
        live_data.battery_bus_voltage = BATTERY_CURRENT_SENSOR.getBusVoltage();
        live_data.battery_current = BATTERY_CURRENT_SENSOR.getCurrent();
        live_data.battery_power = BATTERY_CURRENT_SENSOR.getPower();
        live_data.battery_shunt_voltage = BATTERY_CURRENT_SENSOR.getShuntVoltage();
    }
}

// Initialize all sensors and support modules local to the control node.
// Missing required hardware is treated as fatal because control, telemetry,
// logging, and fault detection depend on these devices being available.
void sensor_init()
{
    Wire.begin(SDA_PIN, SCL_PIN);

    // Motor INA
    if (!select_bus_channel(MOTOR_CH))
    {
        Serial.println("Motor I2C mux channel failed.");
        while (1)
            delay(1000);
    }

    if (!MOTOR_CURRENT_SENSOR.begin())
    {
        Serial.println("Motor INA226 not found.");
        while (1)
            delay(1000);
    }

    MOTOR_CURRENT_SENSOR.setAverage(INA226_64_SAMPLES);
    MOTOR_CURRENT_SENSOR.setBusVoltageConversionTime(INA226_1100_us);
    MOTOR_CURRENT_SENSOR.setShuntVoltageConversionTime(INA226_1100_us);
    MOTOR_CURRENT_SENSOR.setModeShuntBusContinuous();
    MOTOR_CURRENT_SENSOR.setMaxCurrentShunt(MOTOR_MAX_CURRENT, MOTOR_SHUNT_RESISTANCE);

    // Valve INA
    if (!select_bus_channel(VALVE_CH))
    {
        Serial.println("Valve I2C mux channel failed.");
        while (1)
            delay(1000);
    }

    if (!VALVE_CURRENT_SENSOR.begin())
    {
        Serial.println("Valve INA226 not found.");
        while (1)
            delay(1000);
    }

    VALVE_CURRENT_SENSOR.setAverage(INA226_64_SAMPLES);
    VALVE_CURRENT_SENSOR.setBusVoltageConversionTime(INA226_1100_us);
    VALVE_CURRENT_SENSOR.setShuntVoltageConversionTime(INA226_1100_us);
    VALVE_CURRENT_SENSOR.setModeShuntBusContinuous();
    VALVE_CURRENT_SENSOR.setMaxCurrentShunt(VALVE_MAX_CURRENT, VALVE_SHUNT_RESISTANCE);

    // Battery INA
    if (!select_bus_channel(BATTERY_CH))
    {
        Serial.println("Battery I2C mux channel failed.");
        while (1)
            delay(1000);
    }
    if (!BATTERY_CURRENT_SENSOR.begin())
    {
        Serial.println("Battery INA226 not found.");
        while (1)
            delay(1000);
    }

    BATTERY_CURRENT_SENSOR.setAverage(INA226_64_SAMPLES);
    BATTERY_CURRENT_SENSOR.setBusVoltageConversionTime(INA226_1100_us);
    BATTERY_CURRENT_SENSOR.setShuntVoltageConversionTime(INA226_1100_us);
    BATTERY_CURRENT_SENSOR.setModeShuntBusContinuous();
    BATTERY_CURRENT_SENSOR.setMaxCurrentShunt(BATTERY_MAX_CURRENT, BATTERY_SHUNT_RESISTANCE);

    // RTC
    if (!rtc_init())
    {
        Serial.println("RTC (DS3231) not found / init failed.");
        while (1)
            delay(1000);
    }

    // Hall PCNT init
    pinMode(HALL_SENSOR, INPUT_PULLUP);
    if (!hall_pcnt_init())
    {
        Serial.println("Hall PCNT init failed.");
        while (1)
            delay(1000);
    }

    // Reset state
    temp_overcurrent = false;
    // live_data.comparator_fault = false;
    live_data.hall_pulses = 0;
    live_data.rpm = 0;

    s_rpm_ema = 0.0f;
    s_last_good_rpm_ms = millis();

    last_sample = millis();
}

// Periodically poll local sensors and update the shared live_data structure
// with refreshed electrical and RPM estimates.
void sensor_update()
{
    publish_isr_state();

    uint32_t now = millis();
    if (now - last_sample < SAMPLE_PERIOD)
        return;
    last_sample = now;

    update_ina226_estimates();
    update_rpm_estimate(now);
}