// Author: Francis Le Blanc
// logger.cpp
// Persistent CSV data logger for the ESP32 control node.
//
// This module records system state, telemetry, and fault information to
// date-based log files on the SD card using RTC timestamps. It manages
// SD/RTC initialization, daily file rollover, periodic flushing, and
// once-per-second log entry generation.

#include "logger.h"
#include <SPI.h>
#include <SD.h>
#include <stdio.h>
#include "local_sensors.h"
#include "can_protocol.h"

static constexpr int SD_CS = 5;

// Retry and flush timing for persistent logging
static constexpr uint32_t FLUSH_PERIOD_MS = 2000;
static constexpr uint32_t RTC_RETRY_MS = 5000;
static constexpr uint32_t SD_RETRY_MS = 5000;

static bool s_sd_ok = false;
static File s_file;

static int s_last_logged_second = -1;
static int s_open_y = -1, s_open_m = -1, s_open_d = -1;

static uint32_t s_last_flush_ms = 0;
static uint32_t s_next_rtc_retry_ms = 0;
static uint32_t s_next_sd_retry_ms = 0;

// Convert temperature from Celsius to Fahrenheit
static inline float C_to_F(float c) { return c * 9.0f / 5.0f + 32.0f; }

// Derive a motion/state label for CSV logs from the current
// actuator, command, and fault state.
static const char *motion_string(const SystemData &s)
{
    if (s.fault_code != 0 || s.state == STATE_FAULT)
        return "FAULT";

    if (s.empty_cmd_active)
        return "EMPTYING";

    if (s.motor_on && !s.valve_open)
        return "SINKING";

    if (!s.motor_on && s.valve_open)
        return "RISING";

    if (s.command_active)
        return "HOLDING";

    return "IDLE";
}

// Write a CSV column header when a new daily log file is created.
static void write_header_if_needed(File &f, bool is_new)
{
    if (!is_new)
        return;

    f.println(
        "timestamp,"
        "state,motion,motor_on,valve_open,command_active,empty_cmd_active,depth_target_active,leak,"
        "fault_code,fault_detail,fault_flags,sense_health_flags,"
        "int_pressure_psi,ext_pressure_psi,"
        "depth_ft,depth_filtered_ft,depth_target_ft,depth_rate_ft_s,depth_m,"
        "est_weight_lb,weight_target_lb,"
        "rpm,motor_duty,"
        "motor_current_a,motor_bus_v,motor_power_w,motor_driver_temp_f,"
        "valve_current_a,valve_bus_v,valve_power_w,"
        "batt_current_a,batt_bus_v,batt_power_w,batt_temp_f,"
        "box_temp_f,box_rh_percent,"
        "baseline_int_pressure_psi,baseline_weight_lb,baseline_valid");
}

// Open or create a CSV log file for the current date.
// Existing files are appended to; newly created files receive a header row.
static bool open_daily_file(const RtcDateTime &t)
{
    if (s_file)
        s_file.close();

    char name[32];
    snprintf(name, sizeof(name), "/LOG_%04d%02d%02d.CSV", t.year, t.month, t.day);

    bool exists = SD.exists(name);

    s_file = SD.open(name, FILE_WRITE);
    if (!s_file)
        return false;

    if (exists)
        s_file.seek(s_file.size());
    else
        write_header_if_needed(s_file, true);

    s_open_y = t.year;
    s_open_m = t.month;
    s_open_d = t.day;
    return true;
}

// Serialize a snapshot of the current system state into one CSV row using
// the supplied RTC timestamp.
static void write_row(File &f, const RtcDateTime &t, const SystemData &s)
{
    char line[768];
    char ts[24];

    snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d",
             t.year, t.month, t.day, t.hour, t.minute, t.second);

    const char *motion = motion_string(s);

    int n = snprintf(
        line, sizeof(line),
        "%s,"
        "%d,%s,%d,%d,%d,%d,%d,%d,"
        "%u,%u,%lu,%u,"
        "%.2f,%.2f,"
        "%.2f,%.2f,%.2f,%.4f,%.2f,"
        "%.2f,%.2f,"
        "%u,%u,"
        "%.3f,%.3f,%.3f,%.2f,"
        "%.3f,%.3f,%.3f,"
        "%.3f,%.3f,%.3f,%.2f,"
        "%.2f,%.1f,"
        "%.2f,%.2f,%d\n",
        ts,
        (int)s.state, motion,
        s.motor_on ? 1 : 0,
        s.valve_open ? 1 : 0,
        s.command_active ? 1 : 0,
        s.empty_cmd_active ? 1 : 0,
        s.depth_target_active ? 1 : 0,
        s.leak ? 1 : 0,

        (unsigned)s.fault_code,
        (unsigned)s.fault_detail,
        (unsigned long)s.fault_flags,
        (unsigned)s.sense_health_flags,

        s.int_pressure_psi,
        s.ext_pressure_psi,

        s.depth_ft,
        s.depth_filtered_ft,
        s.depth_target_ft,
        s.depth_rate_ft_s,
        s.depth_m,

        s.est_weight_lbs,
        s.weight_target_lbs,

        (unsigned)s.rpm,
        (unsigned)s.motor_duty,

        s.est_motor_current,
        s.est_motor_bus_voltage,
        s.est_motor_power,
        C_to_F(s.motor_driver_temp_C),

        s.valve_current,
        s.valve_bus_voltage,
        s.valve_power,

        s.battery_current,
        s.battery_bus_voltage,
        s.battery_power,
        C_to_F(s.battery_temp_C),

        C_to_F(s.box_temp_C),
        s.box_humidity_percent,

        s.baseline_int_pressure_psi,
        s.baseline_weight_lbs,
        s.baseline_valid ? 1 : 0);

    if (n > 0)
    {
        size_t to_write = (size_t)n;
        if (to_write > sizeof(line))
            to_write = sizeof(line);
        f.write((const uint8_t *)line, to_write);
    }
}

// Initialize RTC/SD-backed logging. If either device is unavailable, record
// the failure and schedule retries so logging can recover without system reset.
bool logger_init()
{
    if (!rtc_init())
        s_next_rtc_retry_ms = millis() + RTC_RETRY_MS;

    SPI.begin();
    if (!SD.begin(SD_CS))
    {
        s_sd_ok = false;
        s_next_sd_retry_ms = millis() + SD_RETRY_MS;
        return false;
    }
    s_sd_ok = true;

    RtcDateTime t;
    if (rtc_get_datetime(t))
        open_daily_file(t);

    return true;
}

// Maintain the logging subsystem by retrying failed RTC/SD initialization,
// rolling over to a new daily file when the date changes, writing at most
// one CSV row per second, and periodically flushing buffered data to storage.
void logger_update(const SystemData &s)
{
    const uint32_t now_ms = millis();

    // Retry SD if needed
    if (!s_sd_ok && now_ms >= s_next_sd_retry_ms)
    {
        if (SD.begin(SD_CS))
            s_sd_ok = true;
        s_next_sd_retry_ms = now_ms + SD_RETRY_MS;
    }
    if (!s_sd_ok)
        return;

    // Retry RTC if needed
    if (now_ms >= s_next_rtc_retry_ms)
    {
        if (rtc_init())
            s_next_rtc_retry_ms = 0;
        else
            s_next_rtc_retry_ms = now_ms + RTC_RETRY_MS;
    }

    RtcDateTime t;
    if (!rtc_get_datetime(t))
        return;

    // If day changed or file not yet open, open the correct daily file
    if (!s_file || t.year != s_open_y || t.month != s_open_m || t.day != s_open_d)
    {
        if (!open_daily_file(t))
        {
            s_sd_ok = false;
            s_next_sd_retry_ms = now_ms + SD_RETRY_MS;
            return;
        }
    }

    // Log once per second
    if (t.second != s_last_logged_second)
    {
        s_last_logged_second = t.second;
        write_row(s_file, t, s);
    }

    // Periodically flush buffered writes to reduce data loss on unexpected power loss.
    if (now_ms - s_last_flush_ms >= FLUSH_PERIOD_MS)
    {
        s_last_flush_ms = now_ms;
        if (s_file)
            s_file.flush();
    }
}