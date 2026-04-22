// Author: Francis Le Blanc
// can_protocol.cpp
// CAN protocol serialization helpers for the control node.
// This module defines how PC commands and sensor telemetry are encoded
// into CAN frames and decoded back into typed command/system data.

#include "can_protocol.h"

bool unpack_pc_add_weight(const twai_message_t &m, PcWeightCmd &out)
{
    if (m.data_length_code != 3)
        return false;
    out.seq = m.data[0];
    out.lbs = be16_read(&m.data[1]);
    return true;
}

bool unpack_pc_sub_weight(const twai_message_t &m, PcWeightCmd &out)
{
    if (m.data_length_code != 3)
        return false;
    out.seq = m.data[0];
    out.lbs = be16_read(&m.data[1]);
    return true;
}

bool unpack_pc_set_depth(const twai_message_t &m, PcDepthCmd &out)
{
    if (m.data_length_code != 3)
        return false;

    out.seq = m.data[0];
    out.depth_cft = be16_read(&m.data[1]);
    return true;
}

bool unpack_pc_simple_seq(const twai_message_t &m, uint8_t &seq_out)
{
    if (m.data_length_code != 1)
        return false;
    seq_out = m.data[0];
    return true;
}

/* ACK / NACK payload:
   [0] low byte of original command ID
   [1] sequence number echoed from the PC command
   [2] status code (0 = ACK, nonzero = NACK reason) */
void pack_ack(twai_message_t &out, uint32_t arb_id, uint8_t cmd_low, uint8_t seq, uint8_t code)
{
    out = {};
    out.identifier = arb_id;
    out.extd = 0;
    out.rtr = 0;
    out.data_length_code = 3;
    out.data[0] = cmd_low; // low byte of command ID for PC interface 
    out.data[1] = seq;
    out.data[2] = code; 
}

/* Control status frame sent to the PC interface.
   Encodes controller state, actuator/command flags, active fault info,
   and battery bus voltage in millivolts. */
void pack_ctrl_status(twai_message_t &out, const SystemData &s)
{
    out = {};
    out.identifier = ID_CTRL_STATUS;
    out.extd = 0;
    out.rtr = 0;
    out.data_length_code = 8;

    uint8_t flags = 0;
    if (s.motor_on)
        flags |= FLAG_MOTOR_ON;
    if (s.valve_open)
        flags |= FLAG_VALVE_OPEN;
    if (s.command_active)
        flags |= FLAG_CMD_ACTIVE;
    if (s.leak)
        flags |= FLAG_LEAK;

    out.data[0] = s.state;
    out.data[1] = flags;

    // Fault reporting
    be16_write(&out.data[2], s.fault_code);
    be16_write(&out.data[4], s.fault_detail);

    // Battery voltage: stored as float volts -> transmit mV
    const uint16_t batt_mv = volts_to_mV_u16(s.battery_bus_voltage);
    be16_write(&out.data[6], batt_mv);
}

/* Telemetry A frame for the PC interface.
   Encodes internal air pressure, estimated system weight, and motor RPM. */
void pack_ctrl_telem_a(twai_message_t &out, const SystemData &s)
{
    out = {};
    out.identifier = ID_CTRL_TELEM_A;
    out.extd = 0;
    out.rtr = 0;
    out.data_length_code = 8;

    be16_write(&out.data[0], psi_to_dpsi_u16(s.int_pressure_psi));
    be16_write(&out.data[2], lbs_to_dlbs_u16(s.est_weight_lbs));
    be16_write(&out.data[4], (uint16_t)s.rpm);
    be16_write(&out.data[6], 0);
}

/* Telemetry B frame for the PC interface.
   Encodes current depth, requested depth target, and depth-mode flags. */
void pack_ctrl_telem_b(twai_message_t &out, const SystemData &s)
{
    out = {};
    out.identifier = ID_CTRL_TELEM_B;
    out.extd = 0;
    out.rtr = 0;
    out.data_length_code = 8;

    const float current_depth_ft = s.depth_filter_valid ? s.depth_filtered_ft : s.depth_ft;
    const float target_depth_ft = s.depth_target_active ? s.depth_target_ft : 0.0f;

    uint8_t flags = 0;
    if (s.depth_target_active)
        flags |= CTRL_TB_DEPTH_TARGET_ACTIVE;

    be16_write(&out.data[0], ft_to_cft_u16(current_depth_ft));
    be16_write(&out.data[2], ft_to_cft_u16(target_depth_ft));
    out.data[4] = flags;
    out.data[5] = 0;
    be16_write(&out.data[6], 0);
}


/* Unpack Telemetry A data from the sensor node. Calculates filtered
   averages to obtain stable, usable values for control logic decisions. */
bool unpack_sense_telem_a(const twai_message_t &m, SystemData &s)
{
    // Layout:
    // [0..1] depth_cft          u16 (ft*100)
    // [2..3] extP_dpsi          u16 (psi*10)  (absolute)
    // [4..5] box_temp_dC        i16 (C*10)
    // [6..7] int_pressure_dpsi  u16 (psi*10)  (gauge)

    if (m.data_length_code != 8)
        return false;

    const uint16_t depth_cft = be16_read(&m.data[0]);
    const uint16_t extP_dpsi = be16_read(&m.data[2]);
    const int16_t temp_dC = be16s_read(&m.data[4]);
    const uint16_t intP_dpsi = be16_read(&m.data[6]);

    const uint32_t now_ms = millis();

    // Decode raw measurements
    const float depth_ft_raw = float(depth_cft) / 100.0f;
    const float ext_pressure_psi = float(extP_dpsi) / 10.0f;
    const float box_temp_C = float(temp_dC) / 10.0f;
    const float int_pressure_psi = float(intP_dpsi) / 10.0f;

    // Store raw/latest values
    s.depth_ft = depth_ft_raw;
    s.depth_m = depth_ft_raw * 0.3048f;
    s.ext_pressure_psi = ext_pressure_psi;
    s.box_temp_C = box_temp_C;
    s.int_pressure_psi = int_pressure_psi;

    // EMA tuning constants chosen to reduce depth noise without making
    // the reported depth/rate too sluggish for control use.
    static constexpr float DEPTH_ALPHA = 0.35f; // EMA constant for depth
    static constexpr float RATE_ALPHA = 0.25f;  // EMA constant for rate
    static constexpr uint32_t MIN_DT_MS_FOR_RATE = 100;

    if (!s.depth_filter_valid)
    {
        s.depth_filtered_ft = depth_ft_raw;
        s.depth_rate_ft_s = 0.0f;
        s.depth_filter_valid = true;
        s.depth_rate_valid = false;
        s.sense_last_update_ms = now_ms;
        return true;
    }

    const uint32_t prev_ms = s.sense_last_update_ms;
    const uint32_t dt_ms = (now_ms > prev_ms) ? (now_ms - prev_ms) : 0;

    const float prev_filtered = s.depth_filtered_ft;

    // Update EMA filtered depth
    s.depth_filtered_ft = prev_filtered + DEPTH_ALPHA * (depth_ft_raw - prev_filtered);

    // Compute filtered depth-rate if timing is reasonable
    if (dt_ms >= MIN_DT_MS_FOR_RATE)
    {
        const float dt_s = float(dt_ms) / 1000.0f;
        const float raw_rate_ft_s = (s.depth_filtered_ft - prev_filtered) / dt_s;

        if (!s.depth_rate_valid)
        {
            s.depth_rate_ft_s = raw_rate_ft_s;
            s.depth_rate_valid = true;
        }
        else
        {
            s.depth_rate_ft_s =
                s.depth_rate_ft_s + RATE_ALPHA * (raw_rate_ft_s - s.depth_rate_ft_s);
        }
    }

    s.sense_last_update_ms = now_ms;
    return true;
}

/* Unpack Telemetry A data from the sensor node. */
bool unpack_sense_telem_b(const twai_message_t &m, SystemData &s)
{

    // Sensor telemetry B payload:
    // [0] box relative humidity (%)
    // [1] sensor node health / leak flags

    if (m.data_length_code != 2)
        return false;

    const uint8_t rh = m.data[0];
    const uint8_t flags = m.data[1];

    s.box_humidity_percent = float(rh);
    s.leak = (flags & 0x01) != 0;

    s.sense_health_flags = flags; // health bits
    s.sense_last_health_ms = millis();

    // DO NOT update sense_last_update_ms here
    // Timestamp belongs to TELEM_A depth/pressure updates.
    return true;
}