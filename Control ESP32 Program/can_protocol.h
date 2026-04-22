// Author: Francis Le Blanc
// can_protocol.h
// CAN protocol definitions for the BECAN system.
//
// This file defines the message IDs, data formats, and helper functions
// used for communication between the PC interface, control node, and
// sensor node over the CAN 2.0 network.


#pragma once
#include <Arduino.h>
#include <driver/twai.h>
#include "system_data.h"

// CAN IDs
// Commands (PC -> CTRL)
static constexpr uint32_t ID_PC_ADD_WEIGHT = 0x121;
static constexpr uint32_t ID_PC_SUB_WEIGHT = 0x122;
static constexpr uint32_t ID_PC_STOP = 0x123;
static constexpr uint32_t ID_PC_EMPTY = 0x124;
static constexpr uint32_t ID_PC_SET_DEPTH = 0x125;

// Replies (CTRL -> PC)
static constexpr uint32_t ID_CTRL_ACK = 0x130;
static constexpr uint32_t ID_CTRL_NACK = 0x131;

// Telemetry / Status (CTRL -> PC)
static constexpr uint32_t ID_CTRL_STATUS = 0x200;
static constexpr uint32_t ID_CTRL_TELEM_A = 0x210;
static constexpr uint32_t ID_CTRL_TELEM_B = 0x211;

// Telemetry (SENSE -> CTRL)
static constexpr uint32_t ID_SENSE_TELEM_A = 0x220;
static constexpr uint32_t ID_SENSE_TELEM_B = 0x221;
static constexpr uint32_t ID_SENSE_HEARTBEAT = 0x310;

// State Enums
enum CtrlState : uint8_t
{
    STATE_IDLE = 0,
    STATE_RUNNING = 1,
    STATE_EMPTYING = 2,
    STATE_FAULT = 3,
};

// Fault Enums
enum FaultCode : uint16_t
{
    FAULT_NONE = 0,
    FAULT_TANK_OVERPRESSURE = 1,
    FAULT_MOTOR_OVERCURRENT = 2,
    FAULT_MOTOR_OVERTEMP = 3,
    FAULT_BATT_OVERTEMP = 4,
    FAULT_LEAK = 5,
    FAULT_SENSOR_TIMEOUT = 6,
    FAULT_SENSOR_HEALTH = 7,
};

// Fault bitfield for logging
enum FaultFlags : uint32_t
{
    FF_TANK_OVERPRESSURE = 1u << 0,
    FF_MOTOR_OVERCURRENT = 1u << 1,
    FF_MOTOR_OVERTEMP = 1u << 2,
    FF_BATT_OVERTEMP = 1u << 3,
    FF_LEAK = 1u << 4,
    FF_SENSOR_TIMEOUT = 1u << 5,
    FF_SENSOR_HEALTH = 1u << 6,
    // FF_COMPARATOR      = 1u << 6, // comparator removed
};

// Status Flags for PC Interface
enum StatusFlags : uint8_t
{
    FLAG_MOTOR_ON = 1 << 0,
    FLAG_VALVE_OPEN = 1 << 1,
    FLAG_CMD_ACTIVE = 1 << 2,
    FLAG_LEAK = 1 << 3,
    // FLAG_COMPARATOR = 1 << 4, // reserved
};

// CTRL_TELEM_B flags
enum CtrlTelemBFlags : uint8_t
{
    CTRL_TB_DEPTH_TARGET_ACTIVE = 1u << 0,
};

// NACK Enums
enum NackCode : uint8_t
{
    NACK_BAD_DLC = 1,
    NACK_BAD_VALUE = 2,
    NACK_NOT_READY = 3,
    NACK_INTERNAL_ERR = 255,
};

// Helpers for encoding/decoding multi-byte values in big-endian format
// for CAN message payloads

// Unsigned
static inline uint16_t be16_read(const uint8_t *d)
{
    return (uint16_t(d[0]) << 8) | uint16_t(d[1]);
}

static inline void be16_write(uint8_t *d, uint16_t v)
{
    d[0] = uint8_t((v >> 8) & 0xFF);
    d[1] = uint8_t(v & 0xFF);
}

// Signed
static inline int16_t be16s_read(const uint8_t *d)
{
    return (int16_t)be16_read(d);
}

static inline void be16s_write(uint8_t *d, int16_t v)
{
    be16_write(d, (uint16_t)v);
}

// Helpers for converting physical units into compact integer
// representations for CAN transmission with clamping to valid ranges

static inline uint16_t clamp_u16(int32_t x)
{
    if (x < 0)
        return 0;
    if (x > 65535)
        return 65535;
    return (uint16_t)x;
}

static inline int16_t clamp_i16(int32_t x)
{
    if (x < -32768)
        return -32768;
    if (x > 32767)
        return 32767;
    return (int16_t)x;
}

// Convert voltage in volts to millivolts for CAN transmission (u16)
static inline uint16_t volts_to_mV_u16(float v)
{
    return clamp_u16((int32_t)lroundf(v * 1000.0f));
}

// Convert psi to deci-psi (psi*10) for CAN transmission (u16)
static inline uint16_t psi_to_dpsi_u16(float psi)
{
    return clamp_u16((int32_t)lroundf(psi * 10.0f));
}

// Convert lbs to deci-lbs (lbs*10) for CAN transmission (u16)
static inline uint16_t lbs_to_dlbs_u16(float lbs)
{
    return clamp_u16((int32_t)lroundf(lbs * 10.0f));
}

// Convert deci-lbs to lbs (lbs/10) 
static inline float dlbs_to_lbs(uint16_t dlbs)
{
    return float(dlbs) / 10.0f;
}

// Convert ft to centi-feet (ft*100) for CAN transmission (u16)
static inline uint16_t ft_to_cft_u16(float ft)
{
    return clamp_u16((int32_t)lroundf(ft * 100.0f));
}

// Convert centi-feet to feet (ft/100)
static inline float cft_to_ft(uint16_t cft)
{
    return float(cft) / 100.0f;
}

// Structs for command parsing

// Parsed PC command for incremental weight adjustment
struct PcWeightCmd
{
    uint8_t seq = 0;
    uint16_t lbs = 0; // whole pounds
};

// Parsed PC command for setting target depth
struct PcDepthCmd
{
    uint8_t seq = 0;
    uint16_t depth_cft = 0; // target depth in ft*100
};

// Returns true if parsed correctly; false if DLC wrong
bool unpack_pc_add_weight(const twai_message_t &m, PcWeightCmd &out);
bool unpack_pc_sub_weight(const twai_message_t &m, PcWeightCmd &out);
bool unpack_pc_set_depth(const twai_message_t &m, PcDepthCmd &out);

// For STOP/EMPTY commands, payload contains only the sequence number
bool unpack_pc_simple_seq(const twai_message_t &m, uint8_t &seq_out);

// Pack ACK/NACK
// code: 0 = OK (ACK) else reason (NACK)
void pack_ack(twai_message_t &out, uint32_t arb_id, uint8_t cmd_low, uint8_t seq, uint8_t code);

// CAN Message Packing from control node to PC interface
// CTRL_STATUS (8 bytes)
// [0]    state (CtrlState)
// [1]    flags (StatusFlags)
// [2..3] fault_code   u16 (FaultCode)
// [4..5] fault_detail u16 (scaled per-fault; 0 if unused)
// [6..7] battery_mv   u16
void pack_ctrl_status(twai_message_t &out, const SystemData &s);

// TELEM_A (8 bytes)
// [0..1] int_pressure dpsi u16  (psi*10)
// [2..3] est_weight   dlbs u16  (lbs*10)
// [4..5] rpm u16
// [6..7] reserved (0)
void pack_ctrl_telem_a(twai_message_t &out, const SystemData &s);

// TELEM_B (8 bytes)
// [0..1] current_depth_cft  u16 (ft*100)
// [2..3] target_depth_cft   u16 (ft*100)
// [4]    flags              u8  (CtrlTelemBFlags)
// [5]    reserved
// [6..7] reserved
void pack_ctrl_telem_b(twai_message_t &out, const SystemData &s);

// Unpacking telemetry messages from sensor node
// SENSE_TELEM_A (8 bytes)
// [0..1] depth_cft          u16 (ft*100)
// [2..3] extP_dpsi          u16 (psi*10)  (absolute)
// [4..5] box_temp_dC        i16 (C*10)
// [6..7] int_pressure_dpsi  u16 (psi*10)  (gauge)
bool unpack_sense_telem_a(const twai_message_t &m, SystemData &s);

// Humidity/Leak/Health Flags
bool unpack_sense_telem_b(const twai_message_t &m, SystemData &s);
