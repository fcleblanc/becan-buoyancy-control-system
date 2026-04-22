# Python-side CAN protocol definitions for the BECAN PC interface.
#
# This module mirrors the message IDs, flags, scaling rules, and packet
# layouts used by the embedded control node so the UI can encode commands,
# decode telemetry, and present fault/status information consistently.

from __future__ import annotations
from dataclasses import dataclass

# -------------------- CAN IDs (11-bit standard) --------------------
# Commands (PC -> CTRL)
ID_PC_ADD_WEIGHT = 0x121
ID_PC_SUB_WEIGHT = 0x122
ID_PC_STOP       = 0x123
ID_PC_EMPTY      = 0x124
ID_PC_SET_DEPTH  = 0x125

# Replies (CTRL -> PC)
ID_CTRL_ACK  = 0x130
ID_CTRL_NACK = 0x131

# Telemetry / Status (CTRL -> PC)
ID_CTRL_STATUS  = 0x200
ID_CTRL_TELEM_A = 0x210
ID_CTRL_TELEM_B = 0x211

# -------------------- Enums mirrored from can_protocol.h --------------------
STATE_IDLE     = 0
STATE_RUNNING  = 1
STATE_EMPTYING = 2
STATE_FAULT    = 3

STATE_NAMES = {
    STATE_IDLE: "IDLE",
    STATE_RUNNING: "RUNNING",
    STATE_EMPTYING: "EMPTYING",
    STATE_FAULT: "FAULT",
}

# Status flags (byte1 of CTRL_STATUS)
FLAG_MOTOR_ON   = 1 << 0
FLAG_VALVE_OPEN = 1 << 1
FLAG_CMD_ACTIVE = 1 << 2
FLAG_LEAK       = 1 << 3

# CTRL_TELEM_B flags
FLAG_DEPTH_TARGET_ACTIVE = 1 << 0

# Fault codes (u16)
FAULT_NONE              = 0
FAULT_TANK_OVERPRESSURE = 1
FAULT_MOTOR_OVERCURRENT = 2
FAULT_MOTOR_OVERTEMP    = 3
FAULT_BATT_OVERTEMP     = 4
FAULT_LEAK              = 5
FAULT_SENSOR_TIMEOUT    = 6
FAULT_SENSOR_HEALTH     = 7

FAULT_CODE_NAMES = {
    FAULT_NONE: "NONE",
    FAULT_TANK_OVERPRESSURE: "TANK OVERPRESSURE",
    FAULT_MOTOR_OVERCURRENT: "MOTOR OVERCURRENT",
    FAULT_MOTOR_OVERTEMP: "MOTOR OVERTEMP",
    FAULT_BATT_OVERTEMP: "BATTERY OVERTEMP",
    FAULT_LEAK: "MOISTURE LEAK",
    FAULT_SENSOR_TIMEOUT: "SENSOR TIMEOUT",
    FAULT_SENSOR_HEALTH: "SENSOR HEALTH",
}

# NACK codes (u8)
NACK_BAD_DLC       = 1
NACK_BAD_VALUE     = 2
NACK_NOT_READY     = 3
NACK_INTERNAL_ERR  = 255

NACK_CODE_NAMES = {
    NACK_BAD_DLC: "BAD_DLC",
    NACK_BAD_VALUE: "BAD_VALUE",
    NACK_NOT_READY: "NOT_READY",
    NACK_INTERNAL_ERR: "INTERNAL_ERR",
}

# Helpful mapping for ACK display (cmd_low byte = low byte of command ID)
CMD_LOW_NAMES = {
    0x21: "ADD_WEIGHT",
    0x22: "SUB_WEIGHT",
    0x23: "STOP",
    0x24: "EMPTY",
    0x25: "SET_DEPTH",
}

# -------------------- Big-endian payload helpers --------------------
def be16_read(b: bytes, off: int = 0) -> int:
    return (b[off] << 8) | b[off + 1]

def be16_write(v: int) -> bytes:
    return bytes([(v >> 8) & 0xFF, v & 0xFF])

def be16s_read(b: bytes, off: int = 0) -> int:
    x = be16_read(b, off)
    return x - 0x10000 if x & 0x8000 else x

# -------------------- Unit scaling helpers --------------------
# Convert between physical units and the scaled integer formats used on the CAN bus.
def dpsi_to_psi(dpsi: int) -> float:
    return dpsi / 10.0

def psi_to_dpsi(psi: float) -> int:
    x = int(round(psi * 10.0))
    return 0 if x < 0 else (65535 if x > 65535 else x)

def dlbs_to_lbs(dlbs: int) -> float:
    return dlbs / 10.0

def lbs_to_dlbs(lbs: float) -> int:
    x = int(round(lbs * 10.0))
    return 0 if x < 0 else (65535 if x > 65535 else x)

def ft_to_cft(ft: float) -> int:
    x = int(round(ft * 100.0))
    return 0 if x < 0 else (65535 if x > 65535 else x)

def cft_to_ft(cft: int) -> float:
    return cft / 100.0

def mv_to_v(mv: int) -> float:
    return mv / 1000.0

def dc_to_c(dc: int) -> float:
    return dc / 10.0

def c_to_f(c: float) -> float:
    return c * 9.0 / 5.0 + 32.0


# -------------------- Parsed message structs --------------------
@dataclass
class CtrlStatus:
    state: int
    flags: int
    fault_code: int
    fault_detail: int
    battery_mv: int

    @property
    def motor_on(self) -> bool:
        return bool(self.flags & FLAG_MOTOR_ON)

    @property
    def valve_open(self) -> bool:
        return bool(self.flags & FLAG_VALVE_OPEN)

    @property
    def command_active(self) -> bool:
        return bool(self.flags & FLAG_CMD_ACTIVE)

    @property
    def leak(self) -> bool:
        return bool(self.flags & FLAG_LEAK)


@dataclass
class CtrlTelemA:
    int_pressure_psi: float
    est_weight_lbs: float
    rpm: int


@dataclass
class CtrlTelemB:
    depth_ft: float
    target_depth_ft: float
    flags: int

    @property
    def depth_target_active(self) -> bool:
        return bool(self.flags & FLAG_DEPTH_TARGET_ACTIVE)


# -------------------- Unpackers --------------------
def unpack_ctrl_status(data: bytes) -> CtrlStatus | None:
    if len(data) != 8:
        return None
    state = data[0]
    flags = data[1]
    fault_code = be16_read(data, 2)
    fault_detail = be16_read(data, 4)
    batt_mv = be16_read(data, 6)
    return CtrlStatus(
        state=state,
        flags=flags,
        fault_code=fault_code,
        fault_detail=fault_detail,
        battery_mv=batt_mv,
    )

def unpack_ctrl_telem_a(data: bytes) -> CtrlTelemA | None:
    if len(data) != 8:
        return None
    int_p_dpsi = be16_read(data, 0)
    w_dlbs = be16_read(data, 2)
    rpm = be16_read(data, 4)
    return CtrlTelemA(
        int_pressure_psi=dpsi_to_psi(int_p_dpsi),
        est_weight_lbs=dlbs_to_lbs(w_dlbs),
        rpm=rpm,
    )

def unpack_ctrl_telem_b(data: bytes) -> CtrlTelemB | None:
    if len(data) != 8:
        return None
    depth_cft = be16_read(data, 0)
    target_cft = be16_read(data, 2)
    flags = data[4]
    return CtrlTelemB(
        depth_ft=cft_to_ft(depth_cft),
        target_depth_ft=cft_to_ft(target_cft),
        flags=flags,
    )

def unpack_ack_nack(data: bytes) -> tuple[int, int, int] | None:
    if len(data) != 3:
        return None
    return data[0], data[1], data[2]


# -------------------- Packers (PC commands) --------------------
def pack_add_weight(seq: int, lbs: float) -> bytes:
    li = int(round(lbs))
    if li < 0:
        li = 0
    if li > 65535:
        li = 65535
    return bytes([seq & 0xFF]) + be16_write(li)

def pack_sub_weight(seq: int, lbs: float) -> bytes:
    li = int(round(lbs))
    if li < 0:
        li = 0
    if li > 65535:
        li = 65535
    return bytes([seq & 0xFF]) + be16_write(li)

def pack_set_depth(seq: int, depth_ft: float) -> bytes:
    return bytes([seq & 0xFF]) + be16_write(ft_to_cft(depth_ft))

def pack_stop(seq: int) -> bytes:
    return bytes([seq & 0xFF])

def pack_empty(seq: int) -> bytes:
    return bytes([seq & 0xFF])


# -------------------- Fault detail decoding for UI --------------------
def format_fault_detail(fault_code: int, detail_u16: int) -> str:
    if fault_code == FAULT_TANK_OVERPRESSURE:
        return f"{dpsi_to_psi(detail_u16):.1f} PSI"
    if fault_code == FAULT_MOTOR_OVERCURRENT:
        return f"{detail_u16/100.0:.2f} A"
    if fault_code in (FAULT_MOTOR_OVERTEMP, FAULT_BATT_OVERTEMP):
        c = dc_to_c(detail_u16)
        return f"{c_to_f(c):.1f} F"
    if fault_code == FAULT_SENSOR_TIMEOUT:
        return f"{detail_u16} ms"
    if fault_code == FAULT_SENSOR_HEALTH:
        return f"flags=0x{detail_u16 & 0xFF:02X}"
    return ""