# Console-based PC interface for the BECAN control system.
#
# This module connects to the CAN interface, receives status/telemetry from the
# control node, renders a live text-based dashboard, and allows the user to send
# manual weight, depth, stop, and empty commands from the keyboard.

from __future__ import annotations

import os
import time
import threading
from dataclasses import dataclass, field
from typing import Optional, Dict, Tuple

from win_libusb_setup import setup_libusb_for_windows
setup_libusb_for_windows()

import can
import protocol as P

# Windows-only nonblocking console input
import msvcrt

BITRATE = 500_000
GS_USB_CHANNEL = 0

# Limiters for command parameters
MAX_DELTA_LBS = 60.0
MAX_DEPTH_FT = 5.0

REFRESH_HZ = 5.0
REFRESH_PERIOD_S = 1.0 / REFRESH_HZ


@dataclass
class LatestView:
    """Most recent status, telemetry, and ACK/NACK information shown by the UI."""
    status: Optional[P.CtrlStatus] = None
    telem_a: Optional[P.CtrlTelemA] = None
    telem_b: Optional[P.CtrlTelemB] = None

    last_ack: Optional[Tuple[str, int, int, str]] = None  # (cmd_name, seq, code, ack_type)
    last_ack_time: Optional[float] = None

    updated_at: float = field(default_factory=time.time)


class AckTracker:
    """
    Tracks pending command sequence numbers and resolves them when matching
    ACK/NACK responses are received from the control node.

    The current UI does not block on acknowledgments, but this tracker allows
    asynchronous matching of command responses to transmitted sequence numbers.
    """
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._waiters: Dict[int, threading.Event] = {}
        self._results: Dict[int, Tuple[bool, int]] = {}  # seq -> (ok, code)

    def register(self, seq: int) -> threading.Event:
        ev = threading.Event()
        with self._lock:
            self._waiters[seq] = ev
        return ev

    def resolve(self, seq: int, ok: bool, code: int) -> None:
        with self._lock:
            self._results[seq] = (ok, code)
            ev = self._waiters.get(seq)
            if ev:
                ev.set()

    def pop(self, seq: int) -> Optional[Tuple[bool, int]]:
        with self._lock:
            self._waiters.pop(seq, None)
            return self._results.pop(seq, None)


def _fmt_time(ts: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(ts))


def _fmt_state(st: Optional[P.CtrlStatus]) -> str:
    if not st:
        return "—"
    return P.STATE_NAMES.get(st.state, f"UNKNOWN({st.state})")


def _fmt_onoff(x: bool, on: str, off: str) -> str:
    return on if x else off


def _fmt_batt_v(st: Optional[P.CtrlStatus]) -> str:
    if not st:
        return "—"
    return f"{P.mv_to_v(st.battery_mv):.2f} V"


def _fmt_fault(st: Optional[P.CtrlStatus]) -> str:
    if not st:
        return "—"
    code = st.fault_code
    if code == P.FAULT_NONE:
        return "NONE"
    name = P.FAULT_CODE_NAMES.get(code, f"FAULT({code})")
    detail = P.format_fault_detail(code, st.fault_detail)
    return f"{name}: {detail}" if detail else name


def _fmt_ack(view: LatestView) -> str:
    if not view.last_ack:
        return "—"
    cmd_name, seq, code, ack_type = view.last_ack
    age = time.time() - (view.last_ack_time or time.time())
    if ack_type == "ACK":
        return f"{ack_type} {cmd_name} seq={seq} (age {age:.1f}s)"
    reason = P.NACK_CODE_NAMES.get(code, f"CODE({code})")
    return f"{ack_type} {cmd_name} seq={seq} {reason} (age {age:.1f}s)"


def _fmt_depth(depth_ft: Optional[float]) -> str:
    if depth_ft is None:
        return "—"
    return f"{depth_ft:.2f} ft"


def _fmt_target_depth(telem_b: Optional[P.CtrlTelemB]) -> str:
    if telem_b is None or not telem_b.depth_target_active:
        return "—"
    return f"{telem_b.target_depth_ft:.2f} ft"


def _fmt_motion(view: LatestView) -> str:
    st = view.status
    if not st:
        return "—"

    if st.state == P.STATE_FAULT:
        return "FAULT"

    if st.state == P.STATE_IDLE:
        return "IDLE"

    if st.motor_on and not st.valve_open:
        return "SINKING"

    if (not st.motor_on) and st.valve_open:
        if st.state == P.STATE_EMPTYING:
            return "EMPTYING"
        return "RISING"

    if (not st.motor_on) and (not st.valve_open):
        if st.state == P.STATE_RUNNING:
            return "HOLDING"
        return "IDLE"

    return "TRANSITION"


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def receiver_loop(bus: can.BusABC,
                  view: LatestView,
                  view_lock: threading.Lock,
                  acks: AckTracker,
                  stop_ev: threading.Event) -> None:
    """Background CAN receive loop.

    Continuously reads status, telemetry, and ACK/NACK messages from the CAN bus
    and updates the shared UI view/state used by the main thread.
    """
    while not stop_ev.is_set():
        msg = bus.recv(timeout=0.5)
        if msg is None:
            continue

        now = time.time()

        if msg.arbitration_id == P.ID_CTRL_STATUS:
            st = P.unpack_ctrl_status(bytes(msg.data))
            if st:
                with view_lock:
                    view.status = st
                    view.updated_at = now

        elif msg.arbitration_id == P.ID_CTRL_TELEM_A:
            ta = P.unpack_ctrl_telem_a(bytes(msg.data))
            if ta:
                with view_lock:
                    view.telem_a = ta
                    view.updated_at = now

        elif msg.arbitration_id == P.ID_CTRL_TELEM_B:
            tb = P.unpack_ctrl_telem_b(bytes(msg.data))
            if tb:
                with view_lock:
                    view.telem_b = tb
                    view.updated_at = now

        elif msg.arbitration_id in (P.ID_CTRL_ACK, P.ID_CTRL_NACK):
            parsed = P.unpack_ack_nack(bytes(msg.data))
            if parsed:
                cmd_low, seq, code = parsed
                cmd_name = P.CMD_LOW_NAMES.get(cmd_low, f"CMD_LOW(0x{cmd_low:02X})")
                ack_type = "ACK" if msg.arbitration_id == P.ID_CTRL_ACK else "NACK"
                ok = (ack_type == "ACK") and (code == 0)

                with view_lock:
                    view.last_ack = (cmd_name, seq, code, ack_type)
                    view.last_ack_time = now
                    view.updated_at = now

                acks.resolve(seq, ok, code)


def render(view: LatestView, input_buf: str, info_line: str = "") -> str:
    """Render the current dashboard view as a text screen."""
    st = view.status
    ta = view.telem_a
    tb = view.telem_b

    updated = _fmt_time(view.updated_at)
    age_s = time.time() - view.updated_at

    motor = _fmt_onoff(st.motor_on, "ON", "OFF") if st else "—"
    valve = _fmt_onoff(st.valve_open, "OPEN", "CLOSED") if st else "—"
    cmd = _fmt_onoff(st.command_active, "ACTIVE", "—") if st else "—"

    int_p = f"{ta.int_pressure_psi:.1f} PSI" if ta else "—"
    wgt = f"{ta.est_weight_lbs:.1f} lb" if ta else "—"

    lines = [
        "Buoyancy Engine PC Interface",
        f"Last update: {updated}   (age {age_s:.1f}s)",
        "",
        f"State:   {_fmt_state(st)}",
        f"Motion:  {_fmt_motion(view)}",
        f"Motor:   {motor}",
        f"Valve:   {valve}",
        f"Cmd:     {cmd}",
        "",
        f"Depth:   {_fmt_depth(tb.depth_ft if tb else None)}",
        f"Target:  {_fmt_target_depth(tb)}",
        "",
        f"Int P:   {int_p}",
        f"Weight:  {wgt}",
        f"Battery: {_fmt_batt_v(st)}",
        "",
        f"Fault:   {_fmt_fault(st)}",
        f"ACK:     {_fmt_ack(view)}",
    ]

    if info_line:
        lines += ["", f"Info:    {info_line}"]

    lines += [
        "",
        "Commands: add <lbs> | sub <lbs> | depth <ft> | stop | empty | help | quit",
        "",
        f"> {input_buf}",
    ]
    return "\n".join(lines)


def clear_screen() -> None:
    os.system("cls" if os.name == "nt" else "clear")


def main() -> None:
    """Run the interactive console UI.

    Starts the CAN interface and background receiver thread, processes keyboard
    input, sends commands, and periodically redraws the dashboard.
    """
    bus = can.Bus(interface="gs_usb", channel=GS_USB_CHANNEL, bitrate=BITRATE)
    stop_ev = threading.Event()

    view = LatestView()
    view_lock = threading.Lock()
    acks = AckTracker()

    rx_thread = threading.Thread(
        target=receiver_loop,
        args=(bus, view, view_lock, acks, stop_ev),
        daemon=True,
    )
    rx_thread.start()

    seq = 1

    def next_seq() -> int:
        nonlocal seq
        this_seq = seq & 0xFF
        seq = (seq + 1) & 0xFF
        if this_seq == 0:
            this_seq = seq
            seq = (seq + 1) & 0xFF
        return this_seq

    def send_cmd(arb_id: int, data: bytes) -> None:
        msg = can.Message(arbitration_id=arb_id, data=data, is_extended_id=False)
        bus.send(msg)

    help_text = (
        "add <lbs>   : add target weight (manual trim)\n"
        "sub <lbs>   : subtract target weight (manual trim)\n"
        "depth <ft>  : set target depth in feet\n"
        "stop        : stop current action / go IDLE\n"
        "empty       : empty tank action\n"
        "quit        : exit\n"
    )

    input_buf = ""
    info_line = ""
    info_deadline = 0.0

    def set_info(msg: str, hold_s: float = 2.0) -> None:
        nonlocal info_line, info_deadline
        info_line = msg
        info_deadline = time.time() + hold_s

    last_refresh = 0.0

    try:
        while True:
            now = time.time()

            if info_line and now >= info_deadline:
                info_line = ""

            while msvcrt.kbhit():
                ch = msvcrt.getwch()

                if ch in ("\r", "\n"):
                    cmdline = input_buf.strip()
                    input_buf = ""

                    if not cmdline:
                        break

                    parts = cmdline.split()
                    cmd = parts[0].lower()

                    if cmd in ("q", "quit", "exit"):
                        return

                    if cmd in ("h", "help", "?"):
                        set_info(help_text, hold_s=6.0)
                        break

                    this_seq = next_seq()

                    try:
                        if cmd in ("add", "sub"):
                            if len(parts) != 2:
                                set_info("Usage: add <lbs>  or  sub <lbs>")
                                break
                            try:
                                lbs = float(parts[1])
                            except ValueError:
                                set_info("Invalid number.")
                                break

                            lbs = _clamp(lbs, 0.0, MAX_DELTA_LBS)

                            if cmd == "add":
                                send_cmd(P.ID_PC_ADD_WEIGHT, P.pack_add_weight(this_seq, lbs))
                                set_info(f"Sent ADD {lbs:.1f} lb (seq={this_seq})")
                            else:
                                send_cmd(P.ID_PC_SUB_WEIGHT, P.pack_sub_weight(this_seq, lbs))
                                set_info(f"Sent SUB {lbs:.1f} lb (seq={this_seq})")

                        elif cmd == "depth":
                            if len(parts) != 2:
                                set_info("Usage: depth <ft>")
                                break
                            try:
                                depth_ft = float(parts[1])
                            except ValueError:
                                set_info("Invalid number.")
                                break

                            if depth_ft < 0.0 or depth_ft > MAX_DEPTH_FT:
                                set_info(f"Depth out of range (0.0 to {MAX_DEPTH_FT:.1f} ft)")
                                break

                            send_cmd(P.ID_PC_SET_DEPTH, P.pack_set_depth(this_seq, depth_ft))
                            set_info(f"Sent DEPTH {depth_ft:.2f} ft (seq={this_seq})")

                        elif cmd == "stop":
                            send_cmd(P.ID_PC_STOP, P.pack_stop(this_seq))
                            set_info(f"Sent STOP (seq={this_seq})")

                        elif cmd == "empty":
                            send_cmd(P.ID_PC_EMPTY, P.pack_empty(this_seq))
                            set_info(f"Sent EMPTY (seq={this_seq})")

                        else:
                            set_info("Unknown command. Type 'help'.")

                    except can.CanError as e:
                        set_info(f"CAN send failed: {e}")

                    break

                if ch == "\b":
                    input_buf = input_buf[:-1]
                    continue

                if ch in ("\x03", "\x04"):
                    continue

                if ch.isprintable():
                    input_buf += ch

            if now - last_refresh >= REFRESH_PERIOD_S:
                last_refresh = now
                clear_screen()
                with view_lock:
                    print(render(view, input_buf, info_line))

            time.sleep(0.01)

    finally:
        stop_ev.set()
        try:
            bus.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()