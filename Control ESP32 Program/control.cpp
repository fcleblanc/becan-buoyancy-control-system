// Author: Francis Le Blanc
// control.cpp
// Actuator control implementation for the ESP32 control node.
//
// This module translates high-level system commands and live sensor data into
// motor and valve outputs. It implements both manual weight-based control and
// depth-based control, including actuator state management, baseline capture,
// pressure-based weight estimation, and fault-safe output behavior.

#include <Arduino.h>
#include "control.h"
#include "system_data.h"
#include "can_protocol.h"

/* CONSTANTS & VARIABLES*/

static constexpr float PSI_ATM = 14.63f;                   // Baseline atmospheric pressure (measured)
static constexpr float DEFAULT_BASELINE_GAUGE_PSI = 14.1f; // Baseline expansion tank internal air gauge pressure (measured)
static constexpr float BASELINE_EMPTY_WEIGHT_LBS = 28.6f;  // Varies with baseline tank internal air pressure (measured)
static constexpr float BASELINE_AIR_VOLUME_GAL = 4.59f;    // Experimentally determined air volume available in the tank

// Weight of water in lbs at room temperature (lbs/gal)
static constexpr float WATER_WEIGHT = 8.34f;

// Manual weight-control tolerances (kept for add/sub mode)
static constexpr float WEIGHT_ERROR_TOLERANCE = 0.10f; // 0.1 lb
static constexpr float WEIGHT_ERROR_HYSTERESIS = 0.05f;

// PWM
static constexpr uint8_t PWM_CHANNEL = 0;
static constexpr uint32_t FREQUENCY = 20000; // Hz
static constexpr uint8_t RESOLUTION = 10;    // 10-bit resolution, 0-1023
static constexpr uint16_t MAX_DUTY = (1u << RESOLUTION) - 1;
static constexpr uint16_t MIN_DUTY = 700;    // smallest allowable duty cycle (700 minimum to pump against 50 PSI +)
static constexpr uint16_t DUTY_LIMIT = 1023; // limit duty cycle if required

// Actuator Pin Mapping
static constexpr int RPWM = 32;
static constexpr int R_EN = 33;
static constexpr int L_EN = 25;
static constexpr int VALVE_PIN = 26;

// Control timing
static constexpr uint32_t CONTROL_PERIOD_MS = 50; // 20 Hz update
static uint32_t control_period_start = 0;

// Depth-control tuning
// Error bands used to avoid excessive actuator chatter near the target depth.
static constexpr float DEPTH_HOLD_BAND_FT = 0.10f; // Inside the hold band, the controller prefers to coast or hold position.
static constexpr float DEPTH_TRIM_ZONE_FT = 0.20f; // Inside the trim band, it uses short corrective pulses instead of continuous filling.

// Depth-rate thresholds (+ = going deeper, - = going shallower)
static constexpr float MOTION_DETECT_RATE_FT_S = 0.015f;
static constexpr float NEUTRAL_RATE_FT_S = 0.010f;
static constexpr float TOO_FAST_NEAR_TARGET_FT_S = 0.050f;

// Global maximum safe vertical rate
static constexpr float MAX_SAFE_DEPTH_RATE_FT_S = 0.10f; 

// Overpressure threshold
static constexpr float SOFT_OVERPRESSURE_PSI = 90.0f;

// Pump/vent timing
static constexpr uint32_t OBSERVE_WINDOW_MS = 2500;
static constexpr uint32_t FILL_APPROACH_PULSE_MS = 1000;
static constexpr uint32_t FILL_TRIM_PULSE_MS = 350;
static constexpr uint32_t VENT_APPROACH_PULSE_MS = 200;
static constexpr uint32_t VENT_TRIM_PULSE_MS = 100;

// Depth-mode pump duty
static constexpr uint16_t DEPTH_FILL_DUTY = DUTY_LIMIT;

// Heuristic for deciding whether tank is still effectively "empty-ish"
static constexpr float EMPTYISH_PRESSURE_MARGIN_PSI = 1.0f;

// INTERNAL DEPTH-CONTROL STATE

enum DepthAction : uint8_t
{
    DEPTH_ACT_IDLE = 0,
    DEPTH_ACT_FILL_CONTINUOUS,
    DEPTH_ACT_FILL_PULSE,
    DEPTH_ACT_VENT_PULSE,
    DEPTH_ACT_OBSERVE,
};

static DepthAction s_depth_action = DEPTH_ACT_IDLE;
static uint32_t s_depth_action_end_ms = 0;

// FUNCTIONS

// Float value clamping helper
static inline float clampf(float x, float lo, float hi)
{
    if (x < lo)
        return lo;

    if (x > hi)
        return hi;

    return x;
}

// Turn motor on or off
static void motor_set(bool on, uint16_t duty)
{
    if (!on)
    {
        ledcWrite(PWM_CHANNEL, 0);
        digitalWrite(R_EN, LOW);
        digitalWrite(L_EN, LOW);

        // track duty for logging/telemetry
        live_data.motor_duty = 0;
        return;
    }

    duty = (uint16_t)clampf((float)duty, 0.0f, (float)DUTY_LIMIT);

    digitalWrite(R_EN, HIGH);
    digitalWrite(L_EN, HIGH);
    ledcWrite(PWM_CHANNEL, duty);

    // track duty for logging/telemetry
    live_data.motor_duty = duty;
}

// Open/Close solenoid valve
static void valve_set(bool open)
{
    digitalWrite(VALVE_PIN, open ? HIGH : LOW);
}

// De-energize both actuators while remaining in active control mode.
// This is used when holding the current buoyancy/depth without declaring idle.
static void set_hold_outputs_running()
{
    motor_set(false, 0);
    valve_set(false);

    live_data.motor_on = false;
    live_data.valve_open = false;
    live_data.state = STATE_RUNNING;
}

// Command a fill action: pump on, valve closed.
// This increases system weight and decreases buoyancy.
static void set_fill_outputs()
{
    valve_set(false);
    motor_set(true, DEPTH_FILL_DUTY);

    live_data.valve_open = false;
    live_data.motor_on = true;
    live_data.state = STATE_RUNNING;
}

// Command a vent action: pump off, valve open.
// This releases water, reducing system weight and increasing buoyancy.
static void set_vent_outputs()
{
    motor_set(false, 0);
    valve_set(true);

    live_data.motor_on = false;
    live_data.valve_open = true;
    live_data.state = STATE_EMPTYING;
}

// Clear any in-progress timed depth-control action so the controller can
// re-enter its idle decision logic on the next update.
static void depth_action_reset()
{
    s_depth_action = DEPTH_ACT_IDLE;
    s_depth_action_end_ms = 0;
}

// Set the system to fill the tank continuously
static void depth_begin_fill_continuous()
{
    s_depth_action = DEPTH_ACT_FILL_CONTINUOUS;
    s_depth_action_end_ms = 0;
    set_fill_outputs();
}

// Set the system to fill the tank with discrete pulses 
static void depth_begin_fill_pulse(uint32_t now_ms, uint32_t dur_ms)
{
    s_depth_action = DEPTH_ACT_FILL_PULSE;
    s_depth_action_end_ms = now_ms + dur_ms;
    set_fill_outputs();
}

// Set the system to vent the tank with discrete pulses 
static void depth_begin_vent_pulse(uint32_t now_ms, uint32_t dur_ms)
{
    s_depth_action = DEPTH_ACT_VENT_PULSE;
    s_depth_action_end_ms = now_ms + dur_ms;
    set_vent_outputs();
}

// Set the system to stop actuators and observe depth rate of change 
static void depth_begin_observe(uint32_t now_ms, uint32_t dur_ms)
{
    s_depth_action = DEPTH_ACT_OBSERVE;
    s_depth_action_end_ms = now_ms + dur_ms;
    set_hold_outputs_running();
}

// Estimate total system weight from internal tank gauge pressure using a
// Boyle's-law air-volume model referenced to the captured empty-tank baseline.
// If pressure is at or below baseline, the system is treated as being at its
// baseline empty weight.
static float estimate_weight_from_pressure(float int_pressure_gauge_psi)
{
    const float baseline_gauge_psi =
        live_data.baseline_valid ? live_data.baseline_int_pressure_psi : DEFAULT_BASELINE_GAUGE_PSI;

    const float P0_abs = baseline_gauge_psi + PSI_ATM;
    const float P_abs = clampf(int_pressure_gauge_psi + PSI_ATM, 0.1f, 500.0f);

    // If at/below baseline pressure, treat as baseline
    if (P_abs <= P0_abs)
        return BASELINE_EMPTY_WEIGHT_LBS;

    // Boyle's Law
    const float V_air_gal = (P0_abs / P_abs) * BASELINE_AIR_VOLUME_GAL;

    // Water added since baseline:
    const float V_water_added_gal = clampf(BASELINE_AIR_VOLUME_GAL - V_air_gal, 0.0f, BASELINE_AIR_VOLUME_GAL);
    const float W_water_added_lb = V_water_added_gal * WATER_WEIGHT;

    return BASELINE_EMPTY_WEIGHT_LBS + W_water_added_lb;
}

// Map positive weight error to motor PWM duty for manual add/sub control.
// Larger errors command more aggressive filling, bounded by calibrated limits.
static uint16_t duty_from_error(float err_lb)
{
    const float e = clampf(err_lb, 0.0f, 5.0f);
    const float t = e / 5.0f;
    const float duty = (float)MIN_DUTY + t * (float)(DUTY_LIMIT - MIN_DUTY);
    return (uint16_t)clampf(duty, 0.0f, (float)MAX_DUTY);
}

// Execute an explicit, non-blocking EMPTY routine.
// The valve is opened until internal pressure behavior indicates the tank has
// stabilized, then the stabilized pressure is captured as the new baseline for
// subsequent pressure-to-weight estimation.
static bool run_empty_and_capture_baseline(uint32_t now_ms)
{
    motor_set(false, 0);
    valve_set(true);
    live_data.motor_on = false;
    live_data.valve_open = true;
    live_data.state = STATE_EMPTYING;

    // Non-blocking stability detection
    static bool s_inited = false;
    static float s_prev_p = 0.0f;
    static uint32_t s_prev_ms = 0;
    static float s_slope_ema = 0.0f;

    static uint32_t s_stable_start_ms = 0;
    static double s_sum_p = 0.0;
    static uint32_t s_cnt_p = 0;

    // Empty-routine tuning parameters
    static constexpr uint32_t MIN_EMPTY_TIME_MS = 5000; // must empty at least this long
    static constexpr float STABLE_SLOPE_PSI_S = 0.02f;  // stable if |dP/dt| below this
    static constexpr uint32_t STABLE_HOLD_MS = 2000;    // stable must persist this long
    static constexpr float SLOPE_EMA_ALPHA = 0.25f;     // EMA constant
    static constexpr uint32_t HARD_TIMEOUT_MS = 30000; // always finish by 30s

    const float p = live_data.int_pressure_psi;

    if (!s_inited)
    {
        s_inited = true;
        s_prev_p = p;
        s_prev_ms = now_ms;
        s_slope_ema = 0.0f;
        s_stable_start_ms = 0;
        s_sum_p = 0.0;
        s_cnt_p = 0;
        return false;
    }


    // Use an EMA of pressure slope to avoid reacting to short-term pressure noise
    // while deciding whether the tank has stabilized.
    const uint32_t dt_ms = (now_ms > s_prev_ms) ? (now_ms - s_prev_ms) : 0;
    if (dt_ms >= 50)
    {
        const float dt_s = (float)dt_ms / 1000.0f;
        const float slope = (dt_s > 0.0f) ? fabsf(p - s_prev_p) / dt_s : 0.0f;
        s_slope_ema = s_slope_ema + SLOPE_EMA_ALPHA * (slope - s_slope_ema);
        s_prev_p = p;
        s_prev_ms = now_ms;
    }

    const uint32_t since_start = now_ms - live_data.empty_cmd_started_ms;

    // Hard timeout
    const bool timed_out = (since_start >= HARD_TIMEOUT_MS);

    const bool stable_now = (since_start >= MIN_EMPTY_TIME_MS) && (s_slope_ema <= STABLE_SLOPE_PSI_S);

    if (!stable_now && !timed_out)
    {
        s_stable_start_ms = 0;
        s_sum_p = 0.0;
        s_cnt_p = 0;
        return false;
    }

    // If stable or timed out, accumulate for averaging
    if (s_stable_start_ms == 0)
        s_stable_start_ms = now_ms;

    s_sum_p += (double)p;
    s_cnt_p++;

    const bool hold_done = (now_ms - s_stable_start_ms >= STABLE_HOLD_MS);

    if (!hold_done && !timed_out)
        return false;

    // Capture baseline pressure as average over hold or timeout window
    const float baseline_p = (s_cnt_p > 0) ? (float)(s_sum_p / (double)s_cnt_p) : p;

    live_data.baseline_int_pressure_psi = baseline_p;
    live_data.baseline_valid = true;

    // Baseline weight never changes here; keep a copy for telemetry/debug only.
    live_data.baseline_weight_lbs = BASELINE_EMPTY_WEIGHT_LBS;

    live_data.empty_cmd_active = false;
    live_data.command_active = false;
    live_data.state = STATE_IDLE;

    valve_set(false);
    live_data.valve_open = false;

    // Reset routine state for next time
    s_inited = false;
    return true;
}

// Check to make sure that internal tank air pressure has not
// exceeded safe levels.
static bool depth_fill_allowed()
{
    return (live_data.int_pressure_psi < SOFT_OVERPRESSURE_PSI);
}

// Heuristic to determine if we can consider the estimated tank weight
// to be "empty."
static bool depth_tank_is_emptyish()
{
    const float baseline =
        live_data.baseline_valid ? live_data.baseline_int_pressure_psi : DEFAULT_BASELINE_GAUGE_PSI;
    return (live_data.int_pressure_psi <= (baseline + EMPTYISH_PRESSURE_MARGIN_PSI));
}

// Depth-mode controller.
//
// Uses filtered depth and estimated depth rate to decide whether to fill,
// vent, hold, or observe. The controller relies on short timed actions and
// observation windows rather than continuous bidirectional actuation in order
// to reduce overshoot and account for delayed physical response.
static void run_depth_control(uint32_t now_ms)
{
    // Need at least a filtered depth to make an informed decision
    if (!live_data.depth_filter_valid)
    {
        set_hold_outputs_running();
        return;
    }

    const float depth_ft = live_data.depth_filtered_ft;
    const bool have_rate = live_data.depth_rate_valid;
    const float depth_rate = have_rate ? live_data.depth_rate_ft_s : 0.0f;

    // Positive error: too shallow
    // Negative error: too deep
    const float error_ft = live_data.depth_target_ft - depth_ft;
    const float abs_error_ft = fabsf(error_ft);

    // Limit depth change to safe rates
    if (have_rate)
    {
        // Sinking too fast anywhere means interrupt and vent briefly
        if (depth_rate > MAX_SAFE_DEPTH_RATE_FT_S)
        {
            depth_begin_vent_pulse(now_ms, VENT_TRIM_PULSE_MS);
            return;
        }

        // Rising too fast anywhere means interrupt and fill briefly if allowed,
        // otherwise at least stop actuating and observe
        if (depth_rate < -MAX_SAFE_DEPTH_RATE_FT_S)
        {
            if (depth_fill_allowed())
            {
                depth_begin_fill_pulse(now_ms, FILL_TRIM_PULSE_MS);
                return;
            }

            depth_begin_observe(now_ms, OBSERVE_WINDOW_MS);
            return;
        }
    }

    // Check for in-progress timed action
    if (s_depth_action == DEPTH_ACT_FILL_CONTINUOUS)
    {
        // Keep filling until first believable depth change, close enough, or pressure too high
        if ((abs_error_ft <= DEPTH_HOLD_BAND_FT) ||
            !depth_fill_allowed() ||
            (have_rate && depth_rate >= MOTION_DETECT_RATE_FT_S))
        {
            depth_begin_observe(now_ms, OBSERVE_WINDOW_MS);
            return;
        }

        set_fill_outputs();
        return;
    }

    if (s_depth_action == DEPTH_ACT_FILL_PULSE)
    {
        if (now_ms < s_depth_action_end_ms)
        {
            set_fill_outputs();
            return;
        }

        depth_begin_observe(now_ms, OBSERVE_WINDOW_MS);
        return;
    }

    if (s_depth_action == DEPTH_ACT_VENT_PULSE)
    {
        if (now_ms < s_depth_action_end_ms)
        {
            set_vent_outputs();
            return;
        }

        depth_begin_observe(now_ms, OBSERVE_WINDOW_MS);
        return;
    }

    if (s_depth_action == DEPTH_ACT_OBSERVE)
    {
        if (now_ms < s_depth_action_end_ms)
        {
            set_hold_outputs_running();
            return;
        }

        s_depth_action = DEPTH_ACT_IDLE;
        s_depth_action_end_ms = 0;
    }

    // Idle decision logic

    // Within hold band, only trim if drift is still too large
    if (abs_error_ft <= DEPTH_HOLD_BAND_FT)
    {
        if (!have_rate || fabsf(depth_rate) <= NEUTRAL_RATE_FT_S)
        {
            set_hold_outputs_running();
            return;
        }

        // Near target but still sinking, vent a tiny amount
        if (depth_rate > NEUTRAL_RATE_FT_S)
        {
            depth_begin_vent_pulse(now_ms, VENT_TRIM_PULSE_MS);
            return;
        }

        // Near target but still rising, add a tiny amount
        if (depth_fill_allowed())
        {
            depth_begin_fill_pulse(now_ms, FILL_TRIM_PULSE_MS);
            return;
        }

        set_hold_outputs_running();
        return;
    }

    // Trim with pulses, avoid creating more motion if we are already moving the right way
    if (abs_error_ft <= DEPTH_TRIM_ZONE_FT)
    {
        if (error_ft > 0.0f)
        {
            // Too shallow, need to sink
            if (have_rate)
            {
                // Already sinking near target, let it coast unless it's too fast
                if (depth_rate >= TOO_FAST_NEAR_TARGET_FT_S)
                {
                    depth_begin_vent_pulse(now_ms, VENT_TRIM_PULSE_MS);
                    return;
                }

                if (depth_rate >= MOTION_DETECT_RATE_FT_S)
                {
                    set_hold_outputs_running();
                    return;
                }
            }

            if (depth_fill_allowed())
            {
                depth_begin_fill_pulse(now_ms, FILL_TRIM_PULSE_MS);
                return;
            }

            set_hold_outputs_running();
            return;
        }

        else
        {
            // Too deep, need to rise
            if (have_rate)
            {
                // Already rising near target, let it coast unless it's too fast
                if (depth_rate <= -TOO_FAST_NEAR_TARGET_FT_S)
                {
                    if (depth_fill_allowed())
                    {
                        depth_begin_fill_pulse(now_ms, FILL_TRIM_PULSE_MS);
                        return;
                    }

                    set_hold_outputs_running();
                    return;
                }

                if (depth_rate <= -MOTION_DETECT_RATE_FT_S)
                {
                    set_hold_outputs_running();
                    return;
                }
            }

            depth_begin_vent_pulse(now_ms, VENT_TRIM_PULSE_MS);
            return;
        }
    }

    // Outside trim threshold, slow approach region
    if (error_ft > 0.0f)
    {
        // Too shallow, need to go deeper
        if (have_rate && depth_rate >= MOTION_DETECT_RATE_FT_S)
        {
            // Already sinking
            set_hold_outputs_running();
            return;
        }

        if (!depth_fill_allowed())
        {
            set_hold_outputs_running();
            return;
        }

        // Fill continuously until motion starts.
        if (depth_tank_is_emptyish())
        {
            depth_begin_fill_continuous();
            return;
        }

        depth_begin_fill_pulse(now_ms, FILL_APPROACH_PULSE_MS);
        return;
    }

    else
    {
        // Too deep, need to rise
        if (have_rate && depth_rate <= -MOTION_DETECT_RATE_FT_S)
        {
            // Already rising
            set_hold_outputs_running();
            return;
        }

        depth_begin_vent_pulse(now_ms, VENT_APPROACH_PULSE_MS);
        return;
    }
}

// Initialize actuator outputs, PWM hardware, and control-state defaults.
// This should leave the system in a safe non-actuating state at startup.
void control_init()
{
    // Store baseline weight once for telemetry/debug; do not change later unless manual empty.
    live_data.baseline_weight_lbs = BASELINE_EMPTY_WEIGHT_LBS;

    // Ensure duty starts at 0
    live_data.motor_duty = 0;

    // Ensure depth-mode state starts reset
    live_data.depth_target_active = false;
    live_data.depth_target_ft = 0.0f;
    depth_action_reset();

    pinMode(R_EN, OUTPUT);
    pinMode(L_EN, OUTPUT);
    digitalWrite(R_EN, LOW);
    digitalWrite(L_EN, LOW);

    ledcSetup(PWM_CHANNEL, FREQUENCY, RESOLUTION);
    ledcAttachPin(RPWM, PWM_CHANNEL);
    ledcWrite(PWM_CHANNEL, 0);

    pinMode(VALVE_PIN, OUTPUT);
    valve_set(false);

    control_period_start = millis();
}

// Main control-loop update.
//
// Runs at a fixed period, updates the estimated system weight, applies
// fault/idle handling, and dispatches either the empty routine, depth control,
// or manual weight control based on the current command state.
void control_update()
{
    const uint32_t now = millis();
    if (now - control_period_start < CONTROL_PERIOD_MS)
        return;
    control_period_start = now;

    // Update current estimated weight value
    live_data.est_weight_lbs = estimate_weight_from_pressure(live_data.int_pressure_psi);

    // If an explicit EMPTY command is active, run empty routine + capture baseline pressure
    if (live_data.command_active && live_data.empty_cmd_active)
    {
        depth_action_reset();
        (void)run_empty_and_capture_baseline(now);
        return;
    }

    // Fault handling
    if (live_data.state == STATE_FAULT || live_data.fault_code != FAULT_NONE)
    {
        depth_action_reset();

        motor_set(false, 0);
        valve_set(true);

        live_data.motor_on = false;
        live_data.valve_open = true;
        live_data.command_active = false;
        live_data.empty_cmd_active = false;
        live_data.depth_target_active = false;
        return;
    }

    // Idle
    if (!live_data.command_active)
    {
        depth_action_reset();

        motor_set(false, 0);
        valve_set(false);

        live_data.motor_on = false;
        live_data.valve_open = false;
        live_data.state = STATE_IDLE;
        return;
    }

    // Depth control
    if (live_data.depth_target_active)
    {
        run_depth_control(now);
        return;
    }

    // Manually add/sub weight
    static bool within_tolerance = false;
    static bool prev_cmd_active = false;

    if (live_data.command_active && !prev_cmd_active)
        within_tolerance = false;
    prev_cmd_active = live_data.command_active;

    const float target_weight = live_data.weight_target_lbs;
    const float estimated_weight = live_data.est_weight_lbs;
    const float error = target_weight - estimated_weight;

    if (!within_tolerance)
    {
        if (fabsf(error) <= WEIGHT_ERROR_TOLERANCE)
            within_tolerance = true;
    }

    else
    {
        if (fabsf(error) > (WEIGHT_ERROR_TOLERANCE + WEIGHT_ERROR_HYSTERESIS))
            within_tolerance = false;
    }

    if (within_tolerance)
    {
        motor_set(false, 0);
        valve_set(false);

        live_data.motor_on = false;
        live_data.valve_open = false;
        live_data.command_active = false;
        live_data.state = STATE_IDLE;
        return;
    }

    if (error > 0.0f)
    {
        const uint16_t duty = duty_from_error(error);
        valve_set(false);
        motor_set(true, duty);

        live_data.valve_open = false;
        live_data.motor_on = true;
        live_data.state = STATE_RUNNING;
    }
    else
    {
        motor_set(false, 0);
        valve_set(true);

        live_data.motor_on = false;
        live_data.valve_open = true;
        live_data.state = STATE_EMPTYING;
    }
}