// Author: Francis Le Blanc
// can_control.cpp
// CAN control interface for the ESP32 control node.
//
// This module is responsible for initializing CAN communication,
// transmitting control and telemetry messages, and handling incoming
// CAN frames from both the PC interface and the sensor node.
//
// Incoming PC commands are parsed and translated into updates to the
// system state (live_data), while incoming sensor telemetry is unpacked
// and stored for use by the control algorithm.
//
// This module acts as the primary bridge between the CAN network and
// the internal control logic of the system.

#include <Arduino.h>
#include <driver/twai.h>
#include "can_control.h"
#include "can_protocol.h"
#include "system_data.h"

static bool s_can_started = false;

// Periodic TX scheduling
static uint32_t s_last_status_ms = 0;
static uint32_t s_last_telem_a_ms = 0;

// Telemetry transmission rates
static constexpr uint32_t STATUS_PERIOD_MS = 200;  // 5 Hz
static constexpr uint32_t TELEM_A_PERIOD_MS = 200; // 5 Hz

/* Initializes the ESP32 TWAI driver for 500 kbps CAN communication 
   and flags the module as ready to transmit/receive.
   Startup failure is fatal because the control node depends
   on CAN communication for commands and telemetry.*/
void can_init(uint8_t tx_gpio, uint8_t rx_gpio)
{
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)tx_gpio, (gpio_num_t)rx_gpio, TWAI_MODE_NORMAL);

    g_config.tx_queue_len = 10;
    g_config.rx_queue_len = 20;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK)
    {
        Serial.printf("twai_driver_install failed: %d\n", err);
        while (true)
            delay(1000);
    }

    err = twai_start();
    if (err != ESP_OK)
    {
        Serial.printf("twai_start failed: %d\n", err);
        while (true)
            delay(1000);
    }

    s_can_started = true;
    s_last_status_ms = millis();
    s_last_telem_a_ms = millis();

    Serial.println("CAN (TWAI) started @ 500 kbps.");
}

/* Transmit a packed CAN frame if the CAN driver has been successfully started.
   Returns true only if the frame is accepted by the TWAI driver before
   the timeout expires.*/
bool can_send_message(const twai_message_t& msg, uint32_t timeout_ms)
{
    if (!s_can_started)
        return false;
    esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(timeout_ms));
    return (err == ESP_OK);
}

/* Sends a positive acknowledgment to the PC interface for a successfully 
   parsed and accepted control command.*/
static void send_ack(uint32_t cmd_id, uint8_t seq)
{
    twai_message_t m;
    pack_ack(m, ID_CTRL_ACK, (uint8_t)(cmd_id & 0xFFu), seq, 0);
    (void)can_send_message(m, 10);
}

/* Sends a negative acknowledgment to the PC interface if a command format 
   is incorrect or rejected by control logic. The code indicates the reason.*/
static void send_nack(uint32_t cmd_id, uint8_t seq, uint8_t code)
{
    twai_message_t m;
    pack_ack(m, ID_CTRL_NACK, (uint8_t)(cmd_id & 0xFFu), seq, code);
    (void)can_send_message(m, 10);
}

/* Handle a add weight command from the PC interface.
   If no command is currently active, start from the current estimated weight.
   This command switches the controller into weight-target mode and clears
   any active depth target.*/
static void handle_pc_add_weight(const twai_message_t& rx)
{
    PcWeightCmd cmd;
    if (!unpack_pc_add_weight(rx, cmd))
    {
        send_nack(ID_PC_ADD_WEIGHT, 0, NACK_BAD_DLC);
        return;
    }

    if (!live_data.command_active)
        live_data.weight_target_lbs = live_data.est_weight_lbs;

    live_data.weight_target_lbs += (float)cmd.lbs;
    if (live_data.weight_target_lbs < 0.0f)
        live_data.weight_target_lbs = 0.0f;

    live_data.depth_target_active = false;
    live_data.command_active = true;
    live_data.state = STATE_RUNNING;

    send_ack(ID_PC_ADD_WEIGHT, cmd.seq);
}

/* Handle a sub weight command from the PC interface.
   The target is clamped at zero to avoid commanding a negative weight.
   This command switches the controller into weight-target mode and clears
   any active depth target.*/
static void handle_pc_sub_weight(const twai_message_t& rx)
{
    PcWeightCmd cmd;
    if (!unpack_pc_sub_weight(rx, cmd))
    {
        send_nack(ID_PC_SUB_WEIGHT, 0, NACK_BAD_DLC);
        return;
    }

    if (!live_data.command_active)
        live_data.weight_target_lbs = live_data.est_weight_lbs;

    live_data.weight_target_lbs -= (float)cmd.lbs;
    if (live_data.weight_target_lbs < 0.0f)
        live_data.weight_target_lbs = 0.0f;

    live_data.depth_target_active = false;
    live_data.command_active = true;
    live_data.state = STATE_RUNNING;

    send_ack(ID_PC_SUB_WEIGHT, cmd.seq);
}

/* Handle an absolute depth command from the PC interface.
   The incoming depth is converted from centifeet to feet and 
   validated against the allowed operating range before enabling depth mode. */
static void handle_pc_set_depth(const twai_message_t& rx)
{
    PcDepthCmd cmd;
    if (!unpack_pc_set_depth(rx, cmd))
    {
        send_nack(ID_PC_SET_DEPTH, 0, NACK_BAD_DLC);
        return;
    }

    const float depth_ft = cft_to_ft(cmd.depth_cft);
    static constexpr float MAX_COMMAND_DEPTH_FT = 5.0f; // Limit to max desired depth 

    if (depth_ft < 0.0f || depth_ft > MAX_COMMAND_DEPTH_FT)
    {
        send_nack(ID_PC_SET_DEPTH, cmd.seq, NACK_BAD_VALUE);
        return;
    }

    live_data.depth_target_ft = depth_ft;
    live_data.depth_target_active = true;
    live_data.command_active = true;
    live_data.empty_cmd_active = false;
    live_data.state = STATE_RUNNING;

    send_ack(ID_PC_SET_DEPTH, cmd.seq);
}

// Stop all active command modes and return the controller to idle state.
static void handle_pc_stop(const twai_message_t &rx)
{
    uint8_t seq = 0;
    if (!unpack_pc_simple_seq(rx, seq))
    {
        send_nack(ID_PC_STOP, 0, NACK_BAD_DLC);
        return;
    }

    live_data.command_active = false;
    live_data.empty_cmd_active = false;
    live_data.depth_target_active = false;
    live_data.state = STATE_IDLE;

    send_ack(ID_PC_STOP, seq);
}

/* Start dedicated emptying routine and record the start time so the
   control logic can track emptying progress.*/
static void handle_pc_empty(const twai_message_t &rx)
{
    uint8_t seq = 0;
    if (!unpack_pc_simple_seq(rx, seq))
    {
        send_nack(ID_PC_EMPTY, 0, NACK_BAD_DLC);
        return;
    }

    // Start dedicated empty routine + baseline pressure capture
    live_data.command_active = true;
    live_data.empty_cmd_active = true;
    live_data.depth_target_active = false;
    live_data.empty_cmd_started_ms = millis();
    live_data.state = STATE_EMPTYING;

    send_ack(ID_PC_EMPTY, seq);
}

/* Poll the CAN receive queue and dispatch each message by identifier.
   PC command frames update controller state; sensor-node 
   telemetry updates the shared live system data used by the control loop.*/
void can_update()
{
    if (!s_can_started)
        return;

    twai_message_t rx{};
    while (twai_receive(&rx, 0) == ESP_OK)
    {
        const uint32_t id = rx.identifier;

        if (id == ID_PC_ADD_WEIGHT)
            handle_pc_add_weight(rx);
        else if (id == ID_PC_SUB_WEIGHT)
            handle_pc_sub_weight(rx);
        else if (id == ID_PC_STOP)
            handle_pc_stop(rx);
        else if (id == ID_PC_EMPTY)
            handle_pc_empty(rx);
        else if (id == ID_PC_SET_DEPTH)
            handle_pc_set_depth(rx);

        else if (id == ID_SENSE_TELEM_A)
            (void)unpack_sense_telem_a(rx, live_data);
        else if (id == ID_SENSE_TELEM_B)
            (void)unpack_sense_telem_b(rx, live_data);
        else if (id == ID_SENSE_HEARTBEAT)
            live_data.sense_last_update_ms = millis();
    }
}