#ifndef SAFETY_MODES_CHRYSLER_CUSW_H
#define SAFETY_MODES_CHRYSLER_CUSW_H

#include "opendbc/safety/modes/chrysler_common.h"

static const int CHRYSLER_CUSW_MAX_RAMP_FRAMES = 90;

static safety_config chrysler_cusw_init(uint16_t param) {
  SAFETY_UNUSED(param);
  // Tracks the last accepted torque for ramp-down on disengage.
  // When controls are disallowed, CUSW must ramp torque to zero at 3..4 units/frame
  // before clearing the LKAS active bit, to avoid EPS faults.
  safety.chrysler_cusw_torque_last = 0;
  safety.chrysler_cusw_ramp_frames = 0;

  static const CanMsg CHRYSLER_CUSW_TX_MSGS[] = {
    {0x1F6U, 0, 4, .check_relay = true},
    {0x5DCU, 0, 4, .check_relay = true},
    {0x2FAU, 0, 3, .check_relay = false},
  };

  static const RxCheck chrysler_cusw_rx_checks[] = {
    {.msg = {{0x1E4U, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1E8U, 0, 5, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1ECU, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1FEU, 0, 5, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x2ECU, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  return BUILD_SAFETY_CFG(chrysler_cusw_rx_checks, CHRYSLER_CUSW_TX_MSGS);
}

static void chrysler_cusw_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, 0x1ECU, 0U)) {
    // Signal: EPS_STATUS.TORQUE_MOTOR
    int torque_meas_new = from_offset(GET_BYTES_BE(msg, 3, 2) & 0xFFFU, 2048);
    update_sample(&safety.torque_meas, torque_meas_new);
  }

  if (msg_matches(msg, 0x2ECU, 0U)) {
    // Signal: ACC_CONTROL.ACC_ACTIVE
    bool cruise_engaged = GET_BIT(msg, 7U);
    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x1E4U, 0U)) {
    // Signal: BRAKE_1.VEHICLE_SPEED
    safety.vehicle_moving = (GET_BYTES_BE(msg, 4, 2) & 0xFFFU) != 0U;
  }

  if (msg_matches(msg, 0x1FEU, 0U)) {
    // Signal: ACCEL_GAS.GAS_HUMAN
    safety.gas_pressed = msg->data[1] != 0U;
  }

  if (msg_matches(msg, 0x1E8U, 0U)) {
    // Signal: BRAKE_3.DRIVER_BRAKE_SWITCH
    safety.brake_pressed = GET_BIT(msg, 18U);
  }
}

static bool chrysler_cusw_tx_hook(const CANPacket_t *msg) {
  static const TorqueSteeringLimits CHRYSLER_CUSW_STEERING_LIMITS = {
    .max_torque = 310,  // TODO: Testing higher CUSW max torque (was 290; 290 held >13.5s with 0 LKAS faults) to find hardware ceiling
    .max_rt_delta = 150,
    .max_rate_up = 4,
    .max_rate_down = 4,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  bool tx = true;

  if (msg->addr == 0x1F6U) {
    // Signal: LKAS_COMMAND.STEERING_TORQUE
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) >> 5, 1024);

    // Signal: LKAS_COMMAND.LKAS_CONTROL_BIT
    const bool steer_req = GET_BIT(msg, 12U);

    if (safety.controls_allowed) {
      safety.chrysler_cusw_ramp_frames = 0;
      // Normal operation: use standard torque checks
      if (steer_torque_cmd_checks(desired_torque, steer_req, CHRYSLER_CUSW_STEERING_LIMITS)) {
        tx = false;
        safety.chrysler_cusw_torque_last = 0;
      } else {
        safety.chrysler_cusw_torque_last = desired_torque;
      }
    } else if (safety.chrysler_cusw_torque_last != 0) {
      safety.chrysler_cusw_ramp_frames++;
      if (safety.chrysler_cusw_ramp_frames > CHRYSLER_CUSW_MAX_RAMP_FRAMES) {
        // Hard cutoff: never allow prolonged torque after controls are disallowed
        safety.chrysler_cusw_torque_last = 0;
        safety.desired_torque_last = 0;
        safety.rt_torque_last = 0;
        safety.chrysler_cusw_ramp_frames = 0;
        tx = (desired_torque == 0);
      } else {
        // Ramp-down: torque must move toward zero by at least (max_rate_down - 1) and at most max_rate_down per frame
        bool violation = false;
        const int max_delta = CHRYSLER_CUSW_STEERING_LIMITS.max_rate_down;
        const int min_delta = max_delta - 1;

        if (safety.chrysler_cusw_torque_last > 0) {
          const int max_allowed = (safety.chrysler_cusw_torque_last > min_delta) ? (safety.chrysler_cusw_torque_last - min_delta) : 0;
          violation |= (desired_torque > max_allowed);
          violation |= (desired_torque < (safety.chrysler_cusw_torque_last - max_delta));
          violation |= (desired_torque < 0);
        } else {
          const int min_allowed = (safety.chrysler_cusw_torque_last < -min_delta) ? (safety.chrysler_cusw_torque_last + min_delta) : 0;
          violation |= (desired_torque < min_allowed);
          violation |= (desired_torque > (safety.chrysler_cusw_torque_last + max_delta));
          violation |= (desired_torque > 0);
        }

        // LKAS active bit must be set while commanding non-zero torque
        violation |= (desired_torque != 0) && !steer_req;

        // Keep global state synced with ramp-down so re-engage (including mid-ramp) is clean
        // and a 1-frame pipeline delay on disengage only drops that frame instead of blocking the whole ramp-down
        if (violation) {
          tx = false;
        } else {
          safety.chrysler_cusw_torque_last = desired_torque;
          safety.desired_torque_last = desired_torque;
          safety.rt_torque_last = desired_torque;
          if (desired_torque == 0) {
            safety.chrysler_cusw_ramp_frames = 0;
          }
        }
      }
    } else {
      // Ramp-down complete or never started: torque must be zero
      safety.chrysler_cusw_ramp_frames = 0;
      if (desired_torque != 0) {
        tx = false;
      }
    }
  }

  if (msg->addr == 0x2FAU) {
    // Signal: CRUISE_BUTTONS (only one button press allowed at a time)
    const uint16_t btn_bits = ((uint16_t)(msg->data[1] & 0x0FU) << 8) | msg->data[0];
    const bool is_cancel = (btn_bits == 0x0001U);
    const bool is_dist_dec = (btn_bits == 0x0002U);
    const bool is_accel = (btn_bits == 0x0004U);
    const bool is_decel = (btn_bits == 0x0008U);
    const bool is_resume = (btn_bits == 0x0010U);
    const bool is_dist_inc = (btn_bits == 0x0100U);
    const bool allowed = is_cancel || ((is_resume || is_accel || is_decel || is_dist_inc || is_dist_dec) && safety.controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }

  return tx;
}

static uint8_t chrysler_cusw_get_counter(const CANPacket_t *msg) {
  uint32_t counter_byte = GET_LEN(msg) - 2U;
  return (uint8_t)(msg->data[counter_byte] & 0xFU);
}

const safety_hooks chrysler_cusw_hooks = {
  .init = chrysler_cusw_init,
  .rx = chrysler_cusw_rx_hook,
  .tx = chrysler_cusw_tx_hook,
  .get_counter = chrysler_cusw_get_counter,
  .get_checksum = chrysler_get_checksum,
  .compute_checksum = chrysler_compute_checksum,
};

#endif  // SAFETY_MODES_CHRYSLER_CUSW_H
