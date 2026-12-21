#ifndef SAFETY_MODES_BYD_H
#define SAFETY_MODES_BYD_H

#include "opendbc/safety/declarations.h"

static uint8_t byd_get_counter(const CANPacket_t *msg) {
  // Speed uses the high nibble; cruise status uses the low nibble.
  return (msg->addr == 0x1F0U) ? (msg->data[6] >> 4) : (msg->data[6] & 0xFU);
}

static uint32_t byd_get_checksum(const CANPacket_t *msg) {
  return msg->data[7];
}

static uint32_t byd_compute_checksum(const CANPacket_t *msg) {
  uint8_t sum = 0;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  return 0xFFU - (uint32_t)sum;
}

static void byd_rx_hook(const CANPacket_t *msg) {
  // Steering angle: 0.1 deg/LSB, signed
  if (msg_matches(msg, 0x11FU, 0U)) {
    int angle_meas_new = to_signed(GET_BYTES_LE(msg, 0, 2), 16);  // STEER_ANGLE_2
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // Vehicle speed: 0.0713 kph/LSB (v2 Atto 3)
  if (msg_matches(msg, 0x1F0U, 0U)) {
    uint32_t speed = GET_BYTES_LE(msg, 0, 2);  // WHEELSPEED_CLEAN
    safety.vehicle_moving = speed > 0U;
    UPDATE_VEHICLE_SPEED((float)speed * 0.0713f * KPH_TO_MS);
  }

  // Gas and brake pressed
  if (msg_matches(msg, 0x242U, 0U)) {
    safety.brake_pressed = GET_BIT(msg, 37U);   // BRAKE_PRESSED
  }

  if (msg_matches(msg, 0x342U, 0U)) {
    safety.gas_pressed = msg->data[0] > 10U;  // PEDAL.GAS_PEDAL > 0.10
  }

  // Cruise state
  if (msg_matches(msg, 0x32DU, 2U)) {
    // ACC_STATE: 0=OFF, 2=ACC_ON, 3=ACC_ACTIVE, 5=FORCE_ACCEL, 7=ERROR
    uint8_t acc_state = (msg->data[2] >> 3) & 0x7U;
    bool acc_on = (acc_state == 3U) || (acc_state == 5U);
    // The v2 controller sends nothing while disabled. Anchor the first
    // request to the measured wheel instead of the previous engagement.
    if (!acc_on || !safety.cruise_engaged_prev) {
      safety.byd_steer_seen = false;
      safety.byd_hud_seen = false;
    }
    if (acc_on && !safety.cruise_engaged_prev) {
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -3900, 3900);
    }
    pcm_cruise_check(acc_on);
    if (safety.brake_pressed) {
      exit_controls();
    }
  }
}

static bool byd_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits BYD_STEERING_LIMITS = {
    .max_angle = 3900,  // 390 deg
    .angle_deg_to_can = 10.0f,
    .frequency = 50U,
  };

  // NOTE: based off BYD_ATTO_3 to match openpilot
  const AngleSteeringParams BYD_STEERING_PARAMS = {
    .slip_factor = -0.0006166479109059387f,  // calc_slip_factor(VM)
    .steer_ratio = 19.8f,
    .wheelbase = 2.72f,
  };

  const bool v2 = GET_FLAG(safety_setup.current_safety_param, 0x10U);
  // If stock frames are passing, never add a second stream. Reject
  // corrupted frames before they can affect either steering or forwarding.
  if (v2 && (!safety.controls_allowed || (byd_get_checksum(msg) != byd_compute_checksum(msg)))) {
    return false;
  }
  bool tx = true;

  // Steering control: 0.1 deg/LSB, signed
  if (msg->addr == 0x1E2U) {
    int desired_angle = to_signed(GET_BYTES_LE(msg, 3, 2), 16);  // STEER_ANGLE
    bool steer_req = GET_BIT(msg, 21U);  // STEER_REQ

    // v2 also caps the per-frame step at 4 degrees, and the error above
    // 3 m/s at 50 degrees. Keep the stricter v1.0 model bounds as well.
    const bool step_violation = safety_max_limit_check(desired_angle, safety.desired_angle_last + 40, safety.desired_angle_last - 40);
    const bool error_violation = (vehicle_speed_ms(safety.vehicle_speed.min) > 3.0f) &&
                                 safety_max_limit_check(desired_angle, safety.angle_meas.max + 500, safety.angle_meas.min - 500);
    bool vm_violation = steer_angle_cmd_checks_vm(desired_angle, steer_req, BYD_STEERING_LIMITS, BYD_STEERING_PARAMS);
    // Complementary request bit must agree with STEER_REQ.
    if (vm_violation || (steer_req == GET_BIT(msg, 20U)) || (v2 && steer_req && (step_violation || error_violation))) {
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -3900, 3900);
      tx = false;
    }
  }

  // Only an accepted replacement may suppress the corresponding camera frame.
  if (tx && safety.controls_allowed && !safety.relay_malfunction) {
    if (msg->addr == 0x1E2U) {
      safety.byd_steer_ts = safety_ts;
      safety.byd_steer_seen = true;
    } else if (msg->addr == 0x316U) {
      safety.byd_hud_ts = safety_ts;
      safety.byd_hud_seen = true;
    } else {
      // No other TX address is allowed.
    }
  }
  return tx;
}

static bool byd_fwd_hook(int bus_num, int addr) {
  // Stock ACC and AEB always pass. Never block stock steering on an ACC
  // engagement alone, e.g. when driver monitoring prevents OP engagement.
  bool block = false;
  // Expire the validity bits too so a wrap of the microsecond timer
  // cannot make a long-expired replacement appear current again.
  if (!safety.controls_allowed || (safety_get_ts_elapsed(safety_ts, safety.byd_steer_ts) >= 200000U)) {
    safety.byd_steer_seen = false;
  }
  if (!safety.controls_allowed || (safety_get_ts_elapsed(safety_ts, safety.byd_hud_ts) >= 200000U)) {
    safety.byd_hud_seen = false;
  }
  if ((bus_num == 2) && safety.controls_allowed) {
    if (addr == 0x1E2) {
      block = safety.byd_steer_seen;
    } else if (addr == 0x316) {
      block = safety.byd_hud_seen;
    } else {
      // Stock camera owns all remaining channels.
    }
  }
  return block;
}

static safety_config byd_init(uint16_t param) {
  SAFETY_UNUSED(param);

  static const CanMsg BYD_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true, .disable_static_blocking = true},   // STEERING_MODULE_ADAS (lateral steering command)
    {0x316, 0, 8, .check_relay = true, .disable_static_blocking = true},   // LKAS_HUD_ADAS (dash HUD)
  };

  static const RxCheck byd_rx_checks[] = {
    {.msg = {{0x342, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // PEDAL
    {.msg = {{0x11F, 0, 5, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // STEER_MODULE_2 (steering angle)
    {.msg = {{0x1F0, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // WHEELSPEED_CLEAN (vehicle speed)
    {.msg = {{0x242, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // DRIVE_STATE (gas and brake pressed)
    {.msg = {{0x32D, 2, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ACC_HUD_ADAS (cruise state)
  };

  return BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
  .get_counter = byd_get_counter,
  .get_checksum = byd_get_checksum,
  .compute_checksum = byd_compute_checksum,
};

#endif  // SAFETY_MODES_BYD_H
