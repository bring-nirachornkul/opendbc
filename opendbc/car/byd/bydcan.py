def byd_checksum(address: int, sig, d: bytearray) -> int:
  return (~sum(d[:7])) & 0xFF


def create_steering_control(packer, apply_angle: float, lat_active: bool, counter: int):
  values = {
    "STEER_REQ": 1 if lat_active else 0,
    "STEER_REQ_ACTIVE_LOW": 0 if lat_active else 1,
    "STEER_ANGLE": apply_angle,
    "ANGLE_RATE_LIMIT_UPPER": 251 if lat_active else 0,
    "ANGLE_RATE_LIMIT_LOWER": -252 if lat_active else 0,
    "E2E_ALIVE_1": 1,
    "E2E_ALIVE_2": 1,
    "SET_ME_FF": 0xFF,
    "SET_ME_F": 0xF,
    "COUNTER": counter,
  }
  return packer.make_can_msg("STEERING_MODULE_ADAS", 0, values)


def create_lkas_hud(packer, lat_active: bool, counter: int, stock_lkas_hud: dict, hud_control):
  # 0x316 is a validated safety frame: the ADAS modules cross-check its exact bit
  # pattern every frame and fail-safe on any mismatch (AEB/ACC/LKS/LDWS "limited" +
  # latched DTCs across 8 modules). Pass every stock
  # bit through untouched - including HANDS_ON_WHEEL_REQ, the camera's hands-on nag.
  values = {**stock_lkas_hud, "COUNTER": counter}
  if lat_active:
    # Assert ONLY the on-car-proven active bits (pattern a000ff1f29), preserving every
    # other stock bit inside these multi-bit fields:
    # - bit 37 set / bit 36 cleared (low 2 bits of LKAS_STATE): the EPS-arming pair;
    #   without them the EPS sees "LKAS disabled" and refuses to actuate. Bits 38-39
    #   (stock state, e.g. fault flags) pass through.
    # - bits 5/35 (high bit of LANE_STATE): lane bits the stock camera sets when it
    #   steers (this DBC's GREEN=1/ORANGE=2 labels don't match this car). Bits 4/34
    #   pass through. No other bit may change until proven on-car.
    values["LKAS_STATE"] = (int(stock_lkas_hud["LKAS_STATE"]) & 0b1100) | 0b0010
    values["LEFT_LANE_STATE"] = int(stock_lkas_hud["LEFT_LANE_STATE"]) | 2
    values["RIGHT_LANE_STATE"] = int(stock_lkas_hud["RIGHT_LANE_STATE"]) | 2

  return packer.make_can_msg("LKAS_HUD_ADAS", 0, values)
