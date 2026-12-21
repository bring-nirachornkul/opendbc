import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, rate_limit
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.byd import bydcan
from opendbc.car.byd.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


def eps_angle_cap(v_ego_raw: float) -> float:
  """Largest |wheel angle| in deg the EPS holds in lane keeping at this speed.

  See CarControllerParams.EPS_YAW_LIMIT_DEG_KMH. Never returns more than
  STEER_ANGLE_MAX, and is finite at a standstill.
  """
  v_kmh = max(v_ego_raw * CV.MS_TO_KPH, 1.0)
  return min(CarControllerParams.EPS_YAW_LIMIT_DEG_KMH / v_kmh,
             CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)


def get_safety_CP():
  from opendbc.car.byd.interface import CarInterface
  return CarInterface.get_non_essential_params("BYD_ATTO_3")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.0
    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    hud_control = CC.hudControl

    if self.frame % CarControllerParams.STEER_STEP:
      new_angle = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                              CS.out.steeringAngleDeg, CC.latActive, CarControllerParams, self.VM)
      # v2 comfort limit and the measured EPS envelope only reduce the
      # requested angle. Retain the v1.0 vehicle model and inactive tracking.
      if CC.latActive:
        max_rate = float(np.interp(CS.out.vEgoRaw, [3.0, 10.0], [2.5, 3.0]))
        limited = rate_limit(new_angle, self.apply_angle_last, -max_rate, max_rate)
        cap = min(get_max_angle_vm(max(CS.out.vEgoRaw, 1), self.VM, CarControllerParams), eps_angle_cap(CS.out.vEgoRaw))
        new_angle = float(np.clip(limited, -cap, cap))
      self.apply_angle_last = new_angle

      # Camera messages pass through when disengaged. While enabled at
      # standstill the EPS still needs the 50 Hz stream with STEER_REQ=0.
      if (CC.enabled and not self.CP.dashcamOnly and not self.CP.passive and CS.out.canValid and CS.lkas_hud and
          CS.out.cruiseState.enabled and not CS.out.brakePressed and not CS.out.steerFaultTemporary and not CS.out.steeringDisengage):
        cntr = (self.frame // 2) % 16
        can_sends.append(bydcan.create_steering_control(self.packer, self.apply_angle_last, CC.latActive, cntr))
        can_sends.append(bydcan.create_lkas_hud(self.packer, CC.latActive, cntr, CS.lkas_hud, hud_control))

    # Stock ACC owns speed, braking and button handling.
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = float(self.apply_angle_last)
    self.frame += 1
    return new_actuators, can_sends
