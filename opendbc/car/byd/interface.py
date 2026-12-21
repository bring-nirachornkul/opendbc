from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.values import BydFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "byd"

    # v2 uses a chassis bus, a separate camera bus and a silent radar tap.
    # Firmware or a fixed fingerprint alone cannot establish this wiring.
    chassis = {0x11F: 5, 0x1F0: 8, 0x1FC: 8, 0x242: 8, 0x342: 8}
    camera = {0x1E2: 8, 0x316: 8, 0x32D: 8}
    layout_matches = chassis.items() <= fingerprint.get(0, {}).items() and camera.items() <= fingerprint.get(2, {}).items()
    ret.dashcamOnly = is_release or not layout_matches
    if fingerprint.get(0, {}).get(0x418) == 8:
      ret.flags |= BydFlags.HAS_BSM.value
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd, 0x10)]
    ret.pcmCruise = True
    ret.openpilotLongitudinalControl = False

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.4

    ret.radarUnavailable = True
    ret.alphaLongitudinalAvailable = False

    return ret
