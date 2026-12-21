from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, structs
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = structs.CarParams.Ecu


class BydFlags(IntFlag):
  HAS_BSM = 1


class CarControllerParams:
  STEER_STEP = 2  # Angle command is sent at 50 Hz

  # MAX_LATERAL_ACCEL and MAX_LATERAL_JERK use the upstream defaults, about 3.6, which is
  # the ISO value plus an allowance for average road bank. The EPS itself stops lane
  # keeping first below 47.8 km/h - see EPS_YAW_LIMIT_DEG_KMH.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    390,  # deg
    # Angle-rate limit per 20 ms frame. It prevents an EPS fault and gives low-speed comfort.
    # The stock Veoneer camera uses a maximum of 4.8. A value of 5 gives 29 deg spikes and an
    # unsteady wheel, so 3 stays inside the stock range.
    MAX_ANGLE_RATE=3,  # deg/20ms
  )

  # EPS lane-keeping authority limit, as (wheel angle in deg) x (speed in km/h).
  # cap_deg = EPS_YAW_LIMIT_DEG_KMH / speed_kmh. The product is proportional to yaw rate,
  # so this is a constant-yaw-rate limit. Past its own limit the EPS stops following the
  # command, holds its echoed TARGET_ANGLE, then drops lane keeping and latches STATE 11
  # about 0.5 s later - the "Turn Exceeds Steering Limit" + "Steering Assist Temporarily
  # Unavailable" pair, mid-corner.
  # The EPS drops lane keeping at a product of 3155 and above. 3000 keeps a margin under
  # it. test_atto3_v2.py holds the observed drop-out points and fails if this constant
  # rises above any of them.
  # Bounded in speed: STEER_ANGLE_MAX is tighter under 7.7 km/h and the ISO lateral-accel
  # limiter above is tighter over 47.8 km/h, so this clamp acts only between the two. It
  # is 16 % tighter than the lateral-accel limiter at 40 km/h and 6 % at 45 km/h. If that
  # costs cornering authority, add a speed ceiling. Do not raise the constant.
  EPS_YAW_LIMIT_DEG_KMH = 3000

  # Preserve the upstream hard disengage in addition to the v2 override signal.
  STEER_DRIVER_DISENGAGE = 30
  # Driver-torque override threshold, in Nm, on 0x1FC STEERING_TORQUE.DRIVER_TORQUE.
  # steeringPressed uses this signal. DRIVER_TORQUE has a median of 1.3 Nm while openpilot
  # steers, so 18 Nm is clear of hands-on noise and still detects a sustained fight.
  STEER_DRIVER_TORQUE_OVERRIDE_NM = 18


@dataclass
class BydCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class BydPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'byd_atto3',
  })


class CAR(Platforms):
  BYD_ATTO_3 = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 2022-25")],
    CarSpecs(wheelbase=2.72, steerRatio=19.8),
  )


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    # BYD ECUs don't answer MANUFACTURER_SOFTWARE_VERSION (0xF188, NRC on all 24
    # bus-0 ECUs of a real Atto 3); they do answer SUPPLIER_SOFTWARE_VERSION (0xF195)
    Request(
      [StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.SUPPLIER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
  ],
  # the MPC camera answers OBD DTC scans but not the bus-0 DID sweep, so its FW may be missing
  non_essential_ecus={Ecu.fwdCamera: [CAR.BYD_ATTO_3]},
  # BYD F195 supplier-software-version payloads are 6 raw bytes (BCD-ish date +
  # revision fields, not ASCII) - see fingerprints.py. Full-match any 6 bytes.
  fw_version_regex=rb"[\x00-\xff]{6}",
)


DBC = CAR.create_dbc_map()
