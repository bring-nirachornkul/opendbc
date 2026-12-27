"""Atto 3 startup identification. This module does not send diagnostic requests."""
from opendbc.car.byd.fingerprints import FINGERPRINTS, FW_VERSIONS
from opendbc.car.byd.values import CAR
from opendbc.car.fw_query_definitions import StdQueries
from opendbc.car.vin import is_valid_vin

CHASSIS = {0x11F: 5, 0x1F0: 8, 0x1FC: 8, 0x242: 8, 0x342: 8}
CAMERA = {0x1E2: 8, 0x316: 8, 0x32D: 8}
# The fallback also needs the stalks, instrument cluster and stock ACC command.
REQUIRED = {0: {**CHASSIS, 0x133: 8, 0x294: 8}, 2: {**CAMERA, 0x32E: 8}}
KNOWN = FINGERPRINTS[CAR.BYD_ATTO_3][0]
FIRMWARE = {addr: versions for (_, addr, sub), versions in FW_VERSIONS[CAR.BYD_ATTO_3].items() if sub is None}
REQUIRED_FW = {0x7E0, 0x783, 0x7F2}  # VCU, EPS and forward radar


def layout_matches(finger: dict) -> bool:
  return CHASSIS.items() <= finger.get(0, {}).items() and CAMERA.items() <= finger.get(2, {}).items()


def match_atto3(vin: str, car_fw, finger: dict) -> str | None:
  # V2 accepted the manufacturer and model year alone. They are only a filter.
  if not is_valid_vin(vin) or vin[:3] != 'LGX' or vin[9] not in 'NPRS':
    return None

  # Require the same live wiring as P1 plus the other messages read by
  # CarState. An extra ID can eliminate the legacy CAN match, but a known ID
  # with a different length is incompatible even if its ECU replies match.
  if any(not ids.items() <= finger.get(bus, {}).items() for bus, ids in REQUIRED.items()):
    return None
  if any(addr in KNOWN and KNOWN[addr] != size for addr, size in finger[0].items()):
    return None

  # Standard fuzzy matching excludes EPS and radar as they can be shared.
  # Here both must agree with a known VCU and the live two-bus fingerprint.
  # Any conflicting reply at a known BYD address vetoes this fallback.
  matched = set()
  for fw in car_fw:
    if fw.brand != 'byd' or fw.logging or fw.bus != 0 or fw.subAddress or fw.address not in FIRMWARE:
      continue
    if list(fw.request) != [StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST] or fw.fwVersion not in FIRMWARE[fw.address]:
      return None
    matched.add(fw.address)
  return str(CAR.BYD_ATTO_3) if REQUIRED_FW <= matched else None
