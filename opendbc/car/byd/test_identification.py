"""Synthetic startup packets through the real car picker. No device, CAN TX or diagnostic I/O."""
import os
from unittest.mock import patch

import pytest

from opendbc.car import car_helpers, structs
from opendbc.car.byd.fingerprints import FINGERPRINTS, FW_VERSIONS
from opendbc.car.byd.values import CAR
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_query_definitions import StdQueries
from opendbc.car.vin import VIN_UNKNOWN

VIN = 'LGX000000R0000000'  # fabricated, no vehicle data
ATTO = CAR.BYD_ATTO_3
PARTIAL = (0x7E0, 0x783, 0x7F2)
CAMERA = {0x1E2: 8, 0x316: 8, 0x32D: 8, 0x32E: 8}
EXTRA = 0x500  # synthetic extra ID, not an observed variant


def replies(addresses=PARTIAL):
  return [structs.CarParams.CarFw(brand='byd', bus=0, ecu=ecu, address=addr, fwVersion=versions[0],
                                  request=[StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST])
          for (ecu, addr, _), versions in FW_VERSIONS[ATTO].items() if addr in addresses]


def startup(*, vin=VIN, fw=None, extra=True, omit=None, wrong=None, transient=False, cached=False, release=False, env=None):
  firmware = replies() if fw is None else fw
  fp = {0: FINGERPRINTS[ATTO][0].copy(), 2: CAMERA.copy()}
  if extra:
    fp[0][EXTRA] = 8
  if omit:
    del fp[omit[0]][omit[1]]
  if wrong:
    fp[wrong[0]][wrong[1]] = 4
  frames = [CanData(a, bytes(n), bus) for bus, ids in fp.items() for a, n in ids.items()]
  packets = iter([[CanData(0x11F, bytes(8), 0)], frames] if transient else [frames])

  def receive(wait_for_one=False):
    return [next(packets, [])] if wait_for_one else []

  def no_send(*_):
    raise AssertionError("no CAN transmission expected")

  cache = structs.CarParams(brand='byd', carVin=VIN, carFw=replies()) if cached else None
  with (patch.dict(os.environ, env or {}, clear=True),
        patch.object(car_helpers, 'get_vin', return_value=(0x7E8, 0, vin)),
        patch.object(car_helpers, 'get_present_ecus', return_value=set()),
        patch.object(car_helpers, 'get_fw_versions_ordered', return_value=firmware)):
    return car_helpers.get_car(receive, no_send, lambda _: None, False, release, cache).CP


def test_regression():
  # Same inputs without the recovery select MOCK, the trigger for carUnrecognized.
  with patch.object(car_helpers, 'match_atto3', return_value=None):
    cp = startup()
    assert cp.brand == 'mock' and cp.dashcamOnly

  cp = startup()
  assert cp.carFingerprint == ATTO and cp.fuzzyFingerprint and cp.fingerprintSource == 'fw'
  assert not cp.dashcamOnly and cp.pcmCruise and not cp.openpilotLongitudinalControl
  assert startup(release=True).dashcamOnly


def test_standard_paths_take_priority():
  with patch.object(car_helpers, 'match_atto3', side_effect=AssertionError):
    cp = startup(extra=False, fw=[], vin=VIN_UNKNOWN)
    assert cp.carFingerprint == ATTO and cp.fingerprintSource == 'can'
    cp = startup(fw=replies([a for _, a, _ in FW_VERSIONS[ATTO]]))
    assert cp.carFingerprint == ATTO and not cp.fuzzyFingerprint
    assert startup(extra=False, omit=(2, 0x316)).dashcamOnly
    assert startup(env={'FINGERPRINT': 'MOCK'}).brand == 'mock'
    with patch.object(car_helpers, 'match_fw_to_car', return_value=(False, {'A', 'B'})):
      assert startup().brand == 'mock'


@pytest.mark.parametrize('vin', [VIN_UNKNOWN, 'LGX', VIN.replace('LGX', 'XYZ'), VIN.replace('R', 'T'), VIN.replace('R', 'I')])
def test_vin_filter(vin):
  assert startup(vin=vin).brand == 'mock'


@pytest.mark.parametrize('missing', PARTIAL)
def test_independent_firmware(missing):
  fw = replies(set(PARTIAL) - {missing})
  assert startup(fw=fw + fw).brand == 'mock'


def test_cached_partial_result_needs_fresh_confirmation():
  assert startup(cached=True).carFingerprint == ATTO
  assert startup(cached=True, fw=[]).brand == 'mock'
  assert startup(cached=True, vin=VIN_UNKNOWN).brand == 'mock'
  assert startup(cached=True, env={'REPLAY': '1'}).brand == 'mock'


def test_reject_weak_or_conflicting_evidence():
  assert startup(fw=[]).brand == 'mock'
  assert startup(env={'SKIP_FW_QUERY': '1'}).brand == 'mock'
  for field, value in [('bus', 2), ('brand', 'other'), ('logging', True), ('subAddress', 1), ('request', [])]:
    fw = replies()
    setattr(fw[0], field, value)
    assert startup(fw=fw).brand == 'mock'
  for addr in (0x783, 0x704):
    conflict = replies([addr])[0]
    conflict.fwVersion = b'bad-fW'
    assert startup(fw=replies() + [conflict]).brand == 'mock'


@pytest.mark.parametrize('key', [(0, a) for a in (0x11F, 0x1F0, 0x1FC, 0x242, 0x342, 0x133, 0x294)] + [(2, a) for a in CAMERA])
def test_required_live_traffic(key):
  assert startup(omit=key).brand == 'mock'
  assert startup(wrong=key).brand == 'mock'


def test_other_length_conflicts():
  assert startup(transient=True).brand == 'mock'
  assert startup(wrong=(0, 0x418)).brand == 'mock'
