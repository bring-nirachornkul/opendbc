"""Offline bench checks for the private Atto 3 lateral port. No bus or device access."""
import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.byd.carcontroller import eps_angle_cap
from opendbc.car.byd.fingerprints import FINGERPRINTS
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import BydFlags, CAR
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.safety.tests.libsafety import libsafety_py as lib


def make_params(with_bsm=True, camera=True, release=False):
  fp = {0: FINGERPRINTS[CAR.BYD_ATTO_3][0].copy(), 2: {0x1E2: 8, 0x316: 8, 0x32D: 8} if camera else {}}
  if not with_bsm:
    fp[0].pop(0x418)
  return CarInterface.get_params(CAR.BYD_ATTO_3, fp, [], True, release, False)


class TestAtto3(unittest.TestCase):
  def setUp(self):
    self.p = CANPacker("byd_atto3")
    self.ci = CarInterface(make_params())
    self.tick = 0
    self.cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    self.cc.cruiseControl.cancel = True
    self.cc.actuators.steeringAngleDeg = 1.0
    self.cc.actuators.accel = 1.0
    self.s = lib.libsafety
    config = self.ci.CP.safetyConfigs[0]
    self.assertEqual(self.s.set_safety_hooks(config.safetyModel.raw, config.safetyParam), 0)
    self.s.init_tests()
    self.ci.update([])  # subscribe lazy DBC messages

  def tearDown(self):
    self.assertFalse(self.s.safety_redundancy_fault)

  def frames(self, brake=False, bsm=True, cruise=3, torque=0, dropout=False, speed=71.3):
    self.tick += 1
    now = self.tick * 10_000_000
    self.s.set_timer(now // 1000)
    messages = [
      ("WHEELSPEED_CLEAN", 0, {"WHEELSPEED_CLEAN": speed}), ("STEER_MODULE_2", 0, {}),
      ("STEERING_TORQUE", 0, {"DRIVER_TORQUE": torque, "LKS_PREPARED": int(dropout), "CRUISE_ACTIVATED": int(dropout)}),
      ("DRIVE_STATE", 0, {"GEAR": 4, "BRAKE_PRESSED": int(brake)}), ("PEDAL", 0, {}),
      ("STALKS", 0, {}), ("METER_CLUSTER", 0, {"SEATBELT_DRIVER": 1}),
      ("ACC_HUD_ADAS", 2, {"ACC_STATE": cruise}), ("ACC_CMD", 2, {}),
      ("LKAS_HUD_ADAS", 2, {"PT3": 1, "HANDS_ON_WHEEL_REQ": 1}),
    ]
    if bsm:
      messages.append(("BSD_RADAR", 0, {"LEFT_APPROACH": 1}))
    frames = [self.p.make_can_msg(*m) for m in messages]
    for packet in frames:
      self.assertTrue(self.s.safety_rx_hook(lib.make_CANPacket(packet[0], packet[2], packet[1])))
    return self.ci.update([(now, frames)])

  def test_profile(self):
    with patch.dict("os.environ", {"USE_OP_LONG": "1", "POC_BTN_ENGAGE": "1", "POC_LONG_TEST_ACCEL": "1"}):
      cp = make_params()
    self.assertFalse(cp.dashcamOnly or cp.openpilotLongitudinalControl or cp.alphaLongitudinalAvailable)
    self.assertTrue(cp.pcmCruise and cp.radarUnavailable and cp.flags & BydFlags.HAS_BSM)
    self.assertFalse(make_params(with_bsm=False).flags & BydFlags.HAS_BSM)
    self.assertTrue(make_params(camera=False).dashcamOnly)
    self.assertTrue(make_params(release=True).dashcamOnly)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, 0x10)
    self.assertAlmostEqual(cp.steerRatio, 19.8, places=5)
    self.assertAlmostEqual(calc_slip_factor(VehicleModel(cp)), -0.00061664791, places=9)

  def test_controller_to_safety(self):
    packets = []
    for _ in range(100):
      cs = self.frames()
      self.assertTrue(cs.canValid and cs.cruiseState.enabled)
      self.assertAlmostEqual(cs.vEgoRaw, 71.3 / 3.6, places=4)
      _, out = self.ci.apply(self.cc.as_reader())
      for addr, data, bus in out:
        self.assertEqual(bus, 0)
        self.assertEqual(sum(data) % 256, 255)
        self.assertTrue(self.s.safety_tx_hook(lib.make_CANPacket(addr, bus, data)))
        if addr == 0x316:
          self.assertTrue(data[4] & 1)  # PT3
          self.assertTrue(data[1] & 4)  # driver warning preserved
        packets.append(addr)
    self.assertEqual(packets, [0x1E2, 0x316] * 50)
    self.assertAlmostEqual(self.s.get_vehicle_speed_max(), 71.3 / 3.6, places=3)
    for addr in (0x32E, 0x3B0):
      for bus in range(3):
        self.assertFalse(self.s.safety_tx_hook(lib.make_CANPacket(addr, bus, bytes(8))))
    self.assertEqual(self.s.safety_fwd_hook(2, 0x32E), 0)

  def test_handover_and_timeout(self):
    self.frames()
    self.assertTrue(self.s.get_controls_allowed())
    for addr in (0x1E2, 0x316, 0x32E):
      self.assertEqual(self.s.safety_fwd_hook(2, addr), 0)
    for _ in range(2):
      _, out = self.ci.apply(self.cc.as_reader())
    self.assertEqual(len(out), 2)
    for packet in out:
      self.assertTrue(self.s.safety_tx_hook(lib.make_CANPacket(packet[0], packet[2], packet[1])))
      self.assertEqual(self.s.safety_fwd_hook(2, packet[0]), -1)
      self.assertEqual(self.s.safety_fwd_hook(2, 0x32E), 0)
    self.s.set_timer(210000)
    for addr in (0x1E2, 0x316):
      self.assertEqual(self.s.safety_fwd_hook(2, addr), 0)

    self.s.set_timer(10001)
    for addr in (0x1E2, 0x316):
      self.assertEqual(self.s.safety_fwd_hook(2, addr), 0)

  def test_corruption_and_disengaged_sender(self):
    self.frames()
    for _ in range(2):
      _, out = self.ci.apply(self.cc.as_reader())
    self.assertEqual(len(out), 2)
    for addr, data, bus in out:
      bad = data[:-1] + bytes([data[-1] ^ 1])
      self.assertFalse(self.s.safety_tx_hook(lib.make_CANPacket(addr, bus, bad)))
      self.assertEqual(self.s.safety_fwd_hook(2, addr), 0)
    self.frames(cruise=0)
    for addr, data, bus in out:
      self.assertFalse(self.s.safety_tx_hook(lib.make_CANPacket(addr, bus, data)))
      self.assertEqual(self.s.safety_fwd_hook(2, addr), 0)

  def test_low_speed_step_limit(self):
    for _ in range(8):
      self.frames(speed=7.)
    for angle in [4.1, -4.1, 2.5]:
      msg = self.p.make_can_msg("STEERING_MODULE_ADAS", 0, {"STEER_REQ": 1, "STEER_REQ_ACTIVE_LOW": 0, "STEER_ANGLE": angle})
      allowed = self.s.safety_tx_hook(lib.make_CANPacket(msg[0], msg[2], msg[1]))
      self.assertEqual(allowed, angle == 2.5)

  def test_idle_stream(self):
    self.cc.latActive = False
    for _ in range(2):
      self.frames(speed=0.)
      _, out = self.ci.apply(self.cc.as_reader())
    self.assertEqual(len(out), 2)
    self.assertEqual(out[0][1][2] & 0x30, 0x10)
    for addr, data, bus in out:
      self.assertTrue(self.s.safety_tx_hook(lib.make_CANPacket(addr, bus, data)))

  def test_brake_and_reengagement(self):
    self.frames()
    self.frames(brake=True)
    self.assertFalse(self.s.get_controls_allowed())
    for _ in range(2):
      self.assertFalse(self.ci.apply(self.cc.as_reader())[1])
    self.frames()
    self.assertFalse(self.s.get_controls_allowed())
    self.frames(cruise=0)
    self.frames()
    self.assertTrue(self.s.get_controls_allowed())
    self.cc.enabled = False
    for _ in range(2):
      self.assertFalse(self.ci.apply(self.cc.as_reader())[1])

  def test_sensor_staleness_and_dropout(self):
    cs = self.frames()
    self.assertTrue(cs.leftBlindspot and not cs.rightBlindspot)
    for _ in range(51):
      cs = self.frames(bsm=False, torque=20, dropout=True)
    self.assertTrue(cs.leftBlindspot and cs.rightBlindspot)
    self.assertTrue(cs.steerFaultTemporary and cs.steeringPressed)
    for _ in range(2):
      self.assertFalse(self.ci.apply(self.cc.as_reader())[1])

  def test_over_limit_and_complement(self):
    self.frames()
    for angle, low in [(4.1, 0), (1.0, 1)]:
      msg = self.p.make_can_msg("STEERING_MODULE_ADAS", 0, {"STEER_REQ": 1, "STEER_REQ_ACTIVE_LOW": low, "STEER_ANGLE": angle})
      self.assertFalse(self.s.safety_tx_hook(lib.make_CANPacket(msg[0], msg[2], msg[1])))
      self.assertEqual(self.s.safety_fwd_hook(2, 0x1E2), 0)

  def test_v2_eps_envelope(self):
    for speed, angle in [(22, 153.6), (19.8, 170), (23, 163.1), (22.2, 148.4), (24, 167.1),
                         (14.2, 244), (22.3, 177.4), (23.7, 161.3), (15.4, 204.9)]:
      self.assertLess(eps_angle_cap(speed / 3.6), angle)
    self.assertGreater(eps_angle_cap(21.7 / 3.6), 125.)
    self.assertEqual(eps_angle_cap(0), 390.)

  def test_ignition(self):
    for gear in range(8):
      packet = self.p.make_can_msg("DRIVE_STATE", 0, {"GEAR": gear})
      self.s.ignition_can_hook(lib.make_CANPacket(packet[0], packet[2], packet[1]))
      self.assertEqual(self.s.get_ignition_can(), gear in (1, 2, 3, 4))
