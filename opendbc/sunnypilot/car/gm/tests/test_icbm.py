"""CC-long on the K2XX Sierra: the GM consumer for sunnypilot's Intelligent Cruise Button Management.

ICBM decides increase/decrease; this consumer turns that into RES/SET taps on 0x1E1, on the
powertrain bus (no camera behind the harness), with the counter the ECM expects next after the BCM's.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.values import CanBus
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.gm.icbm import MAX_SET_SPEED, MIN_SET_SPEED, TAP_SPACING_S, min_set_speed
from opendbc.sunnypilot.car.gm.tests.test_no_camera import CAMERA_CONTROL_CAR, NO_CAMERA_CAR, DT_NANOS, button_frame, make_ci
from opendbc.sunnypilot.car.gm.values_ext import GMSafetyFlagsSP

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
PT_PACKER = CANPacker("gm_global_a_powertrain_generated")

# Real 0x1E1 frames from the '15's parked capture (exchange/files/2026-12-14-button-capture-15), by counter
REAL_15_RES = {0: "000000010020EF", 1: "000000010125DE", 2: "00000001022ACD", 3: "00000001032FBC"}
REAL_15_SET = {0: "000000010030DF", 1: "000000010135CE", 2: "00000001023ABD", 3: "00000001033FAC"}
REAL_15 = {2: {k: bytes.fromhex(v.replace(" ", "")) for k, v in REAL_15_RES.items()},
           3: {k: bytes.fromhex(v.replace(" ", "")) for k, v in REAL_15_SET.items()}}


def cruise_frame(active, set_speed_mph):
  return CanData(*PT_PACKER.make_can_msg("ECMCruiseControl", 0, {"CruiseActive": int(active),
                                                                  "CruiseSetSpeed": set_speed_mph * CV.MPH_TO_KPH}))


def run(car, send_button, frames=300, enabled=True, cruise_active=True, set_speed_mph=50, cancel=False, driver_button=1):
  """Return [(bcm_counter, addr, dat, bus)] for every 0x1E1 the car sends."""
  CI = make_ci(car)
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.cruiseControl.cancel = cancel
  CC = CC.as_reader()
  CC_SP = structs.CarControlSP()
  CC_SP.intelligentCruiseButtonManagement.sendButton = send_button
  out = []
  for i in range(frames):
    t = (i + 1) * DT_NANOS
    ctr = (i * 10 // 31) % 4  # BCM 0x1E1 every ~31 ms vs the 10 ms controls loop
    CI.update([(t, [CanData(0x1E1, button_frame(ctr, driver_button), 0), cruise_frame(cruise_active, set_speed_mph)])])
    _, sends = CI.apply(CC, CC_SP, t)
    out += [(ctr, addr, dat, bus) for addr, dat, bus in sends if addr == 0x1E1]
  return out, CI


class TestGMICBM(unittest.TestCase):
  def test_availability_and_safety_flag(self):
    CI = make_ci(NO_CAMERA_CAR)
    assert CI.CP_SP.intelligentCruiseButtonManagementAvailable
    assert CI.CP_SP.safetyParam & GMSafetyFlagsSP.CC_LONG
    control = make_ci(CAMERA_CONTROL_CAR)
    assert not control.CP_SP.intelligentCruiseButtonManagementAvailable
    assert not control.CP_SP.safetyParam & GMSafetyFlagsSP.CC_LONG

  def test_taps_bus_counter_button(self):
    for send, button in ((SendButtonState.increase, 2), (SendButtonState.decrease, 3)):
      sent, _ = run(NO_CAMERA_CAR, send)
      assert sent, send
      for bcm_ctr, _, dat, bus in sent:
        assert bus == CanBus.POWERTRAIN
        assert dat[4] & 0x3 == (bcm_ctr + 1) % 4
        assert (dat[5] >> 4) & 0x7 == button

  def test_taps_match_real_15_bytes(self):
    for send, button in ((SendButtonState.increase, 2), (SendButtonState.decrease, 3)):
      sent, _ = run(NO_CAMERA_CAR, send, frames=800)
      seen = set()
      for _, _, dat, _ in sent:
        assert dat == REAL_15[button][dat[4] & 0x3], dat.hex()
        seen.add(dat[4] & 0x3)
      assert seen == {0, 1, 2, 3}, (send, seen)

  def test_tap_spacing(self):
    frames = 1000
    sent, _ = run(NO_CAMERA_CAR, SendButtonState.increase, frames=frames)
    # one tap per TAP_SPACING_S at most
    assert len(sent) <= frames * 0.01 / TAP_SPACING_S + 1
    assert len(sent) >= frames * 0.01 / TAP_SPACING_S * 0.8

  def test_nothing_without_request(self):
    sent, _ = run(NO_CAMERA_CAR, SendButtonState.none)
    assert not sent

  def test_nothing_when_not_enabled(self):
    sent, _ = run(NO_CAMERA_CAR, SendButtonState.increase, enabled=False, cruise_active=False)
    assert not sent

  def test_nothing_when_cruise_off(self):
    # RES or SET with cruise off would resume or engage cruise
    sent, _ = run(NO_CAMERA_CAR, SendButtonState.increase, cruise_active=False)
    assert not sent

  def test_cancel_wins(self):
    sent, _ = run(NO_CAMERA_CAR, SendButtonState.increase, cancel=True)
    assert sent
    assert all((dat[5] >> 4) & 0x7 == 6 for _, _, dat, _ in sent)

  def test_min_set_speed(self):
    # PCM floor is 24 mph, but on the K2XX minSteerSpeed (40 mph) is higher and wins:
    # CC-long must not slow the truck into the band where the EPS ignores steering
    assert round(MIN_SET_SPEED * CV.MS_TO_MPH) == 24
    _, CI = run(NO_CAMERA_CAR, SendButtonState.none, frames=1)
    floor_mph = round(min_set_speed(CI.CP) * CV.MS_TO_MPH)
    assert floor_mph == 40
    for mph in (floor_mph, floor_mph - 1, 24):
      sent, _ = run(NO_CAMERA_CAR, SendButtonState.decrease, set_speed_mph=mph)
      assert not sent, mph
    assert run(NO_CAMERA_CAR, SendButtonState.decrease, set_speed_mph=floor_mph + 1)[0]
    # increase is still allowed at and below the floor
    assert run(NO_CAMERA_CAR, SendButtonState.increase, set_speed_mph=floor_mph)[0]
    assert run(NO_CAMERA_CAR, SendButtonState.increase, set_speed_mph=30)[0]

  def test_min_set_speed_is_pcm_floor_without_steer_floor(self):
    CP = structs.CarParams()
    CP.minSteerSpeed = 3.0
    assert min_set_speed(CP) == MIN_SET_SPEED

  def test_max_set_speed(self):
    cap_mph = round(MAX_SET_SPEED * CV.MS_TO_MPH)
    assert not run(NO_CAMERA_CAR, SendButtonState.increase, set_speed_mph=cap_mph)[0]
    assert run(NO_CAMERA_CAR, SendButtonState.increase, set_speed_mph=cap_mph - 1)[0]
    assert run(NO_CAMERA_CAR, SendButtonState.decrease, set_speed_mph=cap_mph)[0]

  def test_control_car_never_taps(self):
    for send in (SendButtonState.increase, SendButtonState.decrease):
      assert not run(CAMERA_CONTROL_CAR, send)[0]

  def test_taps_pass_panda_safety(self):
    CI = make_ci(NO_CAMERA_CAR)
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
    safety.set_safety_hooks(CarParams.SafetyModel.gm, CI.CP.safetyConfigs[0].safetyParam)
    safety.init_tests()
    packer = CANPackerSafety("gm_global_a_powertrain_generated")
    for send in (SendButtonState.increase, SendButtonState.decrease):
      sent, _ = run(NO_CAMERA_CAR, send, frames=100)
      assert sent
      for engaged, allowed in ((True, True), (True, False), (False, True)):
        safety.safety_rx_hook(packer.make_can_msg_safety("ECMCruiseControl", 0, {"CruiseActive": engaged}))
        safety.set_controls_allowed(allowed)
        for _, addr, dat, bus in sent:
          assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)) == (engaged and allowed)
          assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, CanBus.CAMERA, dat))
    assert not safety.get_relay_malfunction()


if __name__ == "__main__":
  unittest.main()
