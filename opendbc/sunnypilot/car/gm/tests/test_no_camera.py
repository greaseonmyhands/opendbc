"""NO_CAMERA: GM NON_ACC platforms with no LKA camera behind the harness (K2XX Sierra).

On these trucks panda bus 2 carries nothing, so the camera-side reads that camera-harness
GM cars rely on (ASCMLKASteeringCmd 0x180 counter sync, AEBCmd 0x320) must not be made:
an unanswered read keeps canValid false forever and openpilot never engages.
"""
import unittest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.values import CAR, CanBus, CarControllerParams
from opendbc.sunnypilot.car.gm.values_ext import GMFlagsSP, GMSafetyFlagsSP

NO_CAMERA_CAR = CAR.GMC_SIERRA_NON_ACC_K2XX
CAMERA_CONTROL_CAR = CAR.CHEVROLET_SUBURBAN_NON_ACC_11TH_GEN  # NON_ACC with a real camera behind the harness
DT_NANOS = 10_000_000
PT_PACKER = CANPacker("gm_global_a_powertrain_generated")


def make_ci(car):
  CI_cls = interfaces[car]
  CP = CI_cls.get_params(car, gen_empty_fingerprint(), [], False, False, False)
  CP_SP = CI_cls.get_params_sp(CP, car, gen_empty_fingerprint(), [], False, False, False)
  return CI_cls(CP, CP_SP)


def run_inactive(car, frames):
  """Drive the interface with an empty bus 0/2, echoing our own sends on loopback (bus 128) like the panda does."""
  CI = make_ci(car)
  CC, CC_SP = structs.CarControl().as_reader(), structs.CarControlSP()
  sent_180, echo = 0, []
  for i in range(frames):
    t = (i + 1) * DT_NANOS
    CS, _ = CI.update([(t, echo)])
    _, sends = CI.apply(CC, CC_SP, t)
    echo = [CanData(addr, dat, bus + 128) for addr, dat, bus in sends if addr == 0x180]
    sent_180 += len(echo)
  return CI, CS, sent_180


class TestGMNoCamera(unittest.TestCase):
  def test_flag_assignment(self):
    assert NO_CAMERA_CAR.config.sp_flags & GMFlagsSP.NO_CAMERA
    assert NO_CAMERA_CAR.config.sp_flags & GMFlagsSP.NON_ACC
    assert not CAMERA_CONTROL_CAR.config.sp_flags & GMFlagsSP.NO_CAMERA

  def test_camera_bus_not_read(self):
    CI, CS, _ = run_inactive(NO_CAMERA_CAR, 200)
    cam = CI.can_parsers[Bus.cam]
    assert len(cam.message_states) == 0, [hex(a) for a in cam.message_states]
    assert cam.can_valid
    assert not cam.bus_timeout
    assert not CS.stockAeb

  def test_control_camera_car_still_reads_camera(self):
    CI, _, _ = run_inactive(CAMERA_CONTROL_CAR, 200)
    cam = CI.can_parsers[Bus.cam]
    assert {0x180, 0x320} <= set(cam.message_states)
    assert not cam.can_valid

  def test_inactive_steer_cadence(self):
    # With no camera counter to chase, the inactive cadence must settle at INACTIVE_STEER_STEP (10 Hz),
    # not be held at the active rate by an out-of-sync test that can never pass.
    frames = 1000
    _, _, sent = run_inactive(NO_CAMERA_CAR, frames)
    expected = frames / CarControllerParams.INACTIVE_STEER_STEP
    assert expected * 0.9 <= sent <= expected * 1.1 + 5, (sent, expected)

  def test_no_pscm_status_forward_to_camera_bus(self):
    CI = make_ci(NO_CAMERA_CAR)
    CC, CC_SP = structs.CarControl().as_reader(), structs.CarControlSP()
    for i in range(50):
      t = (i + 1) * DT_NANOS
      CI.update([(t, [])])
      _, sends = CI.apply(CC, CC_SP, t)
      assert not any(addr == 0x184 for addr, _, _ in sends)

def speed_frames(mph):
  """Wheel speeds for the K2XX (EBCMWheelSpdFront/Rear) at a given road speed."""
  kph = mph * CV.MPH_TO_KPH
  return [CanData(*PT_PACKER.make_can_msg("EBCMWheelSpdFront", 0, {"FLWheelSpd": kph, "FRWheelSpd": kph})),
          CanData(*PT_PACKER.make_can_msg("EBCMWheelSpdRear", 0, {"RLWheelSpd": kph, "RRWheelSpd": kph}))]


class TestGMNoCameraSteerFloor(unittest.TestCase):
  """The K43 EPS ignores LKA torque below ~38 mph without faulting. minSteerSpeed must cover that band
  (controlsd drops latActive below it) and the driver must be told (lowSpeedAlert)."""

  def test_min_steer_speed_covers_eps_floor(self):
    CI = make_ci(NO_CAMERA_CAR)
    assert CI.CP.minSteerSpeed >= 39 * CV.MPH_TO_MS
    assert CI.CP.minEnableSpeed >= CI.CP.minSteerSpeed

  def test_other_non_acc_unchanged(self):
    assert make_ci(CAMERA_CONTROL_CAR).CP.minSteerSpeed == 3.0

  def test_low_speed_alert_hysteresis(self):
    CI = make_ci(NO_CAMERA_CAR)
    alerts = {}
    t = 0
    for mph in (50, 39, 40.5, 41.5, 40.5, 39.5):
      for _ in range(100):  # let the speed filter settle
        t += DT_NANOS
        CS, _ = CI.update([(t, speed_frames(mph))])
      alerts.setdefault(mph, []).append(CS.lowSpeedAlert)
    assert alerts[50] == [False]
    assert alerts[39] == [True]
    assert alerts[40.5] == [True, False]  # held on the way up, off on the way down
    assert alerts[41.5] == [False]
    assert alerts[39.5] == [True]


# Real 0x1E1 CANCEL frames from the '15's parked capture
# (exchange/files/2026-12-14-button-capture-15/can-20261214-071534.csv), keyed by rolling counter.
REAL_15_CANCEL = {
  0: bytes.fromhex("000000010060AF"),
  1: bytes.fromhex("0000000101659E"),
  2: bytes.fromhex("00000001026A8D"),
  3: bytes.fromhex("00000001036F7C"),
}


def button_frame(counter, button):
  # ASCMSteeringButton as the '15's BCM sends it (ACCAlwaysOne=1), for feeding the parser
  cks = (0xFF + counter * 0x4EF - ((button - 1) << 4)) & 0xFFF
  return bytes([0, 0, 0, 1, counter, (button << 4) | (cks >> 8), cks & 0xFF])


def run_cancel(car, frames, bcm_counter_start=0):
  """Stock cruise engaged on bus 0 (0x3D1), openpilot not engaged so controlsd asserts cancel.

  The BCM's 0x1E1 runs on bus 0 with an advancing counter; returns every 0x1E1 we send,
  with the BCM counter seen just before it.
  """
  CI = make_ci(car)
  CC = structs.CarControl()
  CC.cruiseControl.cancel = True
  CC, CC_SP = CC.as_reader(), structs.CarControlSP()
  out = []
  for i in range(frames):
    t = (i + 1) * DT_NANOS
    ctr = (bcm_counter_start + i // 3) % 4  # BCM ~33 Hz vs 100 Hz controls loop
    CI.update([(t, [CanData(0x1E1, button_frame(ctr, 1), 0)])])
    _, sends = CI.apply(CC, CC_SP, t)
    out += [(ctr, addr, dat, bus) for addr, dat, bus in sends if addr == 0x1E1]
  return out


class TestGMNoCameraCancel(unittest.TestCase):
  """Increment 1: openpilot's CANCEL reaches the ECM on bus 0 (it was going to the empty camera bus)."""

  def test_safety_flag(self):
    CI = make_ci(NO_CAMERA_CAR)
    assert CI.CP_SP.safetyParam & GMSafetyFlagsSP.NO_CAMERA
    assert CI.CP_SP.safetyParam & GMSafetyFlagsSP.NON_ACC
    assert not make_ci(CAMERA_CONTROL_CAR).CP_SP.safetyParam & GMSafetyFlagsSP.NO_CAMERA

  def test_cancel_on_powertrain_with_next_counter(self):
    sent = run_cancel(NO_CAMERA_CAR, 300)
    assert len(sent) > 0
    for bcm_ctr, _, dat, bus in sent:
      assert bus == CanBus.POWERTRAIN
      assert dat[4] & 0x3 == (bcm_ctr + 1) % 4  # next counter after the BCM's last frame
      assert (dat[5] >> 4) & 0x7 == 6  # CANCEL

  def test_cancel_frames_match_real_15_bytes(self):
    sent = run_cancel(NO_CAMERA_CAR, 300)
    seen = set()
    for _, _, dat, _ in sent:
      ctr = dat[4] & 0x3
      assert dat == REAL_15_CANCEL[ctr], (ctr, dat.hex())
      seen.add(ctr)
    assert seen == {0, 1, 2, 3}

  def test_cancel_spacing(self):
    # Never faster than the stock 0.04 s button spacing
    send_frames = []
    CI = make_ci(NO_CAMERA_CAR)
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    CC, CC_SP = CC.as_reader(), structs.CarControlSP()
    for i in range(300):
      t = (i + 1) * DT_NANOS
      CI.update([(t, [CanData(0x1E1, button_frame((i // 3) % 4, 1), 0)])])
      _, sends = CI.apply(CC, CC_SP, t)
      if any(addr == 0x1E1 for addr, _, _ in sends):
        send_frames.append(i)
    gaps = [b - a for a, b in zip(send_frames, send_frames[1:], strict=False)]
    assert gaps and min(gaps) >= 5, gaps

  def test_no_cancel_without_request(self):
    CI = make_ci(NO_CAMERA_CAR)
    CC, CC_SP = structs.CarControl().as_reader(), structs.CarControlSP()
    for i in range(300):
      t = (i + 1) * DT_NANOS
      CI.update([(t, [CanData(0x1E1, button_frame((i // 3) % 4, 1), 0)])])
      _, sends = CI.apply(CC, CC_SP, t)
      assert not any(addr == 0x1E1 for addr, _, _ in sends)

  def test_cancel_frames_pass_panda_safety(self):
    # The frames the car code sends must pass the panda's GM safety as configured for this car
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    from opendbc.safety.tests.common import CANPackerSafety
    CI = make_ci(NO_CAMERA_CAR)
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
    safety.set_safety_hooks(CarParams.SafetyModel.gm, CI.CP.safetyConfigs[0].safetyParam)
    safety.init_tests()
    packer = CANPackerSafety("gm_global_a_powertrain_generated")
    sent = run_cancel(NO_CAMERA_CAR, 100)
    assert sent
    for engaged in (True, False):
      safety.safety_rx_hook(packer.make_can_msg_safety("ECMCruiseControl", 0, {"CruiseActive": engaged}))
      for _, addr, dat, bus in sent:
        assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)) == engaged
        # the same frame on the empty camera bus is never allowed
        assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, CanBus.CAMERA, dat))
    assert not safety.get_relay_malfunction()

  def test_control_camera_car_cancels_on_camera_bus(self):
    sent = run_cancel(CAMERA_CONTROL_CAR, 300)
    assert len(sent) > 0
    assert all(bus == CanBus.CAMERA for _, _, _, bus in sent)


if __name__ == "__main__":
  unittest.main()
