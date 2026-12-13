"""NO_CAMERA: GM NON_ACC platforms with no LKA camera behind the harness (K2XX Sierra).

On these trucks panda bus 2 carries nothing, so the camera-side reads that camera-harness
GM cars rely on (ASCMLKASteeringCmd 0x180 counter sync, AEBCmd 0x320) must not be made:
an unanswered read keeps canValid false forever and openpilot never engages.
"""
import unittest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.values import CAR, CarControllerParams
from opendbc.sunnypilot.car.gm.values_ext import GMFlagsSP

NO_CAMERA_CAR = CAR.GMC_SIERRA_NON_ACC_K2XX
CAMERA_CONTROL_CAR = CAR.CHEVROLET_SUBURBAN_NON_ACC_11TH_GEN  # NON_ACC with a real camera behind the harness
DT_NANOS = 10_000_000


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


if __name__ == "__main__":
  unittest.main()
