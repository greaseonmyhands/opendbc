#!/usr/bin/env python3
import unittest
from collections.abc import Callable

from opendbc.car.gm.values import GMSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

from opendbc.sunnypilot.car.gm.values_ext import GMSafetyFlagsSP
class Buttons:
  UNPRESS = 1
  RES_ACCEL = 2
  DECEL_SET = 3
  CANCEL = 6
class GmLongitudinalBase(common.CarSafetyTest, common.LongitudinalGasBrakeSafetyTest):

  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB), 2: (0x184,)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd, PSCMStatus

  MAX_POSSIBLE_BRAKE = 2 ** 12
  MAX_BRAKE = 400

  MAX_POSSIBLE_GAS = 4000  # reasonably excessive limits, not signal max
  MIN_POSSIBLE_GAS = -4000

  PCM_CRUISE = False  # openpilot can control the PCM state if longitudinal

  BRAKE_BUS: int
  packer_chassis: CANPackerSafety
  _button_msg: Callable[..., libsafety_py.CANPacket]

  def _send_brake_msg(self, brake):
    values = {"FrictionBrakeCmd": -brake}
    return self.packer_chassis.make_can_msg_safety("EBCMFrictionBrakeCmd", self.BRAKE_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"GasRegenCmd": gas}
    return self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)

  def test_gas_apply(self):
    # apply bit is only allowed with controls allowed
    values = {"GasRegenCmd": self.INACTIVE_GAS, "GasRegenCmdActive": 1}
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)))

  # override these tests from CarSafetyTest, GM longitudinal uses button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_resume_buttons(self):
    """
      SET and RESUME enter controls allowed on their falling and rising edges, respectively.
    """
    for btn_prev in range(8):
      for btn_cur in range(8):
        with self.subTest(btn_prev=btn_prev, btn_cur=btn_cur):
          self._rx(self._button_msg(btn_prev))
          self.safety.set_controls_allowed(0)
          for _ in range(10):
            self._rx(self._button_msg(btn_cur))

          should_enable = btn_cur != Buttons.DECEL_SET and btn_prev == Buttons.DECEL_SET
          should_enable = should_enable or (btn_cur == Buttons.RES_ACCEL and btn_prev != Buttons.RES_ACCEL)
          should_enable = should_enable and btn_cur != Buttons.CANCEL
          self.assertEqual(should_enable, self.safety.get_controls_allowed())

  def test_cancel_button(self):
    self.safety.set_controls_allowed(1)
    self._rx(self._button_msg(Buttons.CANCEL))
    self.assertFalse(self.safety.get_controls_allowed())
class TestGmSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gm

  STANDSTILL_THRESHOLD = 10 * 0.0311
  # Ensures ASCM is off on ASCM cars, and relay is not malfunctioning for camera-ACC cars
  RELAY_MALFUNCTION_ADDRS = {0: (0x180,), 2: (0x184,)}  # ASCMLKASteeringCmd, PSCMStatus
  BUTTONS_BUS = 0  # rx or tx
  BRAKE_BUS = 0  # tx only

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 15
  MAX_TORQUE_LOOKUP = [0], [400]  # 4 Nm (K43 4 Nm EPS OS patch); was 300 = 3 Nm
  MAX_RT_DELTA = 128
  DRIVER_TORQUE_ALLOWANCE = 65
  DRIVER_TORQUE_FACTOR = 4

  PCM_CRUISE = True  # openpilot is tied to the PCM state if not longitudinal

  EXTRA_SAFETY_PARAM = 0

  def setUp(self):
    super().setUp()
    self.packer_chassis = CANPackerSafety("gm_global_a_chassis")

  def _pcm_status_msg(self, enable):
    if self.PCM_CRUISE:
      values = {"CruiseState": enable}
      return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)
    else:
      raise NotImplementedError

  def _speed_msg(self, speed):
    values = {"%sWheelSpd" % s: speed for s in ("RL", "RR")}
    return self.packer.make_can_msg_safety("EBCMWheelSpdRear", 0, values)

  def _user_brake_msg(self, brake):
    # GM safety has a brake threshold of 8
    values = {"BrakePedalPos": 8 if brake else 0}
    return self.packer.make_can_msg_safety("ECMAcceleratorPos", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal2": 1 if gas else 0}
    if self.PCM_CRUISE:
      # Fill CruiseState with expected value if the safety mode reads cruise state from gas msg
      values["CruiseState"] = self.safety.get_controls_allowed()
    return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)

  def _torque_driver_msg(self, torque):
    # Safety tests assume driver torque is an int, use DBC factor
    values = {"LKADriverAppldTrq": torque * 0.01}
    return self.packer.make_can_msg_safety("PSCMStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKASteeringCmd": torque, "LKASteeringCmdActive": steer_req}
    return self.packer.make_can_msg_safety("ASCMLKASteeringCmd", 0, values)

  def _button_msg(self, buttons):
    values = {"ACCButtons": buttons}
    return self.packer.make_can_msg_safety("ASCMSteeringButton", self.BUTTONS_BUS, values)
class TestGmEVSafetyBase(TestGmSafetyBase):
  EXTRA_SAFETY_PARAM = GMSafetyFlags.EV

  # existence of _user_regen_msg adds regen tests
  def _user_regen_msg(self, regen):
    values = {"RegenPaddle": 2 if regen else 0}
    return self.packer.make_can_msg_safety("EBCMRegenPaddle", 0, values)

  def test_regen_braking_bits(self):
    self._test_signal_bits(self._user_regen_msg, self.safety.get_regen_braking_prev, 0)


class TestGmAscmSafety(GmLongitudinalBase, TestGmSafetyBase):
  TX_MSGS = [[0x180, 0], [0x409, 0], [0x40A, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0xA1, 1], [0x306, 1], [0x308, 1], [0x310, 1],  # obs bus
             [0x315, 2]]  # ch bus
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd
  FWD_BUS_LOOKUP: dict[int, int] = {}
  BRAKE_BUS = 2

  MAX_GAS = 1018
  MIN_GAS = -650  # maximum regen
  INACTIVE_GAS = -650

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM
class TestGmAscmEVSafety(TestGmAscmSafety, TestGmEVSafetyBase):
  pass
class TestGmCameraSafetyBase(TestGmSafetyBase):
  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_safety("ECMEngineStatus", 0, values)
class TestGmCameraSafety(TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180], 0: [0x184]}  # block LKAS message and PSCMStatus
  BUTTONS_BUS = 2  # tx only

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | self.EXTRA_SAFETY_PARAM

  def test_rx_buttons_do_not_enable(self):
    self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"ACCButtons": Buttons.RES_ACCEL}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_buttons(self):
    # Only CANCEL button is allowed while cruise is enabled
    self.safety.set_controls_allowed(0)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    self.safety.set_controls_allowed(1)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      self.assertEqual(enabled, self._tx(self._button_msg(Buttons.CANCEL)))
class TestGmCameraEVSafety(TestGmCameraSafety, TestGmEVSafetyBase):
  pass
class TestGmCameraLongitudinalSafety(GmLongitudinalBase, TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0], [0x315, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180, 0x2CB, 0x370, 0x315], 0: [0x184]}  # block LKAS, ACC messages and PSCMStatus
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB, 0x370, 0x315), 2: (0x184,)}
  BUTTONS_BUS = 0  # rx only

  MAX_GAS = 1346
  MIN_GAS = -540  # maximum regen
  INACTIVE_GAS = -500

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | self.EXTRA_SAFETY_PARAM
class TestGmCameraLongitudinalEVSafety(TestGmCameraLongitudinalSafety, TestGmEVSafetyBase):
  pass
class TestGmCameraNonACCSafety(TestGmCameraSafety):
  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | self.EXTRA_SAFETY_PARAM

  def setUp(self):
    self._safety_param_sp = GMSafetyFlagsSP.NON_ACC
    super().setUp()

  def _pcm_status_msg(self, enable):
    values = {"CruiseActive": enable}
    return self.packer.make_can_msg_safety("ECMCruiseControl", 0, values)


class TestGmCameraEVNonACCSafety(TestGmCameraNonACCSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraNonACCNoCameraSafety(TestGmCameraNonACCSafety):
  """NON_ACC with no LKA camera behind the harness (K2XX Sierra): nothing on bus 2.

  The ECM reads cruise buttons on bus 0, so CANCEL goes there, alongside the real BCM's
  0x1E1 (no relay check on it: the BCM transmits it on bus 0 all the time). Nothing is
  sent on, or forwarded to or from, bus 2.
  """
  TX_MSGS = [[0x180, 0], [0x1E1, 0]]  # pt bus only
  RELAY_MALFUNCTION_ADDRS = {0: (0x180,)}  # ASCMLKASteeringCmd
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  FWD_BUS_LOOKUP: dict[int, int] = {}
  BUTTONS_BUS = 0  # rx and tx

  def setUp(self):
    super().setUp()
    self._safety_param_sp = GMSafetyFlagsSP.NON_ACC | GMSafetyFlagsSP.NO_CAMERA
    self._reset_safety_hooks()
    self.safety.init_tests()

  def test_bcm_buttons_on_bus0_no_relay_malfunction(self):
    for btn in (Buttons.UNPRESS, Buttons.CANCEL, Buttons.RES_ACCEL):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"ACCButtons": btn})))
      self.assertFalse(self.safety.get_relay_malfunction())

  def test_no_camera_bus_tx(self):
    self._rx(self._pcm_status_msg(True))
    for addr, values, name in ((0x1E1, {"ACCButtons": Buttons.CANCEL}, "ASCMSteeringButton"),
                               (0x184, {}, "PSCMStatus")):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety(name, 2, values)), hex(addr))


class TestGmCameraEVNonACCNoCameraSafety(TestGmCameraNonACCNoCameraSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraNonACCNoCameraCCLongSafety(TestGmCameraNonACCNoCameraSafety):
  """CC-long (sunnypilot ICBM) on a NO_CAMERA NON_ACC car: RES/SET on bus 0 to move the PCM set speed.

  RES/SET are allowed only while controls are allowed AND stock cruise is engaged: with cruise off,
  RES or SET would resume or engage cruise.
  """
  def setUp(self):
    super().setUp()
    self._safety_param_sp = GMSafetyFlagsSP.NON_ACC | GMSafetyFlagsSP.NO_CAMERA | GMSafetyFlagsSP.CC_LONG
    self._reset_safety_hooks()
    self.safety.init_tests()

  def test_buttons(self):
    for engaged in (False, True):
      self._rx(self._pcm_status_msg(engaged))
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        for btn in range(8):
          if btn == Buttons.CANCEL:
            should_tx = engaged
          elif btn in (Buttons.RES_ACCEL, Buttons.DECEL_SET):
            should_tx = engaged and controls_allowed
          else:
            should_tx = False
          self.assertEqual(should_tx, self._tx(self._button_msg(btn)), (engaged, controls_allowed, btn))

  def test_no_res_set_on_camera_bus(self):
    self._rx(self._pcm_status_msg(True))
    self.safety.set_controls_allowed(True)
    for btn in (Buttons.RES_ACCEL, Buttons.DECEL_SET):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ASCMSteeringButton", 2, {"ACCButtons": btn})))


class TestGmCameraEVNonACCNoCameraCCLongSafety(TestGmCameraNonACCNoCameraCCLongSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraNonACCCCLongWithoutNoCameraSafety(TestGmCameraNonACCSafety):
  """The CC_LONG flag only counts together with NO_CAMERA: a NON_ACC camera car stays cancel-only on bus 2."""
  def setUp(self):
    super().setUp()
    self._safety_param_sp = GMSafetyFlagsSP.NON_ACC | GMSafetyFlagsSP.CC_LONG
    self._reset_safety_hooks()
    self.safety.init_tests()


class TestGmIgnition(common.CanIgnitionSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {2, 3}  # SystemPowerMode 2=Run, 3=Crank Request

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("BCMGeneralPlatformStatus", bus, {"SystemPowerMode": value})


if __name__ == "__main__":
  unittest.main()
