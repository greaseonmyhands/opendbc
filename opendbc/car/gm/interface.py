#!/usr/bin/env python3
from math import fabs, exp
import numpy as np

from opendbc.car import get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.carcontroller import CarController
from opendbc.car.gm.carstate import CarState
from opendbc.car.gm.radar_interface import RadarInterface, RADAR_HEADER_MSG, CAMERA_DATA_HEADER_MSG
from opendbc.car.gm.values import CAR, CarControllerParams, EV_CAR, CAMERA_ACC_CAR, SDGM_CAR, ALT_ACCS, CanBus, GMFlags, GMSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase, TorqueFromLateralAccelCallbackType, LateralAccelFromTorqueCallbackType

from opendbc.sunnypilot.car.gm.interface_ext import CarInterfaceExt
from opendbc.sunnypilot.car.gm.values_ext import GMFlagsSP, GMSafetyFlagsSP

TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation

# sunnypilot-specific torque parameters for Bolt cars that actually use the d parameter
NON_LINEAR_TORQUE_PARAMS_SP = {
  CAR.CHEVROLET_BOLT_NON_ACC: [2.24, 1.1, 0.28, -0.07],
  CAR.CHEVROLET_BOLT_NON_ACC_1ST_GEN: [1.8, 1.1, 0.3, -0.045],
}

NON_LINEAR_TORQUE_PARAMS = {
  CAR.CHEVROLET_BOLT_EUV: [2.6531724862969748, 1.0, 0.1919764879840985, 0.009054123646805178],
  CAR.GMC_ACADIA: [4.78003305, 1.0, 0.3122, 0.05591772],
  CAR.CHEVROLET_SILVERADO: [3.29974374, 1.0, 0.25571356, 0.0465122],
  **NON_LINEAR_TORQUE_PARAMS_SP,
}


class CarInterface(CarInterfaceBase, CarInterfaceExt):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport, structs.CarState.GearShifter.low,
                    structs.CarState.GearShifter.eco, structs.CarState.GearShifter.manumatic)

  def __init__(self, CP, CP_SP):
    CarInterfaceBase.__init__(self, CP, CP_SP)
    CarInterfaceExt.__init__(self, CP, CarInterfaceBase)

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  # Determined by iteratively plotting and minimizing error for f(angle, speed) = steer.
  @staticmethod
  def get_steer_feedforward_volt(desired_angle, v_ego):
    desired_angle *= 0.02904609
    sigmoid = desired_angle / (1 + fabs(desired_angle))
    return 0.10006696 * sigmoid * (v_ego + 3.12485927)

  def get_steer_feedforward_function(self):
    if self.CP.carFingerprint == CAR.CHEVROLET_VOLT:
      return self.get_steer_feedforward_volt
    else:
      return CarInterfaceBase.get_steer_feedforward_default

  def get_lataccel_torque_siglin(self) -> tuple[list[float], np.ndarray]:

    def torque_from_lateral_accel_siglin_func(lateral_acceleration: float) -> float:
      # The "lat_accel vs torque" relationship is assumed to be the sum of "sigmoid + linear" curves
      # An important thing to consider is that the slope at 0 should be > 0 (ideally >1)
      # This has big effect on the stability about 0 (noise when going straight)
      non_linear_torque_params = NON_LINEAR_TORQUE_PARAMS.get(self.CP.carFingerprint)
      assert non_linear_torque_params, "The params are not defined"
      a, b, c, d = non_linear_torque_params
      sig_input = a * lateral_acceleration
      sig = np.sign(sig_input) * (1 / (1 + exp(-fabs(sig_input))) - 0.5)
      steer_torque = (sig * b) + (lateral_acceleration * c) + d
      return float(steer_torque)

    lataccel_values = np.arange(-5.0, 5.0, 0.01)
    torque_values = [torque_from_lateral_accel_siglin_func(x) for x in lataccel_values]
    assert min(torque_values) < -1 and max(torque_values) > 1, "The torque values should cover the range [-1, 1]"
    return torque_values, lataccel_values

  def torque_from_lateral_accel(self) -> TorqueFromLateralAccelCallbackType:
    if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
      torque_values, lataccel_values = self.get_lataccel_torque_siglin()

      def torque_from_lateral_accel_siglin(lateral_acceleration: float, torque_params: structs.CarParams.LateralTorqueTuning):
        return np.interp(lateral_acceleration, lataccel_values, torque_values)
      return torque_from_lateral_accel_siglin
    else:
      return self.torque_from_lateral_accel_linear

  def lateral_accel_from_torque(self) -> LateralAccelFromTorqueCallbackType:
    if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
      torque_values, lataccel_values = self.get_lataccel_torque_siglin()

      def lateral_accel_from_torque_siglin(torque: float, torque_params: structs.CarParams.LateralTorqueTuning):
        return np.interp(torque, torque_values, lataccel_values)
      return lateral_accel_from_torque_siglin
    else:
      return self.lateral_accel_from_torque_linear

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "gm"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gm)]
    ret.autoResumeSng = False
    if 0x142 in fingerprint[CanBus.POWERTRAIN]:
      ret.flags |= GMFlags.HAS_BSM.value

    if candidate in EV_CAR:
      ret.transmissionType = TransmissionType.direct
      ret.safetyConfigs[0].safetyParam |= GMSafetyFlags.EV.value
    else:
      ret.transmissionType = TransmissionType.automatic

    ret.longitudinalTuning.kiBP = [5., 35.]

    if candidate in (CAMERA_ACC_CAR | SDGM_CAR):
      ret.alphaLongitudinalAvailable = candidate not in SDGM_CAR
      ret.networkLocation = NetworkLocation.fwdCamera
      ret.radarUnavailable = True  # no radar
      ret.pcmCruise = True
      ret.safetyConfigs[0].safetyParam |= GMSafetyFlags.HW_CAM.value
      ret.minEnableSpeed = -1 if candidate in SDGM_CAR else 5 * CV.KPH_TO_MS
      ret.minSteerSpeed = 10 * CV.KPH_TO_MS

      # Tuning for experimental long
      ret.longitudinalTuning.kiV = [2.0, 1.5]

      if alpha_long:
        ret.pcmCruise = False
        ret.openpilotLongitudinalControl = True
        ret.safetyConfigs[0].safetyParam |= GMSafetyFlags.HW_CAM_LONG.value

      if candidate in ALT_ACCS:
        ret.alphaLongitudinalAvailable = False
        ret.openpilotLongitudinalControl = False
        ret.minEnableSpeed = -1.  # engage speed is decided by PCM

    else:  # ASCM, OBD-II harness
      ret.openpilotLongitudinalControl = True
      ret.networkLocation = NetworkLocation.gateway
      # LRR messages can take up to a few seconds to start sending after ignition, check camera data as well which starts earlier
      ret.radarUnavailable = RADAR_HEADER_MSG not in fingerprint[CanBus.OBSTACLE] and CAMERA_DATA_HEADER_MSG not in fingerprint[CanBus.OBSTACLE] and not docs
      ret.pcmCruise = False  # stock non-adaptive cruise control is kept off
      # supports stop and go, but initial engage must (conservatively) be above 18mph
      ret.minEnableSpeed = 18 * CV.MPH_TO_MS
      ret.minSteerSpeed = 7 * CV.MPH_TO_MS

      # Tuning
      ret.longitudinalTuning.kiV = [2.4, 1.5]

    # These cars have been put into dashcam only due to both a lack of users and test coverage.
    # These cars likely still work fine. Once a user confirms each car works and a test route is
    # added to opendbc/car/tests/routes.py, we can remove it from this list.
    ret.dashcamOnly = candidate in {CAR.CADILLAC_ATS, CAR.HOLDEN_ASTRA, CAR.CHEVROLET_MALIBU, CAR.BUICK_REGAL} or \
                      (ret.networkLocation == NetworkLocation.gateway and ret.radarUnavailable)

    # Start with a baseline tuning for all GM vehicles. Override tuning as needed in each model section below.
    ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0.], [0.]]
    ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.2], [0.00]]
    ret.lateralTuning.pid.kf = 0.00004   # full torque for 20 deg at 80mph means 0.00007818594
    ret.steerActuatorDelay = 0.1  # Default delay, not measured yet

    ret.steerLimitTimer = 0.4
    ret.longitudinalActuatorDelay = 0.5  # large delay to initially start braking

    if candidate == CAR.CHEVROLET_VOLT:
      ret.lateralTuning.pid.kpBP = [0., 40.]
      ret.lateralTuning.pid.kpV = [0., 0.17]
      ret.lateralTuning.pid.kiBP = [0.]
      ret.lateralTuning.pid.kiV = [0.]
      ret.lateralTuning.pid.kf = 1.  # get_steer_feedforward_volt()
      ret.steerActuatorDelay = 0.2

    elif candidate == CAR.GMC_ACADIA:
      ret.minEnableSpeed = -1.  # engage speed is decided by pcm
      ret.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.BUICK_LACROSSE:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CADILLAC_ESCALADE:
      ret.minEnableSpeed = -1.  # engage speed is decided by pcm
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate in (CAR.CADILLAC_ESCALADE_ESV, CAR.CADILLAC_ESCALADE_ESV_2019):
      ret.minEnableSpeed = -1.  # engage speed is decided by pcm

      if candidate == CAR.CADILLAC_ESCALADE_ESV:
        ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[10., 41.0], [10., 41.0]]
        ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.13, 0.24], [0.01, 0.02]]
        ret.lateralTuning.pid.kf = 0.000045
      else:
        ret.steerActuatorDelay = 0.2
        CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_BOLT_EUV:
      ret.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_SILVERADO:
      # On the Bolt, the ECM and camera independently check that you are either above 5 kph or at a stop
      # with foot on brake to allow engagement, but this platform only has that check in the camera.
      # TODO: check if this is split by EV/ICE with more platforms in the future
      if ret.openpilotLongitudinalControl:
        ret.minEnableSpeed = -1.
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_EQUINOX:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_TRAILBLAZER:
      ret.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CADILLAC_XT4:
      ret.steerActuatorDelay = 0.2
      ret.minSteerSpeed = 30 * CV.MPH_TO_MS
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_VOLT_2019:
      ret.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.CHEVROLET_TRAVERSE:
      ret.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    elif candidate == CAR.GMC_YUKON:
      ret.steerActuatorDelay = 0.5
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
      ret.dashcamOnly = True  # Needs steerRatio, tireStiffness, and lat accel factor tuning

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    if candidate in (CAR.CHEVROLET_MALIBU_NON_ACC_9TH_GEN, CAR.CHEVROLET_BOLT_NON_ACC, CAR.CHEVROLET_BOLT_NON_ACC_1ST_GEN,
                     CAR.CHEVROLET_BOLT_NON_ACC_2ND_GEN, CAR.CHEVROLET_TRAILBLAZER_NON_ACC_2ND_GEN):
      stock_cp.steerActuatorDelay = 0.2
      CarInterfaceBase.configure_torque_tune(candidate, stock_cp.lateralTuning)

    elif candidate in (CAR.CHEVROLET_EQUINOX_NON_ACC_3RD_GEN, ):
      CarInterfaceBase.configure_torque_tune(candidate, stock_cp.lateralTuning)

    elif candidate == CAR.GMC_SIERRA_NON_ACC_K2XX:
      # Start from the officially supported 2020-21 Silverado/Sierra baseline (same Global-A full-size
      # pickup). torque_data/substitute.toml already maps this platform to CHEVROLET_SILVERADO, so this
      # pulls that vehicle's torque baseline (latAccelFactor/friction) and lets torqued live-tune from
      # there, instead of falling through to the generic GM PID baseline (which has no integral term).
      # steerActuatorDelay fallback prior is set below from this truck's live lag learner; the steerRatio
      # log-fit lives in the platform spec (GMCarSpecs above).
      CarInterfaceBase.configure_torque_tune(candidate, stock_cp.lateralTuning)
      # This truck's own logs (torqued live-learner, ~10k points over a 31 min highway drive, corroborated by
      # two independent log reviews) consistently fit latAccelFactor ~1.5 and friction ~0.15 -- well below the
      # Silverado baseline (1.9 / 0.112). The Silverado feedforward under-commands torque here, so the truck
      # ran wide in curves (~half the requested lat accel). GM is not in torqued's ALLOWED_CARS, so the live
      # value is never applied (lateralTorqueParameters.useParams stays False); bake the learned fit in as the
      # static baseline instead.
      stock_cp.lateralTuning.torque.latAccelFactor = 1.5
      stock_cp.lateralTuning.torque.friction = 0.15
      # steerActuatorDelay fallback grounded in this truck's live lag learner (route 00000011; see
      # gm_module_research drive-review-torque-icbm-floor-2026-12-18). Applies only at cold start /
      # learned-cache wipe: with LagdToggle on, lateralDelay (LagdValueCache ~0.30) owns the operational value.
      # The prior 0.1 (Silverado baseline) under-anticipated the rack's lag until the learner re-converged.
      stock_cp.steerActuatorDelay = 0.25  # learned ~0.30, but that learner was only ~20% calibrated -- conservative freeze

    # NON_ACC vehicles should use camera car speed thresholds
    if ret.flags & GMFlagsSP.NON_ACC:
      stock_cp.dashcamOnly = False
      stock_cp.alphaLongitudinalAvailable = False
      stock_cp.networkLocation = NetworkLocation.fwdCamera
      stock_cp.openpilotLongitudinalControl = False
      stock_cp.pcmCruise = True
      stock_cp.safetyConfigs[0].safetyParam |= GMSafetyFlags.HW_CAM.value
      ret.safetyParam |= GMSafetyFlagsSP.NON_ACC
      stock_cp.minEnableSpeed = 24 * CV.MPH_TO_MS  # 24 mph
      stock_cp.minSteerSpeed = 3.0   # ~6 mph

    if ret.flags & GMFlagsSP.NO_CAMERA:
      ret.safetyParam |= GMSafetyFlagsSP.NO_CAMERA
      # CC-long: sunnypilot ICBM taps RES/SET on the powertrain bus
      ret.intelligentCruiseButtonManagementAvailable = True
      ret.safetyParam |= GMSafetyFlagsSP.CC_LONG

    # dashcamOnly platforms: untested platforms, need user validations
    if candidate in (CAR.CHEVROLET_SUBURBAN_NON_ACC_11TH_GEN, CAR.CADILLAC_CT6_NON_ACC_1ST_GEN,
                     CAR.CHEVROLET_TRAILBLAZER_NON_ACC_2ND_GEN, CAR.CADILLAC_XT5_NON_ACC_1ST_GEN):
      stock_cp.dashcamOnly = True

    # K2XX Sierra: the K43 EPS accepts LKA torque only above ~38 mph and below that ignores it
    # WITHOUT a fault, so lateral can look engaged while nothing steers. MADS engages lateral at any
    # speed, so the engagement floor alone does not cover this: minSteerSpeed is the real guard.
    # Below it controlsd drops latActive and carstate raises lowSpeedAlert ("Steer Assist Unavailable
    # Below 40 mph", with a prompt chime); the ICBM consumer also will not tap SET- below it.
    # Lower only after the rack is shown to steer lower (EPS floor patch / bench 0x3E9 sweep).
    # minEnableSpeed: FIRST-DRIVES ONLY engagement floor, same value until the baseline drives are
    # accepted. Relaxing it to 24 mph does not lower steering: minSteerSpeed still holds at 40.
    #
    # FLOOR TEST (2026-12-25): lowered 40 -> 25 mph to pair with the patched cal
    # exchange/files/eps-cal-floor-patch-2026-12-25/84391527-FLOOR25-patched.dec (authority curve
    # @0xe45e flattened + cal[5]@0xe080 50->5 km/h). Purpose: let openpilot command active 0x180 in
    # the 25-38 mph band so the patched cal can be observed via 0x184 LKATorqueDeliveredStatus.
    # CAVEAT: 25-38 mph becomes "engaged, commanding, no lowSpeedAlert"; if the patched cal does NOT
    # remove the rack floor, that band is engaged-with-no-steering-and-no-warning. Revert both this
    # and the cal to stock if the rack does not steer below ~38. Pre-floor-test value was 40 mph.
    if candidate == CAR.GMC_SIERRA_NON_ACC_K2XX:
      stock_cp.minSteerSpeed = 25 * CV.MPH_TO_MS  # 25 mph (FLOOR TEST; was 40)
      stock_cp.minEnableSpeed = 25 * CV.MPH_TO_MS  # 25 mph (FLOOR TEST; was 40)

    return ret
