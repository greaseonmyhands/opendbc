"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs, DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm import gmcan
from opendbc.car.gm.values import CanBus, CruiseButtons
from opendbc.sunnypilot.car.gm.values_ext import GMFlagsSP
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

BUTTONS = {
  SendButtonState.increase: CruiseButtons.RES_ACCEL,
  SendButtonState.decrease: CruiseButtons.DECEL_SET,
}

# One tap per 0.2 s at most: ~1 mph per accepted tap, so at most ~5 mph/s
TAP_SPACING_S = 0.2
# The GM PCM will not hold a set speed below 24 mph; ICBM's shared floor is 20 mph, so stop SET- here
MIN_SET_SPEED = 24 * CV.MPH_TO_MS


def min_set_speed(CP) -> float:
  """Lowest set speed ICBM will tap down to: the PCM floor, or minSteerSpeed if higher.

  Below minSteerSpeed lateral is unavailable (K2XX: the EPS ignores LKA below ~38 mph), so CC-long
  must not be the thing that slows the truck into it. The driver's own SET- is not limited.
  """
  return max(MIN_SET_SPEED, CP.minSteerSpeed)
# Sanity cap: never raise the PCM set speed above this
MAX_SET_SPEED = 85 * CV.MPH_TO_MS
# Set speed comes from 0x3D1 in 0.0625 km/h steps; allow for rounding around whole mph
SET_SPEED_TOLERANCE = 0.5 * CV.MPH_TO_MS


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.min_set_speed = min_set_speed(CP)

  def update_icbm(self, CC, CC_SP, CS, packer, frame, last_button_frame) -> list[CanData]:
    """GM NO_CAMERA cars only: RES/SET on the powertrain bus, next to the BCM's own 0x1E1."""
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame
    self.last_button_frame = last_button_frame

    send_button = self.ICBM.sendButton
    if send_button == SendButtonState.none or not self.CP_SP.flags & GMFlagsSP.NO_CAMERA:
      return can_sends

    # Only move a set speed that exists: RES/SET with cruise off would resume or engage cruise.
    # Cancel always wins.
    if not (CC.enabled and CS.out.cruiseState.enabled) or CC.cruiseControl.cancel:
      return can_sends

    set_speed = CS.out.cruiseState.speedCluster
    if send_button == SendButtonState.decrease and set_speed <= self.min_set_speed + SET_SPEED_TOLERANCE:
      return can_sends
    if send_button == SendButtonState.increase and set_speed >= MAX_SET_SPEED - SET_SPEED_TOLERANCE:
      return can_sends

    if (self.frame - self.last_button_frame) * DT_CTRL >= TAP_SPACING_S:
      can_sends.append(gmcan.create_buttons(packer, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, BUTTONS[send_button]))
      self.last_button_frame = self.frame

    return can_sends
