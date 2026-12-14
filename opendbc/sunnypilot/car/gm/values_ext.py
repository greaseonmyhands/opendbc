"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class GMFlagsSP(IntFlag):
  NON_ACC = 1
  # No LKA camera behind the harness (panda bus 2 carries nothing): skip camera-bus reads/writes
  NO_CAMERA = 2


class GMSafetyFlagsSP:
  NON_ACC = 1
  # No LKA camera behind the harness: cruise buttons go on bus 0 next to the BCM's, nothing on bus 2
  NO_CAMERA = 2
  # CC-long (ICBM): RES/SET on bus 0 while engaged; only honoured with NON_ACC + NO_CAMERA
  CC_LONG = 4
