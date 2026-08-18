#!/usr/bin/env python3
from math import exp, fabs

import numpy as np

from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import (CarInterfaceBase, LateralAccelFromTorqueCallbackType,
                                    TorqueFromLateralAccelCallbackType)
from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.carstate import CarState
from opendbc.car.mazda.radar_interface import RadarInterface
from opendbc.car.mazda.values import CAR, DBC, GEN1, GEN2, GEN3, LKAS_LIMITS, STEER_TO_ZERO_EPS_FW, MazdaSafetyFlags

# TI2 cars: lat_accel-to-torque is sigmoid + linear, not linear (MoreTore-measured)
NON_LINEAR_TORQUE_PARAMS = {
  CAR.MAZDA_3_2019: (4.6, 0.6, 0.134, 0.3605),
  CAR.MAZDA_CX_30: (4.68689, 0.79999, 0.18244, 0.38763),
  CAR.MAZDA_CX_30_2023: (4.68689, 0.79999, 0.18244, 0.38763),
  CAR.MAZDA_CX_50: (4.68689, 0.79999, 0.18244, 0.38763),
}


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def get_lataccel_torque_siglin(self) -> tuple[list[float], list[float]]:
    def torque_from_lateral_accel_siglin_func(lateral_acceleration: float) -> float:
      # "lat_accel vs torque" as a sigmoid + linear sum; slope at 0 must stay positive
      non_linear_torque_params = NON_LINEAR_TORQUE_PARAMS.get(self.CP.carFingerprint)
      assert non_linear_torque_params, "The params are not defined"
      a, b, c, _ = non_linear_torque_params
      sig_input = a * lateral_acceleration
      sig = np.sign(sig_input) * (1 / (1 + exp(-fabs(sig_input))) - 0.5)
      return float((sig * b) + (lateral_acceleration * c))

    lataccel_values = np.arange(-8.0, 8.0, 0.01)
    torque_values = [torque_from_lateral_accel_siglin_func(x) for x in lataccel_values]
    assert min(torque_values) < -1 and max(torque_values) > 1, "The torque values should cover the range [-1, 1]"
    return torque_values, lataccel_values

  def torque_from_lateral_accel(self) -> TorqueFromLateralAccelCallbackType:
    if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
      torque_values, lataccel_values = self.get_lataccel_torque_siglin()

      def torque_from_lateral_accel_siglin(lateral_acceleration: float, torque_params: structs.CarParams.LateralTorqueTuning):
        return np.interp(lateral_acceleration, lataccel_values, torque_values)
      return torque_from_lateral_accel_siglin
    return self.torque_from_lateral_accel_linear

  def lateral_accel_from_torque(self) -> LateralAccelFromTorqueCallbackType:
    if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
      torque_values, lataccel_values = self.get_lataccel_torque_siglin()

      def lateral_accel_from_torque_siglin(torque: float, torque_params: structs.CarParams.LateralTorqueTuning):
        return np.interp(torque, torque_values, lataccel_values)
      return lateral_accel_from_torque_siglin
    return self.lateral_accel_from_torque_linear

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mazda"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mazda)]
    # generation bits in the safety param: the panda can-mode gate reads them
    if candidate in GEN1:
      ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.GEN1.value
    if candidate in GEN2:
      ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.GEN2.value
      ret.steerActuatorDelay = 0.5
      ret.enableBsm = False
    if candidate in GEN3:
      ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.GEN3.value
      ret.steerActuatorDelay = 0.5
      ret.enableBsm = False

    ret.radarUnavailable = Bus.radar not in DBC[candidate]

    # 2022+ CX-5 EPS can steer to zero and has no hands-off lockout. Detected by EPS firmware
    # rather than by model, so an EPS swapped into an older Mazda is recognized as what it is.
    steer_to_zero = candidate == CAR.MAZDA_CX5_2022 or \
      any(fw.ecu == 'eps' and fw.fwVersion in STEER_TO_ZERO_EPS_FW for fw in car_fw)
    if not steer_to_zero:
      ret.minSteerSpeed = LKAS_LIMITS.DISABLE_SPEED * CV.KPH_TO_MS

    ret.alphaLongitudinalAvailable = candidate == CAR.MAZDA_CX5_2022
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= MazdaSafetyFlags.LONG.value
      # engagement stays with the car: the driver SETs on the wheel, the body ECU raises
      # PEDALS.ACC_ACTIVE, and the dash-owned CRZ_EVENTS setpoint survives the radar teardown
      ret.pcmCruise = True
      ret.radarUnavailable = True
      ret.stopAccel = -1.024  # stock MRCC holds raw -1024 at a stop; the plan parks here and we send it as-is
      ret.longitudinalActuatorDelay = 0.36  # measured ~0.3 s dead time + ~0.3 s first-order lag

    # Older Mazdas are dashcam only for one reason: their EPS locks steering out after ~5 s of
    # hands-off and below 45 kph. That is a property of the EPS, not of the car, so a car with
    # the 2022+ EPS swapped in is controllable and lifts with it. Longitudinal stays keyed on the
    # model above: the radar and camera are not part of an EPS swap.
    ret.dashcamOnly = candidate not in (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021) and not steer_to_zero

    if candidate in GEN1:
      ret.enableBsm = 0x477 in fingerprint[0]

      # command-to-torque lag is EPS firmware, so it follows the EPS. lagd learns the rest
      # (0.338 total on a CX-5 2022; initial = this + 0.2)
      ret.steerActuatorDelay = 0.14 if steer_to_zero else 0.1
    ret.steerLimitTimer = 0.8

    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.centerToFront = ret.wheelbase * 0.41

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    # ICBM drives the GEN1 CRZ_BTNS path; GEN2/GEN3 have no such wheel buttons
    ret.intelligentCruiseButtonManagementAvailable = candidate in GEN1

    return ret
