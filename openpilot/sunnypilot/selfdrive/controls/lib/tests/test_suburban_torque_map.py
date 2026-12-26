import math
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.suburban_torque_map import (
  SUBURBAN_FINGERPRINT, configure_suburban_torque_map, shape_torque, unshape_torque,
)


def make_controller():
  return SimpleNamespace(
    torque_from_lateral_accel=lambda accel, p: accel / p.factor,
    lateral_accel_from_torque=lambda torque, p: torque * p.factor,
  )


@pytest.mark.parametrize("value", [-2.0, -1.0, -0.5, -0.01, 0.0, 0.01, 0.5, 1.0, 2.0])
def test_curve_round_trip(value):
  assert unshape_torque(shape_torque(value)) == pytest.approx(value, abs=1e-12)
  assert shape_torque(unshape_torque(value)) == pytest.approx(value, abs=1e-12)
  assert shape_torque(-value) == pytest.approx(-shape_torque(value), abs=1e-12)


def test_curve_matches_study_and_is_monotone():
  values = [i / 100 for i in range(-200, 201)]
  shaped = [shape_torque(v) for v in values]
  assert all(a < b for a, b in zip(shaped, shaped[1:]))
  for v, result in zip(values, shaped):
    assert result == pytest.approx(0.75 * v + 0.125 * math.tanh(2 * v), abs=1e-12)
  assert shape_torque(unshape_torque(1.0)) == pytest.approx(1.0)
  assert shape_torque(unshape_torque(-1.0)) == pytest.approx(-1.0)


@pytest.mark.parametrize("fingerprint", ["MAZDA_CX9_2021", "MAZDA_CX5_2022", "CHEVROLET_SILVERADO", ""])
def test_other_vehicles_keep_original_callbacks(fingerprint):
  controller = make_controller()
  forward, inverse = controller.torque_from_lateral_accel, controller.lateral_accel_from_torque
  assert not configure_suburban_torque_map(controller, fingerprint)
  assert controller.torque_from_lateral_accel is forward
  assert controller.lateral_accel_from_torque is inverse


@pytest.mark.parametrize("factor", [0.8, 1.0, 2.0, 4.0])
def test_suburban_mapping_with_live_factor(factor):
  controller = make_controller()
  assert configure_suburban_torque_map(controller, SUBURBAN_FINGERPRINT)
  params = SimpleNamespace(factor=factor)
  for torque in [-1.0, -0.5, 0.0, 0.5, 1.0]:
    accel = controller.lateral_accel_from_torque(torque, params)
    assert controller.torque_from_lateral_accel(accel, params) == pytest.approx(torque, abs=1e-12)


def test_v2_constructor_isolates_cx9(monkeypatch):
  from copy import copy
  from openpilot.sunnypilot.selfdrive.controls.lib import latcontrol_torque_v0
  from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v2 import LatControlTorque

  class TorqueParams(SimpleNamespace):
    def as_reader(self):
      return self

    def as_builder(self):
      return copy(self)

  class Extension:
    def __init__(self, *args):
      pass

    def update_limits(self):
      pass

    def disable_output_overrides(self):
      pass

  monkeypatch.setattr(latcontrol_torque_v0, "LatControlTorqueExt", Extension)
  forward = lambda accel, p: accel / p.latAccelFactor
  inverse = lambda torque, p: torque * p.latAccelFactor
  ci = SimpleNamespace(torque_from_lateral_accel=lambda: forward,
                       lateral_accel_from_torque=lambda: inverse)
  params = TorqueParams(latAccelFactor=2.0, latAccelOffset=0.0, friction=0.1,
                        steeringAngleDeadzoneDeg=0.0)
  cp = SimpleNamespace(carFingerprint="MAZDA_CX9_2021", steerLimitTimer=0.8,
                       lateralTuning=SimpleNamespace(torque=params))
  mazda = LatControlTorque(cp, None, ci, 0.01)
  assert mazda.torque_from_lateral_accel is forward
  assert mazda.lateral_accel_from_torque is inverse
  assert mazda.pid.pos_limit == pytest.approx(2.0)
  assert mazda.pid.neg_limit == pytest.approx(-2.0)
  cp.carFingerprint = SUBURBAN_FINGERPRINT
  suburban = LatControlTorque(cp, None, ci, 0.01)
  assert suburban.pid.pos_limit > 2.0
  assert suburban.torque_from_lateral_accel(suburban.pid.pos_limit, suburban.torque_params) == pytest.approx(1.0)
  suburban.update_torque_parameters(3.0, 0.0, 0.1)
  assert suburban.torque_from_lateral_accel(suburban.pid.pos_limit, suburban.torque_params) == pytest.approx(1.0)
