"""Experimental Suburban-only torque shaping for the v2 lateral controller.

The mapping preserves normalized torque rails. It does not change the vehicle
interface, learned torque parameters, command rate limits, or safety firmware.
"""
import math

SUBURBAN_FINGERPRINT = "CHEVROLET_SUBURBAN_CAMERA_11TH_GEN"
WEIGHT = 0.25


def shape_torque(z: float) -> float:
  """Map the existing normalized torque request through the study's soft curve."""
  return (1.0 - WEIGHT) * z + WEIGHT * 0.5 * math.tanh(z / 0.5)


def unshape_torque(torque: float) -> float:
  """Inverse of the strictly increasing odd mapping, including at the rails."""
  if torque == 0.0:
    return torque
  target = abs(torque)
  lo, hi = 0.0, target / (1.0 - WEIGHT)
  for _ in range(60):
    mid = (lo + hi) * 0.5
    if shape_torque(mid) < target:
      lo = mid
    else:
      hi = mid
  return math.copysign((lo + hi) * 0.5, torque)


def configure_suburban_torque_map(controller, fingerprint: str) -> bool:
  """Wrap the existing mapping only for the camera-equipped Suburban."""
  if fingerprint != SUBURBAN_FINGERPRINT:
    return False

  original_forward = controller.torque_from_lateral_accel
  original_inverse = controller.lateral_accel_from_torque

  def forward(accel, params):
    return shape_torque(float(original_forward(accel, params)))

  def inverse(torque, params):
    return original_inverse(unshape_torque(float(torque)), params)

  controller.torque_from_lateral_accel = forward
  controller.lateral_accel_from_torque = inverse
  return True
