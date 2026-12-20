"""Shared message definitions between sim_plugin.py and viewer_plugin.py."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class DriveCommand(messages.Snapshot):
  """UI -> sim: differential skid-steer drive target and course setup."""

  linear_speed: float = 0.0   # m/s (-0.18 .. +0.18)
  turn_rate: float = 0.0      # rad/s (-3.0 .. +3.0)
  heading_hold: bool = True   # Closed-loop MPU6050 gyro yaw-rate hold
  include_course: bool = True # Spawn test ramp & speed bumps


@dataclasses.dataclass(frozen=True)
class BakeEvent(messages.Event):
  """UI -> sim: write the current scene to scene.xml and show that file."""


@dataclasses.dataclass(frozen=True)
class RoverTelemetry(messages.Snapshot):
  """sim -> UI: live chassis pose, MPU6050 IMU, and 4-wheel RPMs."""

  sim_time: float = 0.0
  pos_x: float = 0.0
  pos_y: float = 0.0
  pos_z: float = 0.0
  speed_mps: float = 0.0
  gyro_z_rps: float = 0.0
  accel_z_mps2: float = 0.0
  wheel_rpm_fl: float = 0.0
  wheel_rpm_fr: float = 0.0
  wheel_rpm_rl: float = 0.0
  wheel_rpm_rr: float = 0.0
