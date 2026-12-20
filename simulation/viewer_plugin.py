"""Viewer-side Dear ImGui Studio plugin for driving and inspecting the 4WD rover."""

import os
import pathlib

import messages as user_messages
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui

WORKSPACE_DIR = pathlib.Path(os.path.abspath(__file__)).parent


class ViewerPlugin(plugin.ViewerPlugin):
  """4WD Rover Drive & IMU Control Panel."""

  linear_speed: float = 0.0
  turn_rate: float = 0.0
  heading_hold: bool = True
  include_course: bool = True
  telemetry: user_messages.RoverTelemetry = user_messages.RoverTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.RoverTelemetry) -> None:
    self.telemetry = snapshot

  def _send_drive(self) -> None:
    self.viewer.send_to_sim(
        user_messages.DriveCommand(
            linear_speed=self.linear_speed,
            turn_rate=self.turn_rate,
            heading_hold=self.heading_hold,
            include_course=self.include_course,
        )
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        '4WD Rover Control###RoverControlWindow', self.window_open
    )
    try:
      if not expanded:
        return

      imgui.TextUnformatted('N20 100RPM Skid-Steer Drive')
      changed = False
      spd_chg, self.linear_speed = imgui.SliderFloat(
          'Speed (m/s)##RoverSpeed', self.linear_speed, -0.18, 0.18
      )
      trn_chg, self.turn_rate = imgui.SliderFloat(
          'Turn (rad/s)##RoverTurn', self.turn_rate, -3.0, 3.0
      )
      imu_chg, self.heading_hold = imgui.Checkbox(
          'MPU6050 Heading Hold##HeadingHold', self.heading_hold
      )
      crs_chg, self.include_course = imgui.Checkbox(
          'Include Ramp & Bumps##IncludeCourse', self.include_course
      )
      changed = spd_chg or trn_chg or imu_chg or crs_chg

      # Quick drive buttons
      if imgui.Button('Forward##BtnFwd'):
        self.linear_speed = 0.14
        self.turn_rate = 0.0
        changed = True
      imgui.SameLine()
      if imgui.Button('Stop##BtnStop'):
        self.linear_speed = 0.0
        self.turn_rate = 0.0
        changed = True
      imgui.SameLine()
      if imgui.Button('Turn L##BtnLeft'):
        self.linear_speed = 0.08
        self.turn_rate = 1.6
        changed = True
      imgui.SameLine()
      if imgui.Button('Turn R##BtnRight'):
        self.linear_speed = 0.08
        self.turn_rate = -1.6
        changed = True

      if changed:
        self._send_drive()

      if imgui.Button('Reset Rover Pose##BtnReset'):
        self.linear_speed = 0.0
        self.turn_rate = 0.0
        self._send_drive()
        self.viewer.send_to_sim(messages.ResetEvent())

      imgui.Separator()
      t = self.telemetry
      imgui.TextUnformatted(f'Time: {t.sim_time:.2f} s   Speed: {t.speed_mps:.3f} m/s')
      imgui.TextUnformatted(f'Pos:  ({t.pos_x:+.3f}, {t.pos_y:+.3f}, {t.pos_z:+.3f}) m')
      imgui.TextUnformatted(f'MPU6050 Gyro Z: {t.gyro_z_rps:+.2f} rad/s | Az: {t.accel_z_mps2:.2f} m/s^2')
      imgui.TextUnformatted(
          f'RPM  FL:{t.wheel_rpm_fl:+.0f}  FR:{t.wheel_rpm_fr:+.0f}  '
          f'RL:{t.wheel_rpm_rl:+.0f}  RR:{t.wheel_rpm_rr:+.0f}'
      )
    finally:
      imgui.End()
