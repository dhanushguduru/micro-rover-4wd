"""Simulation-side Studio plugin for the 4WD Robot Rover."""

import math
import os

import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

WORKSPACE_DIR = os.path.dirname(os.path.abspath(__file__))
ROBOT_XML = os.path.join(WORKSPACE_DIR, 'robot_4wd_rover', 'model.xml')
SCENE_XML = os.path.join(WORKSPACE_DIR, 'scene.xml')

WHEEL_RADIUS = 0.017
HALF_TRACK = 0.0408
SKID_FACTOR = 1.6
MAX_WHEEL_RAD_S = 11.0  # ~105 RPM for N20 100 RPM geared motors


class SimPlugin(plugin.SimPlugin):
  """Builds the 4WD rover test arena and runs differential + IMU control."""

  linear_speed: float = 0.0
  turn_rate: float = 0.0
  heading_hold: bool = True
  include_course: bool = True
  reset_requested: bool = False
  spec: mujoco.MjSpec | None = None

  # Cached actuator & sensor indices
  act_fl: int = -1
  act_fr: int = -1
  act_rl: int = -1
  act_rr: int = -1
  sens_accel_adr: int = -1
  sens_gyro_adr: int = -1
  sens_wvel_fl: int = -1
  sens_wvel_fr: int = -1
  sens_wvel_rl: int = -1
  sens_wvel_rr: int = -1
  rover_body_id: int = -1

  def build_spec(self) -> mujoco.MjSpec:
    spec = mujoco.MjSpec()
    spec.modelname = '4wd_robot_arena'
    spec.meshdir = os.path.join(WORKSPACE_DIR, 'robot_4wd_rover', 'meshes')
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.specular = [0.1, 0.1, 0.1]
    spec.visual.global_.azimuth = 135
    spec.visual.global_.elevation = -24

    spec.add_texture(
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.28, 0.42, 0.58],
        rgb2=[0.04, 0.06, 0.09],
        width=512,
        height=3072,
    )
    spec.add_texture(
        name='floor_grid',
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.22, 0.25, 0.30],
        rgb2=[0.16, 0.19, 0.23],
        markrgb=[0.45, 0.50, 0.58],
        width=300,
        height=300,
    )
    floor_mat = spec.add_material(
        name='floor_mat', texrepeat=[12, 12], texuniform=True, reflectance=0.15
    )
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'floor_grid'

    world = spec.worldbody
    world.add_light(
        pos=[0.5, 0.5, 2.0],
        dir=[-0.2, -0.2, -1.0],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )
    world.add_geom(
        name='floor',
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[0, 0, 0.05],
        material='floor_mat',
        friction=[1.0, 0.01, 0.0005],
    )

    # Optional test obstacles: low speed bumps + gentle climb ramp + target cones
    if self.include_course:
      # Low 4 mm speed bump strip at X = +0.28 m
      world.add_geom(
          name='bump_1',
          type=mujoco.mjtGeom.mjGEOM_CAPSULE,
          fromto=[0.28, -0.25, 0.0, 0.28, 0.25, 0.0],
          size=[0.004],
          rgba=[0.90, 0.55, 0.15, 1.0],
      )
      # Gentle 5.5 deg climb ramp starting flush at X = 0.50 m -> Z_top = 0.0383 m at X = 0.90 m
      world.add_geom(
          name='climb_ramp_up',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          pos=[0.70, 0.0, 0.0112],
          euler=[0.0, -5.5, 0.0],
          size=[0.20, 0.16, 0.008],
          rgba=[0.32, 0.52, 0.72, 1.0],
      )
      # Target goal platform flush with top of ramp (X = 0.90..1.20 m, Z_top = 0.0383 m)
      goal_plat = world.add_body(name='goal_platform', pos=[1.05, 0.0, 0.01915])
      goal_plat.add_geom(
          name='goal_platform_geom',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          size=[0.15, 0.16, 0.01915],
          rgba=[0.22, 0.58, 0.42, 1.0],
      )
      # Slalom markers on -Y / +Y sides
      for idx, (cx, cy) in enumerate([(0.42, 0.22), (0.42, -0.22), (-0.30, 0.22), (-0.30, -0.22)]):
        world.add_geom(
            name=f'cone_{idx}',
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[cx, cy, 0.025],
            size=[0.015, 0.025],
            rgba=[0.95, 0.30, 0.22, 1.0],
        )

    # Attach exported 4WD rover asset so wheels rest flush at Z=0 (axles at Z=8 mm, wheel R=17 mm -> Z=9.2 mm)
    rover_spec = mujoco.MjSpec.from_file(ROBOT_XML)
    rover_root = world.add_body(name='rover_mount', pos=[0.0, 0.0, 0.0092])
    rover_root.add_freejoint(name='rover_free')
    frame = rover_root.add_frame()
    spec.attach(rover_spec, frame=frame, prefix='rover_')

    return spec

  def _cache_ids(self, model: mujoco.MjModel) -> None:
    self.act_fl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'rover_wheel_fl_drive')
    self.act_fr = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'rover_wheel_fr_drive')
    self.act_rl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'rover_wheel_rl_drive')
    self.act_rr = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'rover_wheel_rr_drive')
    self.rover_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'rover_mount')

    def sens_adr(name: str) -> int:
      sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
      return int(model.sensor_adr[sid]) if sid >= 0 else -1

    self.sens_accel_adr = sens_adr('rover_mpu6050_accel')
    self.sens_gyro_adr = sens_adr('rover_mpu6050_gyro')
    self.sens_wvel_fl = sens_adr('rover_wheel_fl_vel')
    self.sens_wvel_fr = sens_adr('rover_wheel_fr_vel')
    self.sens_wvel_rl = sens_adr('rover_wheel_rl_vel')
    self.sens_wvel_rr = sens_adr('rover_wheel_rr_vel')

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    self.spec = self.build_spec()
    self.handle.set_model(self.spec, watch=[ROBOT_XML])
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self._cache_ids(event.model)
    if self.reset_requested:
      self.reset_requested = False
      mujoco.mj_resetData(event.model, event.data)
      mujoco.mj_forward(event.model, event.data)

  @messages.handler
  def on_reset(self, event: messages.ResetEvent) -> None:
    del event

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_drive_command(self, snapshot: user_messages.DriveCommand) -> None:
    rebuild = snapshot.include_course != self.include_course
    self.linear_speed = float(np.clip(snapshot.linear_speed, -0.20, 0.20))
    self.turn_rate = float(np.clip(snapshot.turn_rate, -3.5, 3.5))
    self.heading_hold = bool(snapshot.heading_hold)
    if rebuild:
      self.include_course = bool(snapshot.include_course)
      self.reset_requested = True
      self.handle.reload()

  @messages.handler
  def on_bake(self, event: user_messages.BakeEvent) -> None:
    del event
    if self.spec is None:
      return
    with open(SCENE_XML, 'w', encoding='utf-8') as f:
      f.write(self.spec.to_xml())
    self.handle.dispatch(messages.LoadModelEvent(path=SCENE_XML))

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    data = event.data
    if min(self.act_fl, self.act_fr, self.act_rl, self.act_rr) < 0:
      return

    yaw_cmd = self.turn_rate
    if self.heading_hold and self.sens_gyro_adr >= 0 and abs(self.linear_speed) > 0.005:
      gyro_z = float(data.sensordata[self.sens_gyro_adr + 2])
      yaw_cmd = self.turn_rate + 0.65 * (self.turn_rate - gyro_z)

    omega_l = (self.linear_speed - yaw_cmd * HALF_TRACK * SKID_FACTOR) / WHEEL_RADIUS
    omega_r = (self.linear_speed + yaw_cmd * HALF_TRACK * SKID_FACTOR) / WHEEL_RADIUS
    omega_l = float(np.clip(omega_l, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S))
    omega_r = float(np.clip(omega_r, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S))

    data.ctrl[self.act_fl] = omega_l
    data.ctrl[self.act_rl] = omega_l
    data.ctrl[self.act_fr] = omega_r
    data.ctrl[self.act_rr] = omega_r

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    data = event.data
    px = py = pz = spd = 0.0
    if self.rover_body_id >= 0:
      p = data.xpos[self.rover_body_id]
      px, py, pz = float(p[0]), float(p[1]), float(p[2])
      v = data.cvel[self.rover_body_id, 3:6]
      spd = float(math.hypot(float(v[0]), float(v[1])))

    gz = float(data.sensordata[self.sens_gyro_adr + 2]) if self.sens_gyro_adr >= 0 else 0.0
    az = float(data.sensordata[self.sens_accel_adr + 2]) if self.sens_accel_adr >= 0 else 0.0

    r_to_rpm = 60.0 / (2.0 * math.pi)
    rpm_fl = float(data.sensordata[self.sens_wvel_fl]) * r_to_rpm if self.sens_wvel_fl >= 0 else 0.0
    rpm_fr = float(data.sensordata[self.sens_wvel_fr]) * r_to_rpm if self.sens_wvel_fr >= 0 else 0.0
    rpm_rl = float(data.sensordata[self.sens_wvel_rl]) * r_to_rpm if self.sens_wvel_rl >= 0 else 0.0
    rpm_rr = float(data.sensordata[self.sens_wvel_rr]) * r_to_rpm if self.sens_wvel_rr >= 0 else 0.0

    self.handle.send_to_viewer(
        user_messages.RoverTelemetry(
            sim_time=float(data.time),
            pos_x=px,
            pos_y=py,
            pos_z=pz,
            speed_mps=spd,
            gyro_z_rps=gz,
            accel_z_mps2=az,
            wheel_rpm_fl=rpm_fl,
            wheel_rpm_fr=rpm_fr,
            wheel_rpm_rl=rpm_rl,
            wheel_rpm_rr=rpm_rr,
        )
    )
