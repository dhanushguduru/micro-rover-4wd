"""Shared MuJoCo arena builder for MicroRover-4WD studio and web exports."""

import os
import mujoco

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
ROBOT_XML = os.path.join(SIM_DIR, 'robot_4wd_rover', 'model.xml')
MESHES_DIR = os.path.join(SIM_DIR, 'robot_4wd_rover', 'meshes')


def build_arena_spec(
    include_course: bool = True,
    meshdir: str | None = None,
) -> mujoco.MjSpec:
  """Build the complete 4WD rover arena MjSpec with optional obstacle course."""
  spec = mujoco.MjSpec()
  spec.modelname = '4wd_robot_arena'
  spec.meshdir = meshdir if meshdir is not None else MESHES_DIR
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

  if include_course:
    # Low 4 mm speed bump strip at X = +0.28 m
    world.add_geom(
        name='bump_1',
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.28, -0.25, 0.0, 0.28, 0.25, 0.0],
        size=[0.004],
        rgba=[0.90, 0.55, 0.15, 1.0],
    )
    # Gentle 5.5 deg climb ramp starting flush at X = 0.50 m -> Z_top = 0.0383 m
    world.add_geom(
        name='climb_ramp_up',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.70, 0.0, 0.0112],
        euler=[0.0, -5.5, 0.0],
        size=[0.20, 0.16, 0.008],
        rgba=[0.32, 0.52, 0.72, 1.0],
    )
    # Target goal platform flush with top of ramp (X = 0.90..1.20 m)
    goal_plat = world.add_body(name='goal_platform', pos=[1.05, 0.0, 0.01915])
    goal_plat.add_geom(
        name='goal_platform_geom',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.15, 0.16, 0.01915],
        rgba=[0.22, 0.58, 0.42, 1.0],
    )
    for idx, (cx, cy) in enumerate(
        [(0.42, 0.22), (0.42, -0.22), (-0.30, 0.22), (-0.30, -0.22)]
    ):
      world.add_geom(
          name=f'cone_{idx}',
          type=mujoco.mjtGeom.mjGEOM_CYLINDER,
          pos=[cx, cy, 0.025],
          size=[0.015, 0.025],
          rgba=[0.95, 0.30, 0.22, 1.0],
      )

  rover_spec = mujoco.MjSpec.from_file(ROBOT_XML)
  rover_root = world.add_body(name='rover_mount', pos=[0.0, 0.0, 0.0092])
  rover_root.add_freejoint(name='rover_free')
  frame = rover_root.add_frame()
  spec.attach(rover_spec, frame=frame, prefix='rover_')

  return spec
