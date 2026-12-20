# 4WD Skid-Steer Robot — Fusion 360 CAD & MuJoCo Simulation

Compact, 3D-printable 4WD skid-steer robot enclosure (`99.0 × 70.0 × 67.0 mm`, `PLA Plastic`), complete with Fusion 360 CAD exports (`.step` & 3D-print `.stl`) and a live **MuJoCo 4.2.0** / **MuJoCo Studio** simulation with differential drive, `MPU6050` IMU heading hold, and **Task Studio** navigation verification.

## Hardware Stack
- **Controller:** Seeed Studio XIAO ESP32-S3 (front `-X` USB-C port access)
- **IMU:** MPU6050 6-axis IMU (`mpu6050_accel` + `mpu6050_gyro` modeled in MuJoCo)
- **Motor Driver:** HG7881 4-Channel Motor Driver
- **Motors & Wheels:** 4× N20 100 RPM micro metal gearmotors with `34 mm` wheels
- **Power:** 3S 18650 battery pack (`3× 18650` holder), KCD1-11 rocker power switch, LX-LISC-V2 3S balanced USB-C charger

## Repository Layout
```text
.
├── cad/
│   ├── step/4WD_Robot_Assembly.step    # Complete Fusion 360 assembly STEP export
│   └── stl/
│       ├── 4WD_Chassis_Base.stl        # Support-free 3D-printable PLA chassis base
│       └── 4WD_Chassis_Lid.stl         # Flat-print PLA top cover
├── robot_4wd_rover/
│   ├── model.xml                       # Pure MuJoCo MJCF asset (SI units, actuators & IMU)
│   └── meshes/                         # Visual STL meshes exported from Fusion 360
├── messages.py                         # Shared Studio Event/Snapshot dataclasses
├── sim_plugin.py                       # MuJoCo Studio simulation & skid-steer controller
├── viewer_plugin.py                    # Dear ImGui Rover Control & telemetry panel
└── task_spec.json                      # Task Studio navigation goal, predicates & keyframes
```

## Running the MuJoCo Simulation

Install `mujoco>=4.0.1` (`mujoco.studio` + `mujoco-studio-wasm`) and run with Python 3.11+:

```bash
pip install --upgrade "mujoco>=4.0.1" numpy
python -c "import mujoco; m = mujoco.MjModel.from_xml_path('robot_4wd_rover/model.xml'); print('Loaded', m.nbody, 'bodies')"
```

To launch the interactive **MuJoCo Studio** web simulation with the **4WD Rover Control** panel (`--trust_workspace_plugins`) and **Task Studio** overlays:

```bash
python path/to/studiod.py --workspace_dir=. --trust_workspace_plugins --plugins=path/to/task_studio_plugins.py
```
