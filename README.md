<p align="center">
  <img src="docs/images/banner.png" alt="MicroRover-4WD Banner" width="100%" />
</p>

# MicroRover-4WD

> Open-source, support-free 3D-printable **4WD skid-steer rover** (`99.0 × 70.0 × 67.0 mm`, `PLA Plastic`) designed in **Autodesk Fusion 360** and validated in **MuJoCo 4.2.0 / MuJoCo Studio** with differential drive actuation, simulated **MPU6050** IMU heading-hold control, and **Task Studio** navigation verification.

[![MuJoCo](https://img.shields.io/badge/MuJoCo-4.2.0-0A66C2?style=flat-square)](https://mujoco.org/)
[![Launch MuJoCo in Browser](https://img.shields.io/badge/Launch%20Sim-MuJoCo%20WASM-22C55E?style=flat-square)](https://dhanushguduru.github.io/micro-rover-4wd/)
[![Fusion 360](https://img.shields.io/badge/CAD-Autodesk%20Fusion%20360-E56717?style=flat-square)](https://www.autodesk.com/products/fusion-360/overview)
[![Material](https://img.shields.io/badge/3D%20Print-PLA%20Plastic-2EA043?style=flat-square)](#mechanical--3d-print-specifications)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg?style=flat-square)](LICENSE)

---

## Simulation & CAD Videos

| Exploded Assembly View (`8 s`) | 6-Stage Design & Build Process (`9 s`) |
| :---: | :---: |
| ![Exploded Assembly View](docs/videos/rover_exploded_view.gif) | ![Design & Build Process](docs/videos/rover_design_process.gif) |
| **MP4:** [`docs/videos/rover_exploded_view.mp4`](docs/videos/rover_exploded_view.mp4) | **MP4:** [`docs/videos/rover_design_process.mp4`](docs/videos/rover_design_process.mp4) |

| Ramp Climb, Bump Cross & Skid-Steer Turn (`10 s`) | 360° Filament PBR Showcase & Collision Overlay (`8 s`) |
| :---: | :---: |
| ![Ramp Climb Rollout](docs/videos/rover_ramp_climb.gif) | ![360 Turntable Showcase](docs/videos/rover_turntable.gif) |
| **MP4:** [`docs/videos/rover_ramp_climb.mp4`](docs/videos/rover_ramp_climb.mp4) | **MP4:** [`docs/videos/rover_turntable.mp4`](docs/videos/rover_turntable.mp4) |

---

## Visual Showcase

| Front Isometric (XIAO USB-C Access) | Rear Isometric (KCD1-11 Switch) | Internal Layout & Electronics Tier |
| :---: | :---: | :---: |
| ![Front Isometric View](docs/images/cad_assembly_front_iso.png) | ![Rear Isometric View](docs/images/cad_assembly_rear_iso.png) | ![Internal Electronics View](docs/images/cad_internals_iso.png) |

| MuJoCo Ramp & Obstacle Arena | MuJoCo Multi-Scenario Physics Audit | 360° Turntable Keyframe Sheet |
| :---: | :---: | :---: |
| ![MuJoCo Arena Simulation](docs/images/mujoco_arena.png) | ![MuJoCo Physics Audit](docs/images/mujoco_physics_audit.png) | ![Turntable Keyframes](docs/images/rover_turntable_keyframes.png) |

---

## Mechanical & 3D-Print Specifications

| Parameter | Specification | Notes |
| :--- | :--- | :--- |
| **Enclosure Dimensions** | `99.0 × 70.0 × 67.0 mm` | `4WD_Chassis_Base` (`63.5 mm`) + `4WD_Chassis_Lid` (`3.5 mm`) |
| **Full Assembly Envelope** | `105.6 × 90.2 × 76.0 mm` | Includes `34 mm` wheels and rear rocker switch bevel |
| **Filament Material** | `PLA Plastic` | Density `1240 kg/m³`, Young's Modulus `3500 MPa`, Poisson's Ratio `0.36`, Yield `50 MPa` |
| **Printed PLA Mass (100% solid)** | `121.78 g` | Chassis Base: `92.24 g` (`74.39 cm³`) · Lid: `29.54 g` (`23.82 cm³`) |
| **Printability Features** | Support-free `45°` geometries | Diamond/chamfered side vents, `45°`-peaked USB-C cutouts, flat-print lid |
| **Motor Retention** | `4×` Snap-in N20 Cradles | `10.80 mm` top throat with `45°` lead-in bevels for top-down motor insertion |
| **Lid Fasteners** | `4× M3` Screws | Counterbored corner holes at `(-43.8, ±31.8) mm` and `(+48.8, ±31.8) mm` |

---

## Hardware & Electronics Stack

| Tier | Component | Details & Mounting |
| :--- | :--- | :--- |
| **Upper (`Z = 39.6–61.6 mm`)** | `3S 18650` Battery Holder | Enclosed under `4WD_Chassis_Lid`, supported on front/rear shelves with `11.0 mm` center wire chute |
| **Middle (`Z = 20.5–35.0 mm`)** | `50 × 70 mm` Prototype PCB | Hosts `Seeed Studio XIAO ESP32-S3` (USB-C flush at `-X` front wall), `MPU6050` IMU, and `MP1584` 5V buck on female pin strips |
| **Rear Side (`+X` / `+Y`)** | `KCD1-11` Switch & `LX-LISC-V2` Charger | Rear rocker switch (`6.5 mm` pin clearance to PCB); vertical `3S` balanced USB-C charger bay behind rear-right motor bay |
| **Lower (`Z = 3.0–17.1 mm`)** | `HG7881` 4-Ch Motor Driver & `4× N20` | `HG7881` centered beneath PCB; `4× N20 100 RPM` gearmotors driving `34 mm × 8.6 mm` wheels |

### Electrical Wiring Diagram

![MicroRover-4WD Wiring Diagram](docs/images/wiring_diagram.png)

---

## MuJoCo Simulation & Verification

### Robot Model ([`simulation/robot_4wd_rover/model.xml`](simulation/robot_4wd_rover/model.xml))

| Property | Value | Details |
| :--- | :--- | :--- |
| **Coordinate Convention** | `+X` Front, `+Y` Left, `+Z` Up | Strict SI (`m`, `kg`, `rad`) |
| **Calibrated Robot Mass** | `410.0 g` (`4.0221 N`) | `362 g` chassis/battery/electronics + `4 × 12 g` wheels |
| **Wheel Joints & Actuators** | `4×` Hinge (`±12 rad/s`, `±0.18 N·m`) | `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr` (`condim="4"`, `friction="1.15 0.015 0.0008"`) |
| **Simulated IMU (`MPU6050`)** | `<accelerometer>` + `<gyro>` | Mounted at `pos="0.0075 -0.013 0.02765" m` on `mpu6050_imu` site |

### Physics & Task Verification Results

| Check | Outcome | Measured Metrics |
| :--- | :--- | :--- |
| **Static & Mesh Hygiene** | **PASS** | `0` errors, `0` warnings (`5` STL visual meshes, clean analytic colliders) |
| **6-Pose Drop & Hover** | **PASS** | Upright hover gap `-0.048 mm`, normal force `4.0221 N == 4.0221 N`, `0` NaNs |
| **Auto-Scaled Tilt Sweep** | **INFO** | Static traction/tip limits: `35.2° / 43.0°` (`X`), `41.7° / >55.0°` (`Y`) |
| **Articulation Sweep (`4` Wheels)** | **PASS** | Full-range wheel rotation with zero self-collision |
| **Straight Drive Smoke Test** | **PASS** | `8.0 rad/s` for `1.0 s` → `ΔX = +0.1311 m`, `Y = 0.0 m`, `Z = 0.0089 m` |
| **Task Studio (`rover_ramp_climb`)** | **PASS** | Cleared `4 mm` speed bump & `5.5°` ramp onto `goal_platform`; `4/4` keyframes feasible; `1/1` goal predicate passed (`goal_max_drift_m = 0.00001 m`) |

---

## Repository Structure

```text
.
├── .github/workflows/
│   └── mujoco-browser.yml              # GitHub Action to build & launch MuJoCo WASM in browser
├── cad/
│   ├── 3mf/
│   │   ├── 4WD_Chassis_Base.3mf        # 3MF printable PLA chassis base
│   │   ├── 4WD_Chassis_Lid.3mf         # 3MF printable flat PLA top cover
│   │   └── 4WD_Robot_Assembly.3mf      # Complete multi-part 3MF assembly
│   ├── step/4WD_Robot_Assembly.step    # Complete Fusion 360 assembly (STEP AP214)
│   └── stl/
│       ├── 4WD_Chassis_Base.stl        # Support-free 3D-printable PLA chassis base
│       └── 4WD_Chassis_Lid.stl         # Flat-print PLA top cover
├── docs/
│   ├── images/                         # CAD showcase renders, keyframe sheets & physics plots
│   └── videos/                         # Simulated rollout & 360° Filament PBR turntable (.mp4 + .gif)
├── firmware/
│   ├── main/                           # ESP-IDF v5.x firmware (HG7881 PWM, MPU6050 I2C, Wi-Fi/ESP-NOW)
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   └── README.md                       # Pinout table, build & flash guide
├── simulation/
│   ├── robot_4wd_rover/
│   │   ├── model.xml                   # Pure MJCF robot definition
│   │   └── meshes/                     # Meters-scaled visual STLs for MuJoCo
│   ├── web/
│   │   └── index.html                  # Browser Three.js + MuJoCo WASM simulator UI
│   ├── arena_builder.py                # Shared MjSpec arena builder (Studio & Web)
│   ├── export_web_scene.py             # Static WASM bundle exporter & XML normalizer
│   ├── messages.py                     # Shared Studio Event & Snapshot dataclasses
│   ├── sim_plugin.py                   # Arena builder, skid-steer mixer & gyro heading-hold
│   ├── viewer_plugin.py                # Dear ImGui Rover Control & IMU/RPM telemetry panel
│   ├── task_spec.json                  # Task Studio predicates & keyframe definitions
│   └── requirements.txt
└── LICENSE
```

---

## Quickstart

### 1. 3D Printing
Slice the `.3mf` files ([`cad/3mf/4WD_Chassis_Base.3mf`](cad/3mf/4WD_Chassis_Base.3mf), [`cad/3mf/4WD_Chassis_Lid.3mf`](cad/3mf/4WD_Chassis_Lid.3mf)) or `.stl` files ([`cad/stl/4WD_Chassis_Base.stl`](cad/stl/4WD_Chassis_Base.stl), [`cad/stl/4WD_Chassis_Lid.stl`](cad/stl/4WD_Chassis_Lid.stl)) directly in **PLA** (`0.2 mm` layer height, `20–25%` gyroid infill, **no supports required**).

### 2. MuJoCo Simulation

#### Option A: Launch Directly in Browser (MuJoCo WASM + GitHub Pages)
- **Live URL:** https://dhanushguduru.github.io/micro-rover-4wd/ (auto-built and deployed by [`.github/workflows/mujoco-browser.yml`](.github/workflows/mujoco-browser.yml) on push or via **Actions → Launch MuJoCo in Browser → Run workflow**)
- **Local browser preview:**
```bash
pip install -r simulation/requirements.txt
python simulation/export_web_scene.py --out simulation/_site
python -m http.server 8000 --directory simulation/_site
```
Then open `http://localhost:8000` (controls: `W/A/S/D` or arrow keys, `Climb Ramp Demo`, `Heading Hold`, `Collision Hulls`).

#### Option B: Local Python / MuJoCo Studio
```bash
pip install -r simulation/requirements.txt
python -c "import mujoco; m = mujoco.MjModel.from_xml_path('simulation/robot_4wd_rover/model.xml'); print('Bodies:', m.nbody, 'Actuators:', m.nu)"
```

To run the interactive **MuJoCo Studio** web simulation with the **4WD Rover Control** panel and **Task Studio** navigation goal overlays:
```bash
python path/to/studiod.py --workspace_dir=simulation --trust_workspace_plugins --plugins=path/to/task_studio_plugins.py
```
