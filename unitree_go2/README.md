# go2_description

This package provides an accurate model of the Unitree Go2 robot in multiple formats. The URDF and MJCF (MuJoCo XML) files are sourced from official Unitree repositories.

## Files

- **URDF**
  - [urdf/go2-unitree_ros.urdf](urdf/go2-unitree_ros.urdf) — [source](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/go2_description/urdf/go2_description.urdf)
  - [urdf/go2.urdf](urdf/go2.urdf) — modified from `go2-unitree_ros.urdf` for Isaac Gym training
  - [urdf/go2-unitree_rl_gym.urdf](urdf/go2-unitree_rl_gym.urdf) — [source](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/resources/robots/go2/urdf/go2.urdf)
- **MJCF (MuJoCo XML)**
  - [xml/go2-unitree_mujoco.xml](xml/go2-unitree_mojuco.xml) — [source](https://github.com/unitreerobotics/unitree_mujoco/blob/main/unitree_robots/go2/go2.xml)

---

## Model Comparison

### `go2` vs. `go2-unitree_ros`

| Aspect | `go2` | `go2-unitree_ros` |
|---|---|---|
| Mesh paths | Relative paths for `.dae` files | Absolute/package paths |
| Calf material | Removed | Present |

### `go2-unitree_ros` vs. `go2-unitree_rl_gym`

| Aspect | `go2-unitree_ros` | `go2-unitree_rl_gym` |
|---|---|---|
| Rotor inertia | Included | Not included |
| Knee torque limit | Larger | Smaller |

---

## Usage

### Visualization

After building, use the launch file to visualize the robot in RViz:

```bash
cd ~/go2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select go2_description
source install/setup.bash
ros2 launch go2_description go2_rviz.launch.py
```

This opens RViz with the Go2 URDF model.

### Physics Comparison Scripts (URDF / MJCF)

This workspace includes scripts to compare physics-only properties (mass, COM, inertia, and joint parameters) between URDF and MJCF models.

**Main tool:** [compare_articulation_physics.py](scripts/compare_articulation_physics.py)

- Compares **bodies**: mass, centre of mass, inertia tensor
- Compares **joints**: origin (`xyz` / `rpy`), axis, limits, damping, friction, armature, and actuator `ctrlrange` (MJCF)
- `--ignore_missing` — skip bodies/joints that only appear in one file
- `--body_tol` (default `1e-3`) — suppress negligible mass/inertia differences

**Examples** (run from the package root):

```bash
# Compare two URDFs (useful when validating modifications)
python3 scripts/compare_articulation_physics.py \
  --a urdf/go2-unitree_ros.urdf \
  --b urdf/go2-unitree_rl_gym.urdf \
  --ignore_missing \
  --max_bodies 30

# Write a machine-readable report (useful for regression checks)
python3 scripts/compare_articulation_physics.py \
  --a xml/go2-unitree_mojuco.xml \
  --b urdf/go2-unitree_rl_gym.urdf \
  --ignore_missing \
  --json_out /tmp/go2_physics_diff.json
```

---

## Known Issues

1. In Isaac Gym, `flip_visual_attachments` must be set to `true` for the Go2 visuals to render correctly.

---
