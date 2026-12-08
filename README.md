# Unitree Aliengo for mjlab

![Unitree Aliengo in MuJoCo](https://raw.githubusercontent.com/kittvnebluda/unitree-aliengo-mjlab/main/media/aliengo.png)

The Unitree Aliengo quadruped, packaged for [mjlab](https://github.com/mujocolab/mjlab).
It contains the MJCF model, actuator gains, collision presets and a starting pose.
It does not contain any tasks. Use it as the robot in your own mjlab task.

## Add it to your project

```bash
uv add unitree-aliengo-mjlab
```

Requires Python 3.10+ and mjlab 1.6+.

```python
from unitree_aliengo_mjlab import ALIENGO_ACTION_SCALE, get_aliengo_robot_cfg

cfg.scene.entities = {"robot": get_aliengo_robot_cfg()}
cfg.actions["joint_pos"].scale = ALIENGO_ACTION_SCALE
```

The root body is named `trunk`, as in Go1, so mjlab's Go1 task configs carry
over with few changes.

To look at the model:

```bash
uv run aliengo-view
```

**Only want the model?** Copy `src/unitree_aliengo_mjlab/unitree_aliengo/xmls/`.
`aliengo.xml` and its meshes work on their own in plain MuJoCo.

## Actuators

The gains follow the method of mjlab's Go1. Each joint's armature is the
motor's reflected inertia (rotor inertia × gear ratio²). Stiffness and damping
are then set for a 10 Hz natural frequency and a damping ratio of 2.

| Joints | Effort | Velocity | Gear ratio | Armature | kp | kd |
|---|---|---|---|---|---|---|
| Hip, thigh | 35.278 Nm | 20 rad/s | 9 | 0.0112 | 44.4 | 2.82 |
| Calf | 44.4 Nm | 15.89 rad/s | 11.33 | 0.0171 | 67.4 | 4.29 |

> [!NOTE]
> The gear ratios are estimates, not measured values. Armature, kp and kd all depend on them.

The rotor inertias and joint limits come from Unitree's official
[`aliengo_description`](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/aliengo_description).

### The gear ratio of 9 is an estimate

Unitree doesn't publish the Aliengo gear ratio, and the URDF uses a
placeholder of 1. Here's how the values were chosen:

- **Hip and thigh: 9.** This is the ratio of the Unitree A1, which is from the
  same generation of Unitree motors. It wasn't measured on an Aliengo.
- **Calf: 9 × 1.2586 ≈ 11.33.** This part is derived from the URDF. The calf's
  effort limit is 1.2586× the hip's (44.4 / 35.278), and its velocity limit
  is lower by the same factor (20 / 15.89). That pattern means the same motor
  with extra reduction on the calf, as in Go1.

## Licensing

Everything in this repository is under the **BSD 3-Clause License**.

- **Code:** © 2026 Grigorii Sizikov, see `LICENSE`.
- **Robot model:** the meshes, inertias and joint limits come from Unitree's
  [`unitree_ros`](https://github.com/unitreerobotics/unitree_ros), © Unitree
  Robotics, also BSD 3-Clause. Their notice is kept in
  `LICENSES/unitree_ros-BSD-3-Clause.txt`.

Unitree and Aliengo are trademarks of Unitree Robotics. This project is not
affiliated with or endorsed by Unitree Robotics.
