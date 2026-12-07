import mujoco
from mjlab.entity.entity import Entity
from mujoco import viewer

from unitree_aliengo_mjlab.unitree_aliengo.aliengo_constants import get_aliengo_robot_cfg


def main():
    robot = Entity(get_aliengo_robot_cfg())
    spec = robot.spec

    init_state = spec.key("init_state")
    qpos = list(init_state.qpos)
    root_pose = qpos[:7]
    robot.root_body.pos = root_pose[:3]
    robot.root_body.quat = root_pose[3:]
    init_state.qpos = qpos[7:]
    spec.delete(spec.joint("floating_base"))

    m: mujoco.MjModel = spec.compile()
    d: mujoco.MjData = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("init_state").id)
    mujoco.mj_forward(m, d)

    for leg in ("FR", "FL", "RR", "RL"):
        foot = d.body(f"{leg}_foot")
        print(leg, "position:", foot.xpos, "quaternion:", foot.xquat)

    viewer.launch(m, d)


if __name__ == "__main__":
    main()
