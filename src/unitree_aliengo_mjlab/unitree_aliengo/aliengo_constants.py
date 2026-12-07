import math
from pathlib import Path

import mujoco
from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.actuator import ElectricActuator, reflected_inertia
from mjlab.utils.spec_config import CollisionCfg

from unitree_aliengo_mjlab import ALIENGO_SRC_PATH

##
# MJCF and assets.
##

ALIENGO_XML: Path = ALIENGO_SRC_PATH / "unitree_aliengo" / "xmls" / "aliengo.xml"
assert ALIENGO_XML.exists()


def get_spec() -> mujoco.MjSpec:
    return mujoco.MjSpec.from_file(str(ALIENGO_XML))


##
# Actuator config.
##

# Rotor inertia about each rotor's spin axis.
# Ref: https://github.com/unitreerobotics/unitree_ros/blob/master/robots/aliengo_description/xacro/const.xacro
HIP_THIGH_ROTOR_INERTIA = 0.000138702  # hip ixx, thigh iyy
CALF_ROTOR_INERTIA = 0.000133031  # calf iyy

# Gearbox.
# ESTIMATE: Unitree does not publish the Aliengo gear ratio. 9 is assumed from the A1-generation motors.
HIP_THIGH_GEAR_RATIO = 9.0
# Derived: while all the motors seem to be the same, calf/hip effort (44.4 / 35.278)
# and velocity (20 / 15.89) limits both scale by ~1.2586. Go1/Go2 also have additional reduction in calves.
CALF_GEAR_RATIO = HIP_THIGH_GEAR_RATIO * (44.4 / 35.278)

HIP_THIGH_ACTUATOR = ElectricActuator(
    reflected_inertia=reflected_inertia(HIP_THIGH_ROTOR_INERTIA, HIP_THIGH_GEAR_RATIO),
    velocity_limit=20.0,
    effort_limit=35.278,
)
CALF_ACTUATOR = ElectricActuator(
    reflected_inertia=reflected_inertia(CALF_ROTOR_INERTIA, CALF_GEAR_RATIO),
    velocity_limit=15.89,
    effort_limit=44.4,
)

NATURAL_FREQ = 10 * 2.0 * math.pi  # 10Hz
DAMPING_RATIO = 2.0

STIFFNESS_HIP_THIGH = HIP_THIGH_ACTUATOR.reflected_inertia * NATURAL_FREQ**2
DAMPING_HIP_THIGH = 2 * DAMPING_RATIO * HIP_THIGH_ACTUATOR.reflected_inertia * NATURAL_FREQ

STIFFNESS_CALF = CALF_ACTUATOR.reflected_inertia * NATURAL_FREQ**2
DAMPING_CALF = 2 * DAMPING_RATIO * CALF_ACTUATOR.reflected_inertia * NATURAL_FREQ

ALIENGO_HIP_THIGH_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
    target_names_expr=(".*_hip_joint", ".*_thigh_joint"),
    stiffness=STIFFNESS_HIP_THIGH,
    damping=DAMPING_HIP_THIGH,
    effort_limit=HIP_THIGH_ACTUATOR.effort_limit,
    armature=HIP_THIGH_ACTUATOR.reflected_inertia,
)

ALIENGO_CALF_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
    target_names_expr=(".*_calf_joint",),
    stiffness=STIFFNESS_CALF,
    damping=DAMPING_CALF,
    effort_limit=CALF_ACTUATOR.effort_limit,
    armature=CALF_ACTUATOR.reflected_inertia,
)

##
# Keyframes.
##

INIT_STATE = EntityCfg.InitialStateCfg(
    pos=(0.0, 0.0, 0.385),
    joint_pos={
        ".*R_hip_joint": -0.1,
        ".*L_hip_joint": 0.1,
        "F[LR]_thigh_joint": 0.8,
        "R[LR]_thigh_joint": 1.0,
        ".*_calf_joint": -1.5,
    },
    joint_vel={".*": 0.0},
)

##
# Collision config.
##

_foot_regex = "^[FR][LR]_foot_collision$"

# This disables all collisions except the feet.
# Furthermore, feet self collisions are disabled.
FEET_ONLY_COLLISION = CollisionCfg(
    geom_names_expr=(_foot_regex,),
    contype=0,
    conaffinity=1,
    condim=3,
    priority=1,
    friction=(0.6,),
    solimp=(0.9, 0.95, 0.023),
)

# This enables all collisions.
FULL_COLLISION = CollisionCfg(
    geom_names_expr=(".*_collision",),
    contype=1,
    conaffinity=1,
    # Harden all collision geoms.
    solref=(0.01, 1),
    # Configure feet colliders. Other colliders are frictionless (condim=1).
    condim={_foot_regex: 6, ".*_collision": 1},
    priority={_foot_regex: 1, ".*": 0},
    friction={_foot_regex: (1, 5e-3, 5e-4)},
)

##
# Final config.
##

ALIENGO_ARTICULATION = EntityArticulationInfoCfg(
    actuators=(ALIENGO_HIP_THIGH_ACTUATOR_CFG, ALIENGO_CALF_ACTUATOR_CFG),
    soft_joint_pos_limit_factor=0.9,
)


def get_aliengo_robot_cfg() -> EntityCfg:
    """Get a fresh AlienGo robot configuration instance.

    Returns a new EntityCfg instance each time to avoid mutation issues when
    the config is shared across multiple places.
    """
    return EntityCfg(
        init_state=INIT_STATE,
        collisions=(FULL_COLLISION,),
        spec_fn=get_spec,
        articulation=ALIENGO_ARTICULATION,
    )


ALIENGO_ACTION_SCALE: dict[str, float] = {}
for a in ALIENGO_ARTICULATION.actuators:
    assert isinstance(a, BuiltinPositionActuatorCfg)
    e = a.effort_limit
    s = a.stiffness
    names = a.target_names_expr
    assert e is not None
    for n in names:
        ALIENGO_ACTION_SCALE[n] = 0.25 * e / s
