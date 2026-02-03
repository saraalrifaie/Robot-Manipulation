from typing import List

MOVE_GROUP_ARM: str = "arm"
MOVE_GROUP_GRIPPER: str = "gripper"

OPEN_GRIPPER_JOINT_POSITIONS: List[float] = [0.04, 0.04]
CLOSED_GRIPPER_JOINT_POSITIONS: List[float] = [0.0, 0.0]


def joint_names(prefix: str = "") -> List[str]:
    return [
        prefix + "joint1",
        prefix + "joint2",
        prefix + "joint3",
        prefix + "joint4",
        prefix + "virtual_roll_joint",
        prefix + "virtual_yaw_joint",
    ]


def base_link_name(prefix: str = "") -> str:
    return "world"


def end_effector_name(prefix: str = "") -> str:
    return prefix + "end_effector_link"


def gripper_joint_names(prefix: str = "") -> List[str]:
    return [
        prefix + "gripper",
        prefix + "gripper_sub",
    ]
