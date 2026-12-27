"""Explicit external RobotReference contracts, independent of RobotCfg order."""

from dataclasses import dataclass


# RobotReference schema 2 has no joint_names field. Its G1 publishers use
# robot-policy-deploy/robots/g1.py:G1_JOINT_NAMES, independently of the
# receiving robot configuration or the policy's simulation joint order.
RPD_G1_JOINT_NAMES = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)


@dataclass(frozen=True)
class RobotReferenceContract:
    asset: str
    joint_names: tuple[str, ...]
    root_body_name: str
    schema_version: int = 2

    def joint_indices(self, target_names):
        if len(target_names) != len(self.joint_names) or set(target_names) != set(self.joint_names):
            raise ValueError("ROS robot reference requires the canonical G1 joint set")
        return [self.joint_names.index(name) for name in target_names]


# Both assets publish body joints only, Z-up world free-root pose, WXYZ quaternion.
ROBOT_REFERENCE_CONTRACTS = {
    asset: RobotReferenceContract(asset, RPD_G1_JOINT_NAMES, "pelvis")
    for asset in ("g1_29dof", "g1_29dof_revo2")
}


def robot_reference_contract(asset):
    try:
        return ROBOT_REFERENCE_CONTRACTS[asset]
    except KeyError:
        raise ValueError(f"Unsupported RobotReference asset: {asset}") from None
