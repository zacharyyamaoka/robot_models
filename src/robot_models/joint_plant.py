"""Deprecated: renamed to ``robot_models.joint_model`` (2026-12-10, docs/peps/0008).

``RigidJointPlant`` is ``RigidJointModel`` and ``JointPlant`` is ``JointModel``; the rest is re-exported unchanged.

WHY kept (Zach, 2026-12-10: "a twin copies software, a model approximates physics"): the physics behind a firmware twin
is a model, so robot_models dropped the word "plant"; driver_moteus still imports
``robot_models.joint_plant.RigidJointPlant`` and must keep working until it moves to the new names.
"""

from __future__ import annotations

import warnings

from robot_models.joint_model import JointModel, JointMotion, RigidJoint, RigidJointModel, step_rigid_joint

warnings.warn("robot_models.joint_plant is deprecated: import RigidJointModel / JointModel from robot_models.joint_model",
              DeprecationWarning, stacklevel=2)

RigidJointPlant = RigidJointModel
JointPlant = JointModel

__all__ = ["JointMotion", "JointPlant", "RigidJoint", "RigidJointPlant", "step_rigid_joint"]
