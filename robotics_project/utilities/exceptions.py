"""Project-specific exception hierarchy.

Purpose
-------
Give callers precise, catchable error types instead of bare ``RuntimeError`` /
``ValueError``. Used for graceful degradation in the control loops (e.g. a tracking
loss should not crash the simulation but should be logged and handled).
"""

from __future__ import annotations


class RoboticsError(Exception):
    """Base class for all project errors."""


class SimConnectionError(RoboticsError):
    """Raised when the ZMQ Remote API connection to CoppeliaSim fails."""


class SceneBuildError(RoboticsError):
    """Raised when the scene cannot be constructed (missing model, bad handle)."""


class IKError(RoboticsError):
    """Raised when inverse kinematics fails to converge or the target is unreachable."""


class SingularityError(IKError):
    """Raised when the Jacobian is (numerically) singular and cannot be handled."""


class JointLimitError(RoboticsError):
    """Raised when a commanded configuration violates joint limits."""


class DetectionError(RoboticsError):
    """Raised when the vision pipeline cannot detect the object in a frame."""


class TrackingLostError(RoboticsError):
    """Raised when Robot B loses the object for longer than the allowed grace period."""
