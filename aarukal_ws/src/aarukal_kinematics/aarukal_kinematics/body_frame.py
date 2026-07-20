"""Convert between body_link-relative positions and each leg's own local
frame (the frame leg_kinematics.py's forward/inverse_kinematics operate in).

The six mount transforms below must match aarukal_bot.urdf.xacro's
mount_x/mount_y/mount_y_mid/mount_z/mount_pitch and each leg's own yaw.
They change only if that file's body layout changes.
"""
import math

_MOUNT_X = 0.1248
_MOUNT_Y = 0.06164
_MOUNT_Y_MID = 0.1034
_MOUNT_Z = 0.001116
_PITCH = 3 * math.pi / 2

# leg -> (x, y, z, yaw), matching the <xacro:leg .../> instantiations
_MOUNTS = {
    "rf": (_MOUNT_X, -_MOUNT_Y, _MOUNT_Z, math.pi / 4),
    "rm": (0.0, -_MOUNT_Y_MID, _MOUNT_Z, 0.0),
    "rr": (-_MOUNT_X, -_MOUNT_Y, _MOUNT_Z, -math.pi / 4),
    "lf": (_MOUNT_X, _MOUNT_Y, _MOUNT_Z, 3 * math.pi / 4),
    "lm": (0.0, _MOUNT_Y_MID, _MOUNT_Z, math.pi),
    "lr": (-_MOUNT_X, _MOUNT_Y, _MOUNT_Z, 5 * math.pi / 4),
}

LEGS = tuple(_MOUNTS)


def _mount_rotation(yaw):
    """Rotation matrix for rpy = (0, _PITCH, yaw), URDF fixed-axis convention
    R = Rz(yaw) @ Ry(pitch) @ Rx(0)."""
    cp, sp = math.cos(_PITCH), math.sin(_PITCH)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # Ry(pitch) @ Rx(0) simplifies since roll=0:
    #   [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    # then Rz(yaw) @ that:
    return (
        (cy * cp, -sy, cy * sp),
        (sy * cp, cy, sy * sp),
        (-sp, 0.0, cp),
    )


def body_to_leg_local(leg, x, y, z):
    """A point given relative to body_link -> the same point in `leg`'s
    local frame (what leg_kinematics.inverse_kinematics expects)."""
    mx, my, mz, yaw = _MOUNTS[leg]
    r = _mount_rotation(yaw)
    dx, dy, dz = x - mx, y - my, z - mz
    # apply R^T (R is orthonormal, so its transpose is its inverse)
    lx = r[0][0] * dx + r[1][0] * dy + r[2][0] * dz
    ly = r[0][1] * dx + r[1][1] * dy + r[2][1] * dz
    lz = r[0][2] * dx + r[1][2] * dy + r[2][2] * dz
    return lx, ly, lz


def leg_local_to_body(leg, x, y, z):
    """The inverse of body_to_leg_local - a leg-local point -> body_link frame."""
    mx, my, mz, yaw = _MOUNTS[leg]
    r = _mount_rotation(yaw)
    bx = r[0][0] * x + r[0][1] * y + r[0][2] * z + mx
    by = r[1][0] * x + r[1][1] * y + r[1][2] * z + my
    bz = r[2][0] * x + r[2][1] * y + r[2][2] * z + mz
    return bx, by, bz
