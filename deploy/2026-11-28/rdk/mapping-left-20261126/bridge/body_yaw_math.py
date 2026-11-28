"""Rigid-body angular velocity does not depend on the observation origin."""
import math


def validate_rotation(r):
    if len(r) != 9 or not all(math.isfinite(x) for x in r):
        raise ValueError('rotation requires nine finite values')
    for i in range(3):
        for j in range(3):
            dot = sum(r[3*i+k]*r[3*j+k] for k in range(3))
            if abs(dot - (1 if i == j else 0)) > 1e-6:
                raise ValueError('rotation must be orthonormal')
    det = r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6])
    if abs(det-1) > 1e-6:
        raise ValueError('rotation must be right handed')


def project_yaw(gyro, covariance, rotation, unknown_variance):
    validate_rotation(rotation)
    if len(gyro) != 3 or len(covariance) != 9 or not all(math.isfinite(x) for x in [*gyro, *covariance]):
        raise ValueError('nonfinite or malformed gyro measurement')
    if covariance[0] < 0:
        raise ValueError('angular velocity unavailable')
    if not math.isfinite(unknown_variance) or unknown_variance <= 0:
        raise ValueError('unknown-axis variance must be explicit and positive')
    zrow = rotation[6:9]
    z = sum(a*b for a,b in zip(zrow,gyro))
    variance = sum(zrow[i]*covariance[3*i+j]*zrow[j] for i in range(3) for j in range(3))
    if variance <= 1e-9:
        raise ValueError('missing or implausibly confident yaw covariance')
    return z, [unknown_variance,0.,0.,0.,unknown_variance,0.,0.,0.,variance]
