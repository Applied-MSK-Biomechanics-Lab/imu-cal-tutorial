"""
File: imucal/magnetometer.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-20

Magnetometer correction functions.
"""

import numpy as np
from scipy.linalg import sqrtm


def create_mag_correction(mag_rotation):
    """
    Create magnetometer correction matrix and bias vector.
    
    Args:
        mag_rotation: IMU object with data of IMU rotated in every possible orientation
    
    Returns:
        M_mag: Correction matrix
        b_mag: Bias vector
    """
    mag_raw = np.column_stack([mag_rotation.mx, mag_rotation.my, mag_rotation.mz])
    
    # Construct design matrix
    a1 = mag_raw[:, 0]**2
    a2 = mag_raw[:, 1]**2
    a3 = mag_raw[:, 2]**2
    a4 = 2 * mag_raw[:, 1] * mag_raw[:, 2]
    a5 = 2 * mag_raw[:, 0] * mag_raw[:, 2]
    a6 = 2 * mag_raw[:, 1] * mag_raw[:, 0]
    a7 = 2 * mag_raw[:, 0]
    a8 = 2 * mag_raw[:, 1]
    a9 = 2 * mag_raw[:, 2]
    a10 = np.ones(len(mag_raw))
    
    D = np.column_stack([a1, a2, a3, a4, a5, a6, a7, a8, a9, a10])
    
    S = D.T @ D
    
    # Partition terms
    S11 = S[:6, :6]  # quadratic × quadratic
    S12 = S[:6, 6:]  # quadratic × linear
    S22 = S[6:, 6:]  # linear × linear
    
    # Ellipsoid Constraint Matrix
    C1 = np.array([
        [-1, 1, 1, 0, 0, 0],
        [1, -1, 1, 0, 0, 0],
        [1, 1, -1, 0, 0, 0],
        [0, 0, 0, -4, 0, 0],
        [0, 0, 0, 0, -4, 0],
        [0, 0, 0, 0, 0, -4]
    ])
    
    A = np.linalg.inv(C1) @ (S11 - S12 @ np.linalg.inv(S22) @ S12.T)
    
    # Get eigenvectors and eigenvalues
    eigvals, eigvecs = np.linalg.eig(A)
    eigvecs = np.real(eigvecs)
    eigvals = np.real(eigvals)
    
    # Find the largest positive eigenvalue
    idx = np.argmax(eigvals)
    uA = eigvecs[:, idx]
    
    # Check sign
    if np.sum(uA[:3]) < 0:
        uA = -uA
    
    uB = -np.linalg.inv(S22) @ S12.T @ uA
    u = np.concatenate([uA, uB])
    
    # Partition in Q, v, and d
    Q = np.array([
        [u[0], u[5], u[4]],
        [u[5], u[1], u[3]],
        [u[4], u[3], u[2]]
    ])
    
    v = np.array([u[6], u[7], u[8]])
    d = u[9]
    
    # Calculate correction matrix and bias vector
    M_mag = np.real(sqrtm(Q)) / np.sqrt(np.abs(v.T @ np.linalg.inv(Q) @ v - d))
    b_mag = (np.linalg.inv(Q) @ v) * -1
    
    return M_mag, b_mag


def correct_mag(imu, *args):
    """
    Apply magnetometer correction to IMU object.
    
    Args:
        imu: IMU object with data to be corrected
        *args: Correction parameters
               - No args: use values stored in imu object
               - 2 args: M_mag, b_mag
    
    Returns:
        imu_corrected: IMU object with corrected magnetometer data
    """
    if imu.mag_correction_flag:
        raise RuntimeError("Magnetic data has already been corrected!")
    
    imu_corrected = imu.copy()
    
    if len(imu.mx) == 0 or len(imu.my) == 0 or len(imu.mz) == 0:
        raise ValueError("No magnetometer data found in IMU object")
    
    mag = np.column_stack([imu.mx, imu.my, imu.mz])
    
    if len(args) == 0:
        # Use default values stored in object
        if imu.M_mag is None or imu.b_mag is None:
            raise ValueError("No magnetometer correction info found!")
        M_mag = imu.M_mag
        b_mag = imu.b_mag
    elif len(args) == 2:
        M_mag, b_mag = args
        imu_corrected.M_mag = M_mag
        imu_corrected.b_mag = b_mag
    else:
        raise ValueError("Incorrect number of arguments")
    
    mag_corrected = (mag - b_mag) @ M_mag
    
    imu_corrected.mx = mag_corrected[:, 0]
    imu_corrected.my = mag_corrected[:, 1]
    imu_corrected.mz = mag_corrected[:, 2]
    imu_corrected.mag_correction_flag = True
    
    return imu_corrected
