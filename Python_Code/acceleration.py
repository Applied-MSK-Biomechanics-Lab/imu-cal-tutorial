"""
File: acceleration.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-12

Accelerometer correction functions.
"""

import numpy as np
from .helpers import create_correction_matrices, correct_sensor, correct_sensor_ls


def create_acc_correction(Xup, Xdown, Yup, Ydown, Zup, Zdown, approach="SVD"):
    """
    Create correction matrices and vector for linear acceleration correction.
    
    Args:
        Xup, Xdown, Yup, Ydown, Zup, Zdown: IMU objects in different orientations
        approach: "SVD" (default) or "LS" (least-squares)
    
    Returns (for SVD approach):
        S_acc: 3x3 sensitivity matrix
        T_acc: 3x3 rotation/misalignment matrix
        b_acc: 1x3 bias vector
    
    Returns (for LS approach):
        M_acc: 3x3 combined correction matrix
        c_acc: 1x3 bias vector
    """
    if approach not in ["SVD", "LS"]:
        raise ValueError("approach must be 'SVD' or 'LS'")
    
    # Set up gravity and idealized orientation matrix
    g = Xup.g
    Y = np.array([
        [1, 0, 0],
        [-1, 0, 0],
        [0, 1, 0],
        [0, -1, 0],
        [0, 0, 1],
        [0, 0, -1]
    ]) * g
    
    # Get means from the data
    X = np.array([
        np.mean([Xup.ax, Xup.ay, Xup.az], axis=1),
        np.mean([Xdown.ax, Xdown.ay, Xdown.az], axis=1),
        np.mean([Yup.ax, Yup.ay, Yup.az], axis=1),
        np.mean([Ydown.ax, Ydown.ay, Ydown.az], axis=1),
        np.mean([Zup.ax, Zup.ay, Zup.az], axis=1),
        np.mean([Zdown.ax, Zdown.ay, Zdown.az], axis=1),
    ])
    
    if approach == "SVD":
        # Calculate bias
        bx = 0.5 * (X[0] + X[1])
        by = 0.5 * (X[2] + X[3])
        bz = 0.5 * (X[4] + X[5])
        
        b_acc = (bx + by + bz) / 3
        
        # Calculate matrices using SVD approach
        S_acc, T_acc = create_correction_matrices(X, Y, g)
        
        print("Raw data:")
        print(X)
        print("\nCorrected data:")
        print(correct_sensor(X, S_acc, T_acc, b_acc))
        
        return S_acc, T_acc, b_acc
    
    else:  # LS approach
        # Add columns of 1 for least squares math
        X_with_ones = np.column_stack([X, np.ones(6)])
        
        # Get the calibration matrix + offsets
        calibMat = np.linalg.inv(X_with_ones.T @ X_with_ones) @ X_with_ones.T @ Y
        
        # Split into M and c
        M_acc = calibMat[:3].T
        c_acc = calibMat[3]
        
        print("Raw data:")
        print(X)
        print("\nCorrected data:")
        print(correct_sensor_ls(X, M_acc, c_acc))
        
        return M_acc, c_acc


def correct_acc(imu, *args):
    """
    Apply accelerometer correction to IMU object.
    
    Args:
        imu: IMU object with data to be corrected
        *args: Correction parameters
               - No args: use values stored in imu object
               - 2 args: M_acc, c_acc (LS approach)
               - 3 args: S_acc, T_acc, b_acc (SVD approach)
    
    Returns:
        imu_corrected: IMU object with corrected acceleration data
    """
    if imu.acc_correction_flag:
        raise RuntimeError("Acceleration data has already been corrected!")
    
    imu_corrected = imu.copy()
    acc = np.column_stack([imu.ax, imu.ay, imu.az])
    
    if len(args) == 0:
        # Use default values stored in object
        if imu.S_acc is not None and imu.T_acc is not None and imu.b_acc is not None:
            acc_corrected = correct_sensor(acc, imu.S_acc, imu.T_acc, imu.b_acc)
        elif imu.M_acc is not None and imu.c_acc is not None:
            acc_corrected = correct_sensor_ls(acc, imu.M_acc, imu.c_acc)
        else:
            raise ValueError("No accelerometer correction info found!")
    elif len(args) == 2:
        # LS approach
        M_acc, c_acc = args
        imu_corrected.M_acc = M_acc
        imu_corrected.c_acc = c_acc
        acc_corrected = correct_sensor_ls(acc, M_acc, c_acc)
    elif len(args) == 3:
        # SVD approach
        S_acc, T_acc, b_acc = args
        imu_corrected.S_acc = S_acc
        imu_corrected.T_acc = T_acc
        imu_corrected.b_acc = b_acc
        acc_corrected = correct_sensor(acc, S_acc, T_acc, b_acc)
    else:
        raise ValueError("Incorrect number of arguments")
    
    imu_corrected.ax = acc_corrected[:, 0]
    imu_corrected.ay = acc_corrected[:, 1]
    imu_corrected.az = acc_corrected[:, 2]
    imu_corrected.acc_correction_flag = True
    
    return imu_corrected
