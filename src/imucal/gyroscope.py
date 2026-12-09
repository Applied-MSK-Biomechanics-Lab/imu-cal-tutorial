"""
File: imucal/gyroscope.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-13

Gyroscope correction functions.
"""

import numpy as np
from .helpers import create_correction_matrices, correct_sensor


def create_gyr_correction(*args):
    """
    Create correction matrices and bias vector for gyroscopes.
    
    Args (Option 1 - bias only):
        rest: IMU object with gyroscope at rest
    
    Args (Option 2 - full correction):
        rest, Xpos, Xneg, Ypos, Yneg, Zpos, Zneg, omega: IMU objects and rotation speed
    
    Returns:
        S_gyr: 3x3 sensitivity matrix (or None if bias-only)
        T_gyr: 3x3 rotation/misalignment matrix (or None if bias-only)
        b_gyr: 1x3 bias vector
    """
    if len(args) == 1:
        # Bias-only correction
        rest = args[0]
        b_gyr = np.mean([rest.gx, rest.gy, rest.gz], axis=1)
        return None, None, b_gyr
    
    elif len(args) == 8:
        # Full correction with rotation matrices
        rest, Xpos, Xneg, Ypos, Yneg, Zpos, Zneg, omega = args
        
        # Idealized measurement matrix
        Y = np.array([
            [1, 0, 0],
            [-1, 0, 0],
            [0, 1, 0],
            [0, -1, 0],
            [0, 0, 1],
            [0, 0, -1]
        ]) * omega
        
        # Get means from the data
        X = np.array([
            np.mean([Xpos.gx, Xpos.gy, Xpos.gz], axis=1),
            np.mean([Xneg.gx, Xneg.gy, Xneg.gz], axis=1),
            np.mean([Ypos.gx, Ypos.gy, Ypos.gz], axis=1),
            np.mean([Yneg.gx, Yneg.gy, Yneg.gz], axis=1),
            np.mean([Zpos.gx, Zpos.gy, Zpos.gz], axis=1),
            np.mean([Zneg.gx, Zneg.gy, Zneg.gz], axis=1),
        ])
        
        # Calculate offset
        b_gyr = np.mean([rest.gx, rest.gy, rest.gz], axis=1)
        
        # Calculate correction matrices
        S_gyr, T_gyr = create_correction_matrices(X, Y, omega)
        
        return S_gyr, T_gyr, b_gyr
    
    else:
        raise ValueError("create_gyr_correction expects either 1 or 8 arguments")


def correct_gyr(imu, *args):
    """
    Apply gyroscope correction to IMU object.
    
    Args:
        imu: IMU object with data to be corrected
        *args: Correction parameters
               - No args: use values stored in imu object
               - 1 arg: b_gyr (bias only)
               - 3 args: S_gyr, T_gyr, b_gyr (full correction)
    
    Returns:
        imu_corrected: IMU object with corrected gyroscope data
    """
    if imu.gyr_correction_flag:
        raise RuntimeError("Gyroscope data has already been corrected!")
    
    imu_corrected = imu.copy()
    gyr = np.column_stack([imu.gx, imu.gy, imu.gz])
    
    if len(args) == 0:
        # Use default values stored in object
        if imu.S_gyr is not None and imu.T_gyr is not None and imu.b_gyr is not None:
            gyr_corrected = correct_sensor(gyr, imu.S_gyr, imu.T_gyr, imu.b_gyr)
        elif imu.b_gyr is not None:
            gyr_corrected = gyr - imu.b_gyr
        else:
            raise ValueError("No gyroscope correction info found!")
    elif len(args) == 1:
        # Bias only
        b_gyr = args[0]
        imu_corrected.b_gyr = b_gyr
        gyr_corrected = gyr - b_gyr
    elif len(args) == 3:
        # Full correction
        S_gyr, T_gyr, b_gyr = args
        imu_corrected.S_gyr = S_gyr
        imu_corrected.T_gyr = T_gyr
        imu_corrected.b_gyr = b_gyr
        gyr_corrected = correct_sensor(gyr, S_gyr, T_gyr, b_gyr)
    else:
        raise ValueError("Incorrect number of arguments")
    
    imu_corrected.gx = gyr_corrected[:, 0]
    imu_corrected.gy = gyr_corrected[:, 1]
    imu_corrected.gz = gyr_corrected[:, 2]
    imu_corrected.gyr_correction_flag = True
    
    return imu_corrected
