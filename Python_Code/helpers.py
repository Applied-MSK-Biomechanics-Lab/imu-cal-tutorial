"""
File: helpers.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-12

Helper functions for sensor data correction.
"""

import numpy as np


def create_correction_matrices(X, Y, input_magnitude):
    """
    Helper function to calculate correction matrices using SVD approach.
    
    Args:
        X: Data input matrix (6 x 3)
        Y: Idealized data matrix (6 x 3)
        input_magnitude: Magnitude of the input applied to the signals
    
    Returns:
        S: 3x3 scaling matrix
        T: 3x3 misalignment/rotation matrix
    """
    # Calculate scaling matrix using vector norm
    sx = 2 * input_magnitude / np.sqrt((X[0, 0] - X[1, 0])**2 + 
                                        (X[0, 1] - X[1, 1])**2 + 
                                        (X[0, 2] - X[1, 2])**2)
    sy = 2 * input_magnitude / np.sqrt((X[2, 0] - X[3, 0])**2 + 
                                        (X[2, 1] - X[3, 1])**2 + 
                                        (X[2, 2] - X[3, 2])**2)
    sz = 2 * input_magnitude / np.sqrt((X[4, 0] - X[5, 0])**2 + 
                                        (X[4, 1] - X[5, 1])**2 + 
                                        (X[4, 2] - X[5, 2])**2)
    
    S = np.diag([sx, sy, sz])
    
    # Calculate rotation/transform matrix using SVD
    H = Y.T @ X
    U, _, Vt = np.linalg.svd(H)
    V = Vt.T
    
    # Enforce proper rotation (det = +1)
    d = np.linalg.det(U @ V.T)
    D = np.diag([1, 1, d])
    T = U @ D @ V.T
    
    return S, T


def correct_sensor(data, S, T, b):
    """
    Apply correction using SVD approach (scaling and rotation).
    
    Args:
        data: n x 3 array of sensor data
        S: 3x3 sensitivity/scaling matrix
        T: 3x3 rotation/misalignment matrix
        b: 1x3 bias vector
    
    Returns:
        data_corr: n x 3 array of corrected data
    """
    data = np.asarray(data, dtype=float)
    data_corr = (data - b) @ S @ T.T
    return data_corr


def correct_sensor_ls(data, M, c):
    """
    Apply correction using least-squares approach.
    
    Args:
        data: n x 3 array of sensor data
        M: 3x3 combined correction matrix
        c: 1x3 bias vector
    
    Returns:
        data_corr: n x 3 array of corrected data
    """
    data = np.asarray(data, dtype=float)
    data_corr = data @ M.T + c
    return data_corr
