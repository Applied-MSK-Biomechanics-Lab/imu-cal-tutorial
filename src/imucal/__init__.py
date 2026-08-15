"""
File: __init__.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-12

IMU Correction Package - imports and re-exports all correction functions.
"""

from .imu import IMU
from .helpers import create_correction_matrices, correct_sensor, correct_sensor_ls
from .acceleration import create_acc_correction, correct_acc
from .gyroscope import create_gyr_correction, correct_gyr
from .magnetometer import create_mag_correction, correct_mag

__all__ = [
    'IMU',
    'create_correction_matrices',
    'correct_sensor',
    'correct_sensor_ls',
    'create_acc_correction',
    'correct_acc',
    'create_gyr_correction',
    'correct_gyr',
    'create_mag_correction',
    'correct_mag',
]

__version__ = '1.0.0'
__author__ = 'Liam Foulger'
