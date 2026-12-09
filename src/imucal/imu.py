"""
File: imucal/imu.py
Author: Liam Foulger (Python conversion)
Date Created: 2026-04-01
Last Updated: 2026-08-12

IMU class definition for storing sensor data and correction parameters.
"""

import numpy as np
import pandas as pd
import copy


class IMU:
    """
    Inertial Measurement Unit (IMU) data and methods.
    
    Stores IMU sensor data (accelerometer, gyroscope, magnetometer) and 
    associated correction matrices.
    
    Attributes:
        ax, ay, az: Linear acceleration in x, y, z axes (m/s^2 or g)
        gx, gy, gz: Angular velocity in x, y, z axes (deg/s or rad/s)
        mx, my, mz: Magnetic field in x, y, z axes (uT)
        fs: Sample rate (Hz)
        time: Time stamps (seconds)
        g: Acceleration due to gravity (default 9.80921)
        acc_correction_flag: Flag indicating if acceleration correction has occurred
        gyr_correction_flag: Flag indicating if gyroscope correction has occurred
        mag_correction_flag: Flag indicating if magnetometer correction has occurred
        
        S_acc, T_acc, b_acc: Accelerometer correction matrices (SVD method)
        M_acc, c_acc: Accelerometer correction matrices (LS method)
        S_gyr, T_gyr, b_gyr: Gyroscope correction matrices
        M_mag, b_mag: Magnetometer correction matrices
    """
    
    def __init__(self, data, fs=0, time=None):
        """
        Construct an IMU object.
        
        Args:
            data: n x 6 or n x 9 array where columns are:
                  [ax, ay, az, gx, gy, gz] or [ax, ay, az, gx, gy, gz, mx, my, mz]
            fs: Sample rate (Hz), optional
            time: Time stamps (seconds), optional n x 1 array
        """
        data = np.asarray(data, dtype=float)
        
        if data.shape[1] < 6:
            raise ValueError("Data must have at least 6 columns (ax, ay, az, gx, gy, gz)")
        
        self.ax = data[:, 0]
        self.ay = data[:, 1]
        self.az = data[:, 2]
        self.gx = data[:, 3]
        self.gy = data[:, 4]
        self.gz = data[:, 5]
        
        if data.shape[1] >= 9:
            self.mx = data[:, 6]
            self.my = data[:, 7]
            self.mz = data[:, 8]
        else:
            self.mx = np.array([])
            self.my = np.array([])
            self.mz = np.array([])
        
        self.fs = fs
        self.time = np.asarray(time, dtype=float) if time is not None else np.array([])
        
        if len(self.time) > 0 and len(self.time) != len(self.ax):
            raise ValueError("Time must have the same number of samples as IMU data")
        
        self.g = 9.80921
        
        # Correction flags
        self.acc_correction_flag = False
        self.gyr_correction_flag = False
        self.mag_correction_flag = False
        
        # Correction matrices and biases
        self.S_acc = None
        self.T_acc = None
        self.b_acc = None
        self.M_acc = None
        self.c_acc = None
        
        self.S_gyr = None
        self.T_gyr = None
        self.b_gyr = None
        
        self.M_mag = None
        self.b_mag = None
    
    def get_data_table(self):
        """
        Returns the data as a pandas DataFrame.
        
        Returns:
            pd.DataFrame with columns: Time, Ax, Ay, Az, Gx, Gy, Gz, [Mx, My, Mz]
        """
        data_dict = {
            'Ax': self.ax,
            'Ay': self.ay,
            'Az': self.az,
            'Gx': self.gx,
            'Gy': self.gy,
            'Gz': self.gz,
        }
        
        if len(self.time) > 0:
            data_dict['Time'] = self.time
        
        if len(self.mx) > 0:
            data_dict['Mx'] = self.mx
            data_dict['My'] = self.my
            data_dict['Mz'] = self.mz
        
        df = pd.DataFrame(data_dict)
        
        # Reorder columns to put Time first
        if 'Time' in df.columns:
            cols = ['Time'] + [c for c in df.columns if c != 'Time']
            df = df[cols]
        
        return df
    
    def copy(self):
        """Return a deep copy of this IMU object."""
        return copy.deepcopy(self)
