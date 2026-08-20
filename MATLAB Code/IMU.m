% File: IMU.m
% Author: Liam Foulger
% Date Created: 2026-03-18
% Last Updated: 2026-08-12
%
% Class to define IMU data, to be used in association with IMU correction
% functions

classdef IMU < matlab.mixin.Copyable
    %IMU Inertial Measurement Unit (IMU) data and methods

    properties
        ax (:,1) double % linear acceleration in x-axis (m/s^2 or g)
        ay (:,1) double % linear acceleration in y-axis (m/s^2 or g)
        az (:,1) double % linear acceleration in z-axis (m/s^2 or g)
        gx (:,1) double % angular velocity in x-axis (deg/s OR rad/s)
        gy (:,1) double % angular velocity in y-axis (deg/s OR rad/s)
        gz (:,1) double % angular velocity in z-axis (deg/s OR rad/s)
        mx (:,1) double = []; % magnetic field in x-axis (uT)
        my (:,1) double = []; % magnetic field in y-axis (uT)
        mz (:,1) double = []; % magnetic field in z-axis (uT)
        fs (1,1) double = NaN % sample rate (Hz)
        time (:,1) double = []; % time stamps (seconds)
        g (1,1) double = 9.80921; % acceleration due to gravity (set to 1 if using g for acceleration)
        acc_correction_flag (1,1) logical = false % flag to indicate if linear acceleration correction has occurred
        gyr_correction_flag (1,1) logical = false % flag to indicate if angular velocity correction has occurred
        mag_correction_flag (1,1) logical = false % flag to indicate if magnetic field correction has occurred
        
        S_acc {mustBe3x3OrEmpty(S_acc)} = [] % 3x3 sensitivity matrix for acceleration correction
        T_acc {mustBe3x3OrEmpty(T_acc)} = [] % 3x3 misalignment matrix for acceleration correction
        b_acc {mustBe1x3OrEmpty(b_acc)} = [] % 1x3 bias vector for acceleration correction 
        M_acc {mustBe3x3OrEmpty(M_acc)} = [] % 3x3 combined matrix for acceleration correction from OLS methods
        c_acc {mustBe1x3OrEmpty(c_acc)} = [] % 1x3 bias vector for acceleration correction from OLS method

        S_gyr {mustBe3x3OrEmpty(S_gyr)} = [] % 3x3 sensitivity matrix for angular velocity correction
        T_gyr {mustBe3x3OrEmpty(T_gyr)} = [] % 3x3 misalignment matrix for angular velocity correction
        b_gyr {mustBe1x3OrEmpty(b_gyr)} = [] % 1x3 bias vector for angular velocity correction

        M_mag {mustBe3x3OrEmpty(M_mag)} = [] % 3x3 correction matrix for magnetometer
        b_mag {mustBe1x3OrEmpty(b_mag)} = [] % 1x3 bias vector for magnetometer correction
    end

    methods
        function obj = IMU(data,fs,time)
            %IMU Construct an instance of this class (IMU)
            % imu_object = IMU(data,fs,time)
            % Inputs:
            %   - data: the IMU data, either a n x 6 or n x 9 matrix (where
            %   n is number of samples). The data columns must be arranged
            %   as follows: linear accelerations (x, y, z),
            %   angular velocities (x, y, z), and magnetic fields (if
            %   included; x, y, z)
            %   - fs: sample rate (Hz) - OPTIONAL 1x1 integer. Not
            %   currently needed but will be needed for future
            %   functionalities
            %   - time: time stamps (seconds) for data - OPTIONAL n x 1
            %   array
            arguments 
                data double
                fs (1,1) double = 0
                time (:,1) double = [];
            end
            obj.ax = data(:,1);
            obj.ay = data(:,2);
            obj.az = data(:,3);
            obj.gx = data(:,4);
            obj.gy = data(:,5);
            obj.gz = data(:,6);
            if size(data,2) > 6
                obj.mx = data(:,7);
                obj.my = data(:,8);
                obj.mz = data(:,9);
            end
            obj.fs = fs;
            obj.time = time;
            if ~isempty(time) && (size(time,1) ~= size(data,1))
                error("Time must be a column vector with the same number as samples (rows) as the IMU data")
                
            end

        end
        
        function imutable = getDataTable(obj)
            % Returns the data in table format
                if ~isempty(obj.time)
                    ttable = table(obj.time, 'VariableNames',"Time");
                else
                    ttable = table();
                end

                accgyrtable = table(obj.ax, obj.ay, obj.az, obj.gx, obj.gy, obj.gz, 'VariableNames', {'Ax', 'Ay', 'Az', 'Gx', 'Gy', 'Gz'});
                
                if ~isempty(obj.mx)
                    magtable = table(obj.mx, obj.my, obj.mz, 'VariableNames', {'Mx', 'My', 'Mz'});
                else
                    magtable = table();
                end
                
                imutable = [ttable accgyrtable magtable];
        end
    end
end

%% Helper functions
function mustBe3x3OrEmpty(A)
    if ~isempty(A) && ~isequal(size(A), [3, 3])
        error('Argument must be 3x3 or empty.');
    end
end
function mustBe1x3OrEmpty(A)
    if ~isempty(A) && ~isequal(size(A), [1, 3])
        error('Argument must be 1x3 or empty.');
    end
end