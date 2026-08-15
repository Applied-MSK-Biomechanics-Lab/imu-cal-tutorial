% File: correctMag.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-06-21
%
% imu_corrected = correctMag(imu,varargin)
%
% Apply magnetometer correction to the IMU object data
%
% Inputs:
% - imu: IMU object with data to be correction
% - variable arguments: correction parameters
%   - Option 1: Use whatever values are stored in the IMU data object
%   - Option 2: A_mag, b_mag (correct bias, misalignment, & hard/soft iron)
% Output:
% - imu_corrected: IMU object with magnetometer data corrected

function imu_corrected = correctMag(imu,varargin)
    
    % check that mag correction hasn't already occurred
    if imu.mag_correction_flag
        error("Magnetic data has already been corrected!")
    end
    
    mag = [imu.mx imu.my imu.mz]; % Assign mag to n x 3 array
    
    % figure out which values to use
    if nargin == 1
        if isempty(imu.A_mag) || isempty(imu.b_mag)
            error("Missing mag correction info! Please input values.")
        end
    elseif nargin == 3
    
        imu.A_mag = varargin{1};
        imu.b_mag = varargin{2};
    
        % check existence & similarity of other correction values
        overwrite = [0 0];
    
        if ~any([isempty(imu.A_mag) isequal(imu.A_mag,varargin{1})])
            overwrite(1) = 1;
        end
        if ~any([isempty(imu.b_mag) isequal(imu.b_mag,varargin{2})])
            overwrite(2) = 1;
        end
    
        if sum(overwrite)
            vals = ["A_mag","b_mag"];
            warning("Overwritting following values stored in object:")
            fprintf("%s\n",vals(find(overwrite))); %#ok<FNDSB>
        end
    else
        error("Incorrect number of inputs! Please read object/method documentation")
    
    end
    
    % apply correction
    mag_corrected = (mag-imu.b_mag)*imu.A_mag;
    
    imu_corrected = copy(imu);
    % reassign
    imu_corrected.mx = mag_corrected(:,1);
    imu_corrected.my = mag_corrected(:,2);
    imu_corrected.mz = mag_corrected(:,3);
    
    imu_corrected.mag_correction_flag = true;

end