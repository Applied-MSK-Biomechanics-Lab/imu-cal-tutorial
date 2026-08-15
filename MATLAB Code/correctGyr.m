% File: correctGyr.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-06-21
%
% imu_corrected = correctGyr(imu,varargin)
%
% Apply gyroscope correction to the IMU object data
%
% Inputs:
% - imu: IMU object with data to be correction
% - variable arguments: correction parameters
%   - Option 1: Use whatever values are stored in the IMU data object
%   - Option 2: S_gyr, T_gyr, b_gyr (correct bias, misalignment, & scaling)
%   - Option 3: b_gyr (just bias correction)
% Output:
% - imu_corrected: IMU object with gyroscope data corrected

function imu_corrected = correctGyr(imu,varargin)

    
    % check that correction hasn't already occurred
    if imu.gyr_correction_flag
        error("Gyroscope data has already been corrected!")
    end

    gyr = [imu.gx imu.gy imu.gz];

    if nargin == 1 % use default vals stored in object
        % check which correction method to use

        % default = S,T, and b
        if ~isempty(imu.S_gyr) && ~isempty(imu.T_gyr) && ~isempty(imu.b_gyr)
            gyr_corrected = imu.correctSensor(gyr,imu.S_gyr,imu.T_gyr,imu.b_gyr);
        elseif ~isempty(imu.b_gyr)
            gyr_corrected = gyr - imu.b_gyr;
        else
            error("No accelerometer correction info found! Please input values.")
        end
    elseif nargin == 2
        imu.b_gyr = varargin{1};
        gyr_corrected = gyr - imu.b_gyr;

        % check existence & similarity of other correction values
        overwrite = 0;

        if ~any([isempty(imu.b_gyr) isequal(imu.b_gyr,varargin{1})])
            overwrite(1) = 1;
        end

        if sum(overwrite)
            vals = "b_gyr";
            warning("Overwritting following values stored in object:")
            fprintf("%s\n",vals(find(overwrite))); %#ok<FNDSB>
        end

    elseif nargin == 4
        imu.S_gyr = varargin{1};
        imu.T_gyr = varargin{2};
        imu.b_gyr = varargin{3};

        gyr_corrected = correctSensor(gyr,imu.S_gyr,imu.T_gyr,imu.b_gyr); 

        % check existence & similarity of other correction values
        overwrite = [0 0 0];

        if ~any([isempty(imu.S_gyr) isequal(imu.S_gyr,varargin{1})])
            overwrite(1) = 1;
        end
        if ~any([isempty(imu.T_gyr) isequal(imu.T_gyr,varargin{2})])
            overwrite(2) = 1;
        end
        if ~any([isempty(imu.b_gyr) isequal(imu.b_gyr,varargin{3})])
            overwrite(3) = 1;
        end

        if sum(overwrite)
            vals = ["S_gyr","T_gyr","b_gyr"];
            warning("Overwritting following values stored in object:")
            fprintf("%s\n",vals(find(overwrite))); %#ok<FNDSB>
        end
    else
        error("Incorrect number of inputs! Please read object/method documentation")
    end

    imu_corrected = copy(imu);

    % reassign
    imu_corrected.gx = gyr_corrected(:,1);
    imu_corrected.gy = gyr_corrected(:,2);
    imu_corrected.gz = gyr_corrected(:,3);

    imu_corrected.gyr_correction_flag = true; % switch flag

end
    
    