% File: correctAcc.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-06-21
%
% imu_corrected = correctAcc(imu,varargin)
%
% Apply accelerometer correction to the IMU object data
%
% Inputs:
% - imu: IMU object with data to be correction
% - variable arguments: correction parameters
%   - Option 1: Use whatever values are stored in the IMU data object
%   - Option 2: S_acc, T_acc, b_acc (from SVD approach)
%   - Option 3: M_acc & b_acc (from least squares approach)
% Output:
% - imu_corrected: IMU object with accelerometer data corrected

function imu_corrected = correctAcc(imu,varargin)
    
    % check that correction hasn't happened already
    if imu.acc_correction_flag
        error("Acceleration data has already been corrected!")
    end
    
    acc = [imu.ax imu.ay imu.az]; % Assign acceleration to n x 3 array
    
    if nargin == 1 % use default vals stored in object
        % check which correction method to use
    
        % default = S,T, and b
        if ~isempty(imu.S_acc) && ~isempty(imu.T_acc) && ~isempty(imu.b_acc)
            acc_corrected = correctSensor(acc,imu.S_acc,imu.T_acc,imu.b_acc);
        elseif ~isempty(imu.M_acc) && ~isempty(imu.b_acc)
            acc_corrected = correctSensor_LS(acc,imu.M_acc,imu.b_acc);
        else
            error("No accelerometer correction info found! Please input values.")
        end
    elseif nargin == 3 % use inputted M and b vals
        imu.M_acc = varargin{1};
        imu.b_acc = varargin{2};
    
        % check existence & similarity of other correction values
        overwrite = [0 0];
    
        if ~any([isempty(imu.M_acc) isequal(imu.M_acc,varargin{1})])
            overwrite(1) = 1;
        end
    
        if ~any([isempty(imu.b_acc) isequal(imu.b_acc,varargin{2})])
            overwrite(2) = 1;
        end
    
        if sum(overwrite)
            vals = ["M_acc" "b_acc"];
            warning("Overwritting following values stored in object:")
            fprintf("%s\n",vals(find(overwrite))); %#ok<FNDSB>
        end
    
        acc_corrected = correctSensor_LS(acc,imu.M_acc,imu.b_acc);
    
    elseif nargin == 4 % use inputted S,T, and b vals
    
        imu.S_acc = varargin{1};
        imu.T_acc = varargin{2};
        imu.b_acc = varargin{3};
    
        % check existence & similarity of other correction values
        overwrite = [0 0 0];
    
        if ~any([isempty(imu.S_acc) isequal(imu.S_acc,varargin{1})])
            overwrite(1) = 1;
        end
        if ~any([isempty(imu.T_acc) isequal(imu.T_acc,varargin{2})])
            overwrite(2) = 1;
        end
        if ~any([isempty(imu.b_acc) isequal(imu.b_acc,varargin{3})])
            overwrite(3) = 1;
        end
    
        if sum(overwrite)
            vals = ["S_acc" "T_acc" "b_acc"];
            warning("Overwritting following values stored in object:")
            fprintf("%s\n",vals(find(overwrite))); %#ok<FNDSB>
        end
    
        acc_corrected = correctSensor(acc,imu.S_acc,imu.T_acc,imu.b_acc);
    else
        error("Incorrect number of inputs! Please read object/method documentation")
    
    end
    
    imu_corrected = copy(imu);

    % reassign
    imu_corrected.ax = acc_corrected(:,1);
    imu_corrected.ay = acc_corrected(:,2);
    imu_corrected.az = acc_corrected(:,3);
    
    imu_corrected.acc_correction_flag = true; % switch flag

    
end