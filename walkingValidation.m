% File: walkingValidation.m
% Author: Liam Foulger
% Date Created: 2026-12-01
% Last Updated: 2026-12-13
%
% Short script to validate the IMU correction methods from a short (~5 m)
% walk. See GitHub readme for more information.

%% Set up and load data

clc;clearvars
data_path = "Sample Data"; % Path for data
code_path = "MATLAB Code"; % Path for MATLAB code
addpath(code_path);

% plotting colours
raw_clr = "#e02f46";
corr_clr = "#0E79B2";

allData = readtable(fullfile(data_path,"shortWalk.txt"));
fs = 200;

%% compare raw vs corrected pitch 
sensor = "foot"; % "foot" or "shank": pick which sensor to view

% Get IMU data
switch sensor
    case "foot"
        IMU_ID = "MPU9250";
        name = "Foot";
    case "shank"
        IMU_ID = "MPU6050";
        name = "Shank";
end

data = struct(); % initialize struct for data
trials = ["Xpos","Xneg","Ypos","Yneg",...
    "Zpos","Zneg"]; % list of recordings

for ii = 1:numel(trials)
    trial = trials(ii);
    data_temp = readtable(fullfile(data_path,...
        sprintf("%s_Acc_%s.txt",IMU_ID,trial)));

    % assign to IMU class
    data.(trial) = IMU(data_temp(:,["Ax","Ay","Az","Gx","Gy","Gz"]).Variables,0,data_temp(:,"Time").Variables);
end

% Get accelerometer correction parameters from 2g flips
[S_acc, T_acc, b_acc]...
    = createAccCorrection(data.Xpos,data.Xneg,data.Ypos,...
    data.Yneg,data.Zpos,data.Zneg,"SVD");

% Get gyro bias from one of the poses
[~, ~, b_gyr] = createGyrCorrection(data.Zpos); 

% get raw IMU data and assign to IMU object
imu_raw = allData(:,sensor+["_ax","_ay","_az","_gx","_gy","_gz"]).Variables;
imu_raw = IMU(imu_raw);

% Apply corrections 
imu_corr = correctAcc(imu_raw,S_acc, T_acc, b_acc);
imu_corr = correctGyr(imu_corr,b_gyr);

% remap IMU frame to x-fwd, y-right, z-down
imu_raw = imu_raw.getDataTable.Variables;
imu_corr = imu_corr.getDataTable.Variables;
switch sensor
    case "shank"
        imu_raw = [imu_raw(:,2) imu_raw(:,3) imu_raw(:,1) imu_raw(:,5) imu_raw(:,6) imu_raw(:,4)];
        imu_corr = [imu_corr(:,2) imu_corr(:,3) imu_corr(:,1) imu_corr(:,5) imu_corr(:,6) imu_corr(:,4)];
    case "foot"
        imu_raw = [imu_raw(:,1) -imu_raw(:,2) -imu_raw(:,3) imu_raw(:,4) -imu_raw(:,5) -imu_raw(:,6)];
        imu_corr = [imu_corr(:,1) -imu_corr(:,2) -imu_corr(:,3) imu_corr(:,4) -imu_corr(:,5) -imu_corr(:,6)];
end

% Get mocap data
[R, ~] = clusterOrientation(allData(:,sensor+["1x","1y","1z"]).Variables,...
    allData(:,sensor+["2x","2y","2z"]).Variables,...
    allData(:,sensor+["3x","3y","3z"]).Variables,sensor);

M = [-1 0 0; 0 -1 0; 0 0 1];
still = 1:round(0.3*fs);                           % replace with a verified still window

% rotate mocap to start at level
T   = [1 0 0; 0 0 1; 0 -1 0];                      % lab (Y up) -> N = X, E = Z, D = -Y
Rs  = pagemtimes(pagemtimes(T, R), M.');           % IMU axes -> lab (z down)
d0  = squeeze(mean(Rs(3,:,still),3)).';            % mean "down" in IMU axes
Qm  = levelRot(d0);
RsL = pagemtimes(Rs, Qm.');
pitch_mc = asind(-squeeze(RsL(3,1,:))); 

% rotate IMU data to start horizontal
Qr = levelRot(-mean(imu_raw(still,1:3),1));            % (a) each variant's own gravity
Qc = levelRot(-mean(imu_corr(still,1:3),1));           % (b): Qr = Qc = Qm instead
imuL_raw  = [imu_raw(:,1:3)*Qr.',  imu_raw(:,4:6)*Qr.'];
imuL_corr = [imu_corr(:,1:3)*Qc.', imu_corr(:,4:6)*Qc.'];

% Simple complementary filter to estimate orientation
IMUOri_raw = complementaryFilter(imuL_raw,fs,0.999,"Showplots",false,"gravityError",0.05);
IMUOri_corr = complementaryFilter(imuL_corr,fs,0.999,"Showplots",false,"gravityError",0.05);

% Correct for any lag in the signal
t  = allData.time;
L = quickLag(IMUOri_corr(:,2), pitch_mc, fs);
pM = interp1(t, pitch_mc, t -L, 'pchip', NaN);
start_idx = find(~isnan(pM),1,"first");

% Plot and get RMSE
figure
tiledlayout(2,1,"TileSpacing","compact","Padding","compact")
nexttile
hold on
plot(t,pM,"Color",[0.4 0.4 0.4 0.4],"LineWidth",3,"LineStyle","-")
plot(t,IMUOri_raw(:,2),"LineWidth",2,"Color",raw_clr)
plot(t,IMUOri_corr(:,2),"LineWidth",2,"Color",corr_clr)
legend(["Motion Capture Cluster",...
    sprintf("Raw IMU (rmse = %.2f°)",rmse(pM(start_idx:end),IMUOri_raw(start_idx:end,2))),...
    sprintf("Corrected IMU (rmse = %.2f°)",rmse(pM(start_idx:end),IMUOri_corr(start_idx:end,2)))],"Box","off")
ylabel("Pitch (°)")
xlabel("Time (s)")
xlim([t(1) t(end)])
title("Orientation")

g  = data.Xpos.g;  dt = 1/fs;  

% create lowpass filter and differentation functions 
fc = 10;                                             
[bF,aF] = butter(4, fc/(fs/2));
lp  = @(X) filtfilt(bF, aF, X);
ddt = @(X) gradient(X.', dt).';                       % d/dt along time (rows)
mk  = @(k) allData(:, sensor + [k+"x", k+"y", k+"z"]).Variables/1000;   % marker k, mm -> m

% mocap: centroid -> clean -> low-pass -> d2/dt2 -> add gravity -> IMU axes
P    = (mk("1") + mk("2") + mk("3"))/3;
aLab = ddt(ddt(lp(P)));                               % m/s^2, lab axes (Y up)
fLab = aLab + [0 g 0];                                % specific force = a - g_vec, g_vec = (0,-g,0)
Rl   = pagemtimes(R, M.');                            % IMU axes -> lab (Y up)
fM   = squeeze(pagemtimes(Rl,'transpose', reshape(fLab.',3,1,[]),'none')).';   % N x 3
fM = interp1(t, fM, t -L, 'pchip', NaN);

% apply same low pass filter to IMU acceleration
fI_raw  = vecnorm(lp(imu_raw(:,1:3)),2,2);
fI_corr = vecnorm(lp(imu_corr(:,1:3)),2,2);

nexttile
% figure
hold on
plot(t,vecnorm(fM,2,2),"Color",[0.4 0.4 0.4 0.4],"LineWidth",3,"LineStyle","-")
plot(t,fI_raw,"LineWidth",2,"Color",raw_clr)
plot(t,fI_corr,"LineWidth",2,"Color",corr_clr)
legend(["Motion Capture Cluster",...
    sprintf("Raw IMU (rmse = %.2f m·s^{-2})",rmse(vecnorm(fM(start_idx:end,:),2,2),fI_raw(start_idx:end))),...
    sprintf("Corrected IMU (rmse = %.2f m·s^{-2})",rmse(vecnorm(fM(start_idx:end,:),2,2),fI_corr(start_idx:end)))],"Box","off")
ylabel("Net linear acceleration (m·s^{-2})")
xlabel("Time (s)")
xlim([t(1) t(end)])
title("Net Linear Acceleration")
sgtitle(sprintf("%s (%s)",name,IMU_ID))

%% HELPERS - do not run this section


function [R, origin] = clusterOrientation(p1, p2, p3, sensor)
    % CLUSTERORIENTATION  Orientation of a 3-marker cluster.
    %   p1, p2, p3 : N-by-3 marker positions in the lab frame
    %   sensor
    %   R          : 3-by-3-by-N rotation matrices (cluster -> lab);
    %                columns are the cluster x, y, z axes
    %   origin     : N-by-3 cluster origin (p1)
    
    switch sensor
        case "foot"
            y = p2 - p3;
            y = y ./ vecnorm(y, 2, 2);          % y-axis: marker 3 -> 2 - right
    
            z = cross(y, p1 - p3, 2);
            z = z ./ vecnorm(z, 2, 2);          % z-axis: normal to marker plane (down)
    
            x = cross(y, z, 2);                 % x-axis completes right-handed frame (forward)
    
        case "shank"
            x = p3 - p2;
            x = x ./ vecnorm(x, 2, 2);          % x-axis: marker 2 -> 3 - forward
    
            y = cross(x, p3 - p1, 2);
            y = y ./ vecnorm(y, 2, 2);          % y-axis: normal to marker plane (right)
    
            z = cross(x, y, 2);                 % z-axis completes right-handed frame (down)
    
    end
    R = cat(2, permute(x, [2 3 1]), ...
        permute(y, [2 3 1]), ...
        permute(z, [2 3 1]));    % 3x3xN
    origin = (p1 + p2 + p3) / 3;
end
function L = quickLag(a, b, fs, maxS)
    % Lag of a relative to b in seconds (> 0: a is late). a, b: angle traces in degrees.
    if nargin < 4, maxS = 0.2; end
    da = gradient(a)*fs;  db = gradient(b)*fs;
    da(~isfinite(da)) = 0;  db(~isfinite(db)) = 0;
    [c,lags] = xcorr(da - mean(da), db - mean(db), round(maxS*fs), 'coeff');
    [~,i] = max(c);
    d = 0;
    if i > 1 && i < numel(c)                                  % parabolic peak interpolation
        y1 = c(i-1);  y2 = c(i);  y3 = c(i+1);
        d  = 0.5*(y1 - y3)/(y1 - 2*y2 + y3);
    end
    L = (lags(i) + d)/fs;
end

function Q = levelRot(down_b)
% down_b: "down" direction at rest in body axes. Q: body -> leveled body (Rx(roll)*Ry(pitch) convention)
d  = down_b(:)/norm(down_b);
th = atan2(-d(1), d(3));
ph = atan2(d(2), hypot(d(1), d(3)));
Q  = [1 0 0; 0 cos(ph) -sin(ph); 0 sin(ph) cos(ph)] * ...
    [cos(th) 0 sin(th); 0 1 0; -sin(th) 0 cos(th)];
end

%File: complementaryFilter.m
%Author: Liam Foulger
%Date created: 2020-10-30
%Last updated: 2026-12-11
%
% [IMUOri,R] = complementaryFilter(imu,fs, weight, NamePairArguments)
%
%Complementary filter that combines the accelerometer and gyro data as
%as seen in general formula:
%angle = (weight of gyro data)*(angle+eulerRate*dt) + (1-weight)(accData)
%
%**assumes North/Forward(x)-East/Right(y)-Down(z) Orientation of sensor data**
%
% Inputs:
% - IMU data (m/s^2) (n x 6): XYZ accelerometer (m/s^2) and XYZ gyro
% (deg/s)
% - sensor sampling rate (Hz) 
% - weight of gyroscope data for comp filter (optional; default is 0.995 but can be 0.95 to 1) 
% - NamePairArguments (optional):
%    - 'RemoveOffset': 1 (true) or 0 (false; default). Remove the offset
%    from the gyroscope before angle estimation. Ideally the offset should
%    be removed (or determined to be removed post hoc) via a calibration 
%    procedure before the data collection. 
%    - 'Showplots': 1 (true) or 0 (false; default). True if you want to
%    show the plots of the results
%    - 'FilterCutoff': Cutoff for optional butterworth filter (Hz). Default is 0 (no filter
%    applied).
%    - 'FilterOrder': Order for optional butterworth filter. Default is 4.
%    - 'FilterType':  Filter type for optional butterworth filter. Options
%    are: 'low' (default), 'high','stop', or 'bandpass'
%    - 'gravityError': how much error is allowed in the accelerometer
%    measurement before it is ignored from angle estimation. 
%           0.5 = +/-50% error allowed (default)
%           Based on some casual testing, an error of 0.05-0.1 is ideal for
%           IMUs that have been properly calibrated during faster movements
%           (If the error value is too small, the accelerometer may be
%           completely ignored if not calibrated correctly)
%           Note that if you are decreasing the error value, my intuition
%           suggests that you also decrease the weighting factor (lowest to
%           about 0.98), since otherwise the accelerometer will be ignored
%           more often (due to lower errror value) and have less influence
%           (due to weighting factor)
%    - "returnType": how you would like the data to be returned: as either
%    Euler angles ("Euler") (degrees: (n x 2) in X (roll) and Y (pitch) dimensions
%    (deg)) or rotation matrix ("rotMat") (3x3xn)
% Outputs:
% - IMU tilt in either Euler angles (default; roll/X and pitch/Y) and rotation matrix (R)
%
% Reference:
% - P. Gui, L. Tang, S. Mukhopadhyay, MEMS based IMU for tilting measurement: 
% Comparison of complementary and kalman filter based data fusion, 
% in: 2015 IEEE 10th Conference on Industrial Electronics and Applications (ICIEA), 
% 2015: pp. 2004–2009. https://doi.org/10.1109/ICIEA.2015.7334442.

function [IMUOri,R] = complementaryFilter(imu,fs, weight, NamePairArguments)

    arguments 
        imu (:,6) double
        fs (1,1) double 
        weight (1,1) {mustBeNumeric} = 0.995
        NamePairArguments.RemoveOffset (1,1) {mustBeNumeric} = 0
        NamePairArguments.Showplots (1,1) logical = 0
        NamePairArguments.FilterCutoff (1,:) {mustBeNumeric} = 0
        NamePairArguments.FilterOrder (1,1) {mustBeNumeric} = 4
        NamePairArguments.FilterType (1,1) string = "low"
        NamePairArguments.gravityError (1,1) {mustBeNumeric} = 0.5
    end
    accel = imu(:,1:3);
    gyro = imu(:,4:6);

    %get predicted angle from accelerometer only
    [pitchAccel, rollAccel] = getAccAngle(accel);
    
    %remove gyro offset (if selected) 
    if NamePairArguments.RemoveOffset
        gyro = gyro-mean(gyro,'omitnan');
    end
    
    %set up pitch and roll arrays
    pitch = zeros(length(pitchAccel),1);
    roll = zeros(length(pitchAccel),1);

    % first sample orientation is based on the average orientation of the first 10
    % samples - based on the accelerometer estimate
    pitch(1) = mean(pitchAccel(1:10));
    roll(1) = mean(rollAccel(1:10));

    gError = NamePairArguments.gravityError;    %accepted gravity error 
    % (i.e., how far away from 9.81 can net linear acceleration be for us to still use the accel data) 

    g = 9.80921;  % gravity constant

    % set up rotation matrix
    R = NaN(3,3,length(pitchAccel));

    %step-by-step complimentary filter (starting from 2nd sample)
    for jj = 2:length(pitchAccel)
        % calculate net acceleration (to determine if it is within
        % acceptable range to use accel data)
        netAccel = sqrt(accel(jj,1)^2 + accel(jj,2)^2 +accel(jj,3)^2);

        % calculate rotation matrix of previous orientation - assumes no yaw
        R_x = [1 0 0; 0 cosd(roll(jj-1)) -sind(roll(jj-1)); 0 sind(roll(jj-1)) cosd(roll(jj-1))];
        R_y = [cosd(pitch(jj-1)) 0 sind(pitch(jj-1)); 0 1 0; -sind(pitch(jj-1)) 0 cosd(pitch(jj-1))];
        R(:,:,jj-1) = R_y*R_x;      % body -> NED
        
        [rollRate, pitchRate] = gyroToEulerRates(gyro(jj,:), roll(jj-1), pitch(jj-1));

        if (netAccel > (g - g*gError) && netAccel < (g + g*gError)) && ~isnan(pitchAccel(jj)) && ~sum(isnan(pitch(jj-1,:)))
            %this checks if there is too much acceleration (so you would
            %ignore the accelerometer estimate), and that both accel and
            %gyro measures are not NaNs
            pitch(jj) = (pitch(jj-1) + pitchRate/fs)*weight + pitchAccel(jj)*(1-weight);
            roll(jj) = (roll(jj-1) + rollRate/fs)*weight + rollAccel(jj)*(1-weight);
        elseif ~sum(isnan(pitch(jj-1,:)))
            pitch(jj) = (pitch(jj-1) + pitchRate/fs);
            roll(jj) = (roll(jj-1) + rollRate/fs);
        else
            pitch(jj) = pitch(jj-1);
            roll(jj) = roll(jj-1);
        end
    end

    %Plotting to visualize (if requested)
    if NamePairArguments.Showplots
        %calculate gyro only angle 
        gyro_anglePitch = zeros(length(gyro),1);
        gyro_angleRoll = zeros(length(gyro),1);
        for ii = 1:length(gyro)
            if ii == 1
                %starting at same point as accelerometer to account for initial IMU tilt
                gyro_anglePitch(ii) = mean(pitchAccel(1:10));
                gyro_angleRoll(ii) = mean(rollAccel(1:10));
            elseif ~sum(isnan(pitch(ii-1,:)))
                [rr, pr] = gyroToEulerRates(gyro(ii,:), gyro_angleRoll(ii-1), gyro_anglePitch(ii-1));

                gyro_anglePitch(ii) = gyro_anglePitch(ii-1) + pr/fs;
                gyro_angleRoll(ii) = gyro_angleRoll(ii-1) + rr/fs;
            else
                gyro_anglePitch(ii) = gyro_anglePitch(ii-1);
                gyro_angleRoll(ii) = gyro_angleRoll(ii-1);
            end
        end
        
        t = (1/fs):(1/fs):(ii*(1/fs));  %create time array
        %plotting comparison
        figure
        subplot(2,1,1)
        plot(t,pitchAccel,'c')
        hold on
        plot(t,gyro_anglePitch,'r')
        plot(t,pitch,'k')
        legend('Accelerometer Estimation','Gyroscope Estimation','Complementary Filter')
        legend('boxoff')
        title('Pitch')
        ylabel('Degrees')
        xlabel('Time (s)')
        box off
        subplot(2,1,2)
        plot(t,rollAccel,'c')
        hold on
        plot(t,gyro_angleRoll,'r')
        plot(t,roll,'k')
        title('Roll')
        xlabel('Time (s)')
        box off
    end
    
    %apply filter if selected
    if NamePairArguments.FilterCutoff > 0
        [b,a] = butter(NamePairArguments.FilterOrder, NamePairArguments.FilterCutoff./(fs/2),NamePairArguments.FilterType);
        IMUPitch = filtfilt(b,a,pitch);
        IMURoll = filtfilt(b,a,roll);
    else
        IMUPitch = pitch;
        IMURoll = roll;
    end

    IMUOri = [IMURoll IMUPitch];
    %calculate rotation matrix of final sample 
    R_x = [1 0 0; 0 cosd(roll(jj)) -sind(roll(jj)); 0 sind(roll(jj)) cosd(roll(jj))];
    R_y = [cosd(pitch(jj)) 0 sind(pitch(jj)); 0 1 0; -sind(pitch(jj)) 0 cosd(pitch(jj))];
    R(:,:,jj) = R_y*R_x;
end

function [pitchAccel, rollAccel] = getAccAngle(accel)
    %returns the angle of the gravity vector from the accelerometer data
    %(m/s^2)
    %assumes North(x)-East(y)-Down(z) Orientation of sensor data

    % Gravity-referenced tilt for NED (x fwd, y right, z down), ZYX convention
    % Level and at rest: accel = [0 0 -g]
    % pitch: nose up = +, roll: right side down = +
    pitchAccel = atan2d(accel(:,1), sqrt(accel(:,2).^2 + accel(:,3).^2));
    rollAccel  = atan2d(-accel(:,2), -accel(:,3));
end

function [rollRate, pitchRate] = gyroToEulerRates(gyroRow, roll, pitch)
    % Body angular velocity (deg/s) -> Euler rates (deg/s), NED ZYX convention
    % Roll/pitch in degrees. Singular at pitch = +/-90 deg.
    p = gyroRow(1);  q = gyroRow(2);  r = gyroRow(3);
    rollRate  = p + sind(roll)*tand(pitch)*q + cosd(roll)*tand(pitch)*r;
    pitchRate = cosd(roll)*q - sind(roll)*r;
end


