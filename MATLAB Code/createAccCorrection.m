% File: createAccCorrection.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-08-12
%
% varargout = createAccCorrection(Xup,Xdown,Yup,Ydown,Zup,Zdown,approach)
%
% Create correction matrices and vector for linear acceleration
% correction (SVD approach)
%
% [S_acc, T_acc, b_acc] = createAccCorrection(Xup,Xdown,Yup,Ydown,Zup,Zdown,"SVD")
% or
% [M_acc, c_acc] = createAccCorrection_LS(Xup,Xdown,Yup,Ydown,Zup,Zdown,"LS")
%
% The inputs are IMU objects:
% - Xup: IMU oriented so that the X-axis is pointing up
% - Xdown: X-axis pointing down
% - Yup: Y-axis pointing up
% - Ydown: Y-axis pointing down
% - Zup: Z-axis pointing up
% - Zdown: Z-axis pointing down
% - correction approach: "SVD" (default) or "LS"
% (least-squares)
% Outputs for "SVD" approach:
% - S_acc : 3x3 sensitivity matrix
% - T_acc : 3x3 SVD-based rotation/transform matrix aligning measured
%           vectors to ideal gravity directions
% - b_acc : 1x3 accelerometer bias
% Outputs for "LS" approach:
% - M_acc : 3x3 combined correction matrix
% - c_acc : 1x3 accelerometer bias

function varargout = createAccCorrection(Xup,Xdown,Yup,Ydown,Zup,Zdown,approach)
    arguments
        Xup IMU
        Xdown IMU
        Yup IMU
        Ydown IMU
        Zup IMU
        Zdown IMU
        approach (1,1) string {mustBeMember(approach,["SVD","LS"])} = "SVD"
    end 
    
    % set up gravity and idealized orientation matrix
    % g = 9.80665002864;
    Y = [1 0 0;-1 0 0;0 1 0;0 -1 0;0 0 1;0 0 -1].*Xup.g;
    
    % get means from the data
    X(1,:) = mean([Xup.ax Xup.ay Xup.az],1);
    X(2,:) = mean([Xdown.ax Xdown.ay Xdown.az],1);
    X(3,:) = mean([Yup.ax Yup.ay Yup.az],1);
    X(4,:) = mean([Ydown.ax Ydown.ay Ydown.az],1);
    X(5,:) = mean([Zup.ax Zup.ay Zup.az],1);
    X(6,:) = mean([Zdown.ax Zdown.ay Zdown.az],1);
    
    switch approach
        case "SVD"
            % get accel bias
            bx = 0.5 * (X(1,:)+X(2,:));
            by = 0.5 * (X(3,:)+X(4,:));
            bz = 0.5 * (X(5,:)+X(6,:));
    
            b_acc = (bx+by+bz)./3; 
    
            % call function to calculate matrices using SVD approach
            [S_acc,T_acc] = createCorrectionMatrices(X,Y,Xup.g);
    
            % Show that the correction worked
            disp("Raw data:")
            disp(X)
            disp("Corrected data:")
            disp(correctSensor(X,S_acc,T_acc,b_acc))
    
            % assign to output
            varargout{1} = S_acc;
            varargout{2} = T_acc;
            varargout{3} = b_acc;
        case "LS"
            % add columns of 1 for least squares math
            X = [X ones([6 1])];
    
            % get the calibration matrix + offsets
            calibMat = ((X'*X)^(-1)*(X'))*Y;
    
            % split into M and b
            M_acc = calibMat(1:3,:)'; % transposed here as calibMat = [M^T ; c^t]
            c_acc = calibMat(4,:);
    
            % Show that the correction worked
            disp("Raw data:")
            disp(X(:,1:3))
            disp("Corrected data:")
            disp(correctSensor_LS(X(:,1:3),M_acc,c_acc))
    
            % assign to output
            varargout{1} = M_acc;
            varargout{2} = c_acc;
    end
end