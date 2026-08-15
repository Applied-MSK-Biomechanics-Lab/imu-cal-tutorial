% File: createGyrCorrection.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-06-21
%
% [S_gyr, T_gyr, b_gyr] = createGyrCorrection(varargin)
%
% Create correction matrices (optional) and bias vector for
% gyroscopes
% Input/Output options:
% [S_gyr, T_gyr, b_gyr] = createGyrCorrection(rest)
%   - where rest is the gyroscope at rest on flat surface
%   - Here, T_gyr and T_gyr will be empty, and only bias term
%  will be calculated
% [S_gyr, T_gyr, b_gyr] = createGyrCorrection(rest,Xpos,Xneg,Ypos,Yneg,Zpos,Zneg,omega)
%   - where Xpos, Xneg, etc... is the data when the gyro is
%   rotated around the stated axis in either the positive or
%   negative directions
%   - omega is the angular velocity that the IMU is rotated at
%   (must be same magnitude for all directions)

function [S_gyr, T_gyr, b_gyr] = createGyrCorrection(varargin)

    if nargin == 1 % if only calculating bias/offset
        rest = varargin{1};
    
        % calculate offset
        b_gyr = mean([rest.gx rest.gy rest.gz]);
    
        % make other matrices empty 
        S_gyr = [];
        T_gyr = [];
    
    elseif nargin == 8 % if calculating correction matrices as well
        % assign variable inputs
        rest = varargin{1};
        Xpos = varargin{2};
        Xneg = varargin{3};
        Ypos = varargin{4};
        Yneg = varargin{5};
        Zpos = varargin{6};
        Zneg = varargin{7};
        omega = varargin{8};
    
        % idealized measurement matrix
        Y = [1 0 0;-1 0 0;0 1 0;0 -1 0;0 0 1;0 0 -1].*omega;
    
        % get means from the data
        X(1,:) = mean([Xpos.gx Xpos.gy Xpos.gz],1);
        X(2,:) = mean([Xneg.gx Xneg.gy Xneg.gz],1);
        X(3,:) = mean([Ypos.gx Ypos.gy Ypos.gz],1);
        X(4,:) = mean([Yneg.gx Yneg.gy Yneg.gz],1);
        X(5,:) = mean([Zpos.gx Zpos.gy Zpos.gz],1);
        X(6,:) = mean([Zneg.gx Zneg.gy Zneg.gz],1);
    
        % calculate offset
        b_gyr = mean([rest.gx rest.gy rest.gz]);
    
        % calculate correction matrices
        [S_gyr,T_gyr] = createCorrectionMatrices(X,Y,omega);
    
    else
        error("Incorrect number of inputs! Please read object/method documentation")
    end

end