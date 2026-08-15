% File: createCorrectionMatrices.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-08-12
%
% [S,T] = createCorrectionMatrices(X,Y,input)
%
% Helper function to do the SVD approach for calculating
% correction matrices 
%
% Inputs:
% - X: data input matrix
% - Y: idealized data matrix
% - input: magnitude of the input applied to the signals
% Outputs:
% - S: scaling matrix
% - T: misalignment matrix

function [S,T] = createCorrectionMatrices(X,Y,input)
    
    % Scale matrix
    % % old - single axis
    % sx = 2*input/(X(1,1)-X(2,1));
    % sy = 2*input/(X(3,2)-X(4,2));
    % sz = 2*input/(X(5,3)-X(6,3));
    % new - vector norm
    sx = 2*input/sqrt( (X(1,1)-X(2,1))^2 + (X(1,2)-X(2,2))^2 + (X(1,3)-X(2,3))^2); %(X(1,1)-X(2,1));
    sy = 2*input/sqrt( (X(3,1)-X(4,1))^2 + (X(3,2)-X(4,2))^2 + (X(3,3)-X(4,3))^2); %(X(3,2)-X(4,2));
    sz = 2*input/sqrt( (X(5,1)-X(6,1))^2 + (X(5,2)-X(6,2))^2 + (X(5,3)-X(6,3))^2); %(X(5,3)-X(6,3));
    
    S = diag([sx sy sz]);
    
    % Transform matrix
    % Z = (X-b)*S; % bias and scale 2G flip data
    Z = X;
    
    H = Y'*Z; %x-corr matrix
    [U, ~, V] = svd(H); % SVD decomposition
    
    % Enforce proper rotation (det = +1)
    d = det(U * V');               % check for reflection
    D = diag([1, 1, d]);           % correction matrix
    T = U * D * V';                % optimal rotation matrix

end