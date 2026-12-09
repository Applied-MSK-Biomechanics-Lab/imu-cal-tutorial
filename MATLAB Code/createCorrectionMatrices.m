% File: createCorrectionMatrices.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-12-03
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
    
    % Transform matrix
    H = Y'*X; %x-corr matrix
    [U, Sig, V] = svd(H); % SVD decomposition
    
    % Enforce proper rotation (det = +1)
    d = det(U * V');               % check for reflection
    D = diag([1, 1, d]);           % correction matrix
    T = U * D * V';                % optimal rotation matrix

    % Scale and shear matrix
    sig = diag(Sig)/(2*input^2);           % singular values of N
    S = V*diag(1./sig)*D*V';           

end