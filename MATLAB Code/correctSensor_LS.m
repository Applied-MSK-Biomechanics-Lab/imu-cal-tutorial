% File: correctSensor_LS.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-08-12
%
% data_corr = correctSensor_LS(data,M,c)
%
% Helper function to apply correction matrix (M) and bias
% vector (c) to n x 3 data - LEAST SQUARES APPROACH

function data_corr = correctSensor_LS(data,M,c)
    
    data_corr = data*M' + c;  
end