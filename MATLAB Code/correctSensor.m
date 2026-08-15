% File: correctSensor.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-06-21
%
% data_corr = correctSensor(data,S,T,b)
%
% Helper function to apply correction matrices (S and T) and
% bias vector (b) to n x 3 data

function data_corr = correctSensor(data,S,T,b)  
    % data_corr = (T*S'*(data-b)')';
    data_corr = (data-b)*S*T'; % same thing but with less transposes 
end