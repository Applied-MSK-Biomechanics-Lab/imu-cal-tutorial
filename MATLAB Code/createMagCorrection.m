% File: createMagCorrection.m
% Author: Liam Foulger
% Date Created: 2026-04-01
% Last Updated: 2026-08-20
%
% [M_mag, b_mag]= createMagCorrection(mag_rotation)
%
% Create magnetometer correction matrix and vector
%
% Input:
% - mag_rotation: IMU object with data of the IMU being rotated in 
% every direction. More readings = better.
% Output:
% - Magnetometer correction parameters: M_mag, b_mag

function [M_mag, b_mag]= createMagCorrection(mag_rotation)
    arguments
        mag_rotation IMU
    end

    mag_raw = [mag_rotation.mx mag_rotation.my mag_rotation.mz];

    % construct design matrix (D)
    % each row  encodes one measurement as the terms of a general quadratic surface equation:
    % ax2+by2+cz2+2dyz+2exz+2fxy+g2x+h2y+i2z+j=0
    a1 = mag_raw(:,1).^2;
    a2 = mag_raw(:,2).^2;
    a3 = mag_raw(:,3).^2;
    a4 = 2.*mag_raw(:,2).*mag_raw(:,3); 
    a5 = 2.*mag_raw(:,1).*mag_raw(:,3);
    a6 = 2.*mag_raw(:,2).*mag_raw(:,1);       
    a7 = 2.*mag_raw(:,1);
    a8 = 2.*mag_raw(:,2);
    a9 = 2.*mag_raw(:,3);
    
    a10 = ones([length(mag_raw(:,1)) 1]);
    
    D = [a1 a2 a3 a4 a5 a6 a7 a8 a9 a10];
    
    S = D'*D; % least-squares normal equation matrix. - check is DDt here instead
    
    % Partition terms
    S11 = S(1:6,   1:6  );   % quadratic × quadratic
    S12 = S(1:6,   7:end);   % quadratic × linear
    S22 = S(7:end, 7:end);   % linear × linear
    % S21 = S(7:end, 1:6  );   % linear × quadratic - unused since S12 = S21'
    
    % Ellipsoid Constraint Matrix: constrains the matrix to fit to an ellipsoid
    C1 = [-1 1 1 0 0 0;...
         1 -1 1 0 0 0;...
         1 1 -1 0 0 0;...
         0 0 0 -4 0 0;...
         0 0 0 0 -4 0;...
         0 0 0 0 0 -4];
    
    A = (C1^-1)*(S11-S12*S22^-1*S12');
    
    % get eigenvectors and eigenvalues
    [tmp_eigvec,tmp_eigval] = eig(A);
    tmp_eigvec = real(tmp_eigvec);
    tmp_eigval = diag(real(tmp_eigval));
    
    % find the only (or largest) positive eigenvalue, and the associated eigenvector
    [~, idx] = max(tmp_eigval);
    uA = tmp_eigvec(:,idx);

    % If their sum is negative, the eigenvector has the wrong sign.
    if sum(uA(1:3)) < 0
        uA = -uA;
    end
    
    uB = (-1.*S22^-1*S12')*uA;
    
    u = [uA; uB];
    
    % partition in Q, v, and d
    Q = [u(1) u(6) u(5);...
        u(6) u(2) u(4);...
        u(5) u(4) u(3)];
    
    v = [u(7); u(8); u(9)];
    
    d = u(10);
             
    % calculate correction matrix and bias vector
    M_mag = real(sqrtm(Q))*(1/(sqrt(abs((v'*(Q^-1*v)) - d))));
    b_mag = (Q^-1*v)'*-1;

    % show correction
    figure
    hold on
    [X,Y,Z] = sphere(100);
    surf(X,Y,Z, 'FaceAlpha', 0.35, 'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'none')
    plot3(mag_raw(:,1),mag_raw(:,2),mag_raw(:,3),"LineWidth",1,"Color","#e02f46")
    mag_corrected = (mag_raw-b_mag)*M_mag;
    plot3(mag_corrected(:,1),mag_corrected(:,2),mag_corrected(:,3),"LineWidth",1,"Color","#0E79B2")
    xlabel("m_{x}");ylabel("m_{y}");zlabel("m_{z}")
    view(45,20)
    legend(["","Raw Data","Corrected Data"],"Box","off")
   
end