function [tAngles] = calcIK_Geometric(L, pathData)

% [~, n] = size(footTraj.pathData);
% pathData = footTraj.pathData;
[~, n] = size(pathData);

% Extract link parameters.
L0 = L(1); % Vertical offset
L1 = L(2); % Femur length
L2 = L(3); % Tibia length

% Pre-allocate the output matrix.
tAngles = zeros(3, n);

for i = 1:n
    % Extract target foot coordinates.
    x = pathData(1, i);
    y = pathData(2, i);
    z = pathData(3, i);
    
    % Calculate theta1: rotation about the vertical axis.
    theta1 = atan2(y, x);
    
    % Compute horizontal distance.
    r = sqrt(x^2 + y^2);
    
    % Compute vertical distance relative to the hip.
    z_rel = z - L0;
    
    % Distance from hip joint to the foot.
    D = sqrt(r^2 + z_rel^2);
    
    %Check if the target is reachable.
    if D > (L1 + L2) || D < abs(L1 - L2)
        warning('Target unreachable for point %d. Setting default angles.', i);
        tAngles(:, i) = [theta1; 0; 0];
        continue;
    end
    
    % Compute angle in the leg's plane.
    phi = atan2(z_rel, r);

    % Compute beta using the law of cosines.
    cos_beta = (L1^2 + D^2 - L2^2) / (2 * L1 * D);
    % Clamp cos_beta to the range [-1, 1] to avoid domain errors.
    cos_beta = max(min(cos_beta, 1), -1);
    beta = acos(cos_beta);

    % Calculate theta2.
    theta2 = phi + beta;

    % Compute gamma using the law of cosines.
    cos_gamma = (L1^2 + L2^2 - D^2) / (2 * L1 * L2);
    cos_gamma = max(min(cos_gamma, 1), -1);
    gamma = acos(cos_gamma);

    % Calculate theta3.
    theta3 = pi + gamma;
    
    % Store the joint angles.
    tAngles(:, i) = [theta1; theta2; theta3];
end

end
