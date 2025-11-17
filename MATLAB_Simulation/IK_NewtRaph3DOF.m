function [thetaIK] = IK_NewtRaph3DOF(L, footTraj, origin)

[~, n] = size(footTraj.pathData);
pathData = footTraj.pathData;
L2 = L(2);
L3 = L(3);
thetaIK = zeros(3, n);

%Starting guesses
tAngles = [pi/2; pi/3; pi/2];

%Ensure we sweep through every coordinate in our desired trajectory
for i = 1:n
    %Initialise error array
    err = [1; 1; 1];

    %While we do not have the desired Angles
    %while err ~= [0; 0; 0]
    for j = 1:10
        %Takes FK [x; y; z]
        [currentGuess, ~, ~, ~] = calcLegFK(tAngles, L, origin);
        

        %Error is the difference between the result of our guess and the
         %position we want to reach
        err = pathData(:, i) - currentGuess;

        %Checks to see if the error margin is close enough to consider complete
        if (err(1) <= 1*10^-3) && (err(1) >= -1*10^-3)
            err(1) = 0;
        end
        if (err(2) <= 1*10^-3) && (err(2) >= -1*10^-3)
            err(2) = 0;
        end
        if (err(3) <= 1*10^-3) && (err(3) >= -1*10^-3)
            err(3) = 0;
        end

        %Jacobian Matrix
        jacobian = [-sin(tAngles(1))*(L3*cos(tAngles(2) + tAngles(3)) + L2*cos(tAngles(2))), -cos(tAngles(1))*(L3*sin(tAngles(2) + tAngles(3)) + L2*sin(tAngles(2))), -L3*sin(tAngles(2) + tAngles(3))*cos(tAngles(1)) ; cos(tAngles(1))*(L3*cos(tAngles(2) + tAngles(3)) + L2*cos(tAngles(2))), -sin(tAngles(1))*(L3*sin(tAngles(2) + tAngles(3)) + L2*sin(tAngles(2))), -L3*sin(tAngles(2) + tAngles(3))*sin(tAngles(1)) ; 0, L3*cos(tAngles(2) + tAngles(3)) + L2*cos(tAngles(2)), L3*cos(tAngles(2) + tAngles(3))];

        %Adds our derivative to the current guess to find the next guess
        tAngles = tAngles + inv(jacobian)*err;

        
        % figure(1)
        % hold on;
        % plot(j, err(1), 'b.-', j, err(2), 'r.-', j, err(3), 'g.-');

    end

        %We have found the Angles that achieve out target destination, add
         %them to the Output Array
        thetaIK(:, i) = tAngles;
        
end

end


