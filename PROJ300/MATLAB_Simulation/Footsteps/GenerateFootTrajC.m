function [pathData] = GenerateFootTrajC(dTraj)

%Information
r = dTraj.radius;
N = dTraj.sampleCnt;
theta = linspace(0, 2*pi, N) + pi/2;

%Cordinates, 3xN matrix [x; y; z]
pathData = zeros(3, N);

%Loop through every step and add the relevant differences to the origin,
   %resulting in a circle
for i = 1:N
    
    %Difference to add on
    xDiff = r * sin(theta(i));
    yDiff = r * cos(theta(i));
    zDiff = r * cos(theta(i));

    %Compile the Data
    pathData(1, i) = dTraj.footPos(1) + xDiff;
    pathData(2, i) = dTraj.footPos(2) + yDiff;
    pathData(3, i) = dTraj.footPos(3) + zDiff;

end

end