function [moveToStart, pathData] = GenerateFootTrajSemi(dTraj)

%Cordinates, 3xN matrix [x; y; z]
pathData = zeros(3, dTraj.sampleCnt);
P = 1; %This will be used to append each new coordinate into the correct place in the pathData array
N = dTraj.sampleCnt/2;
theta = dTraj.theta;
size = dTraj.stepSize;

%Bezier Curve 1
t = linspace(0, 1, N);
for i = 1:N
    x = (1-t(i))*((1-t(i))*(-size) + (0)*t(i)) + t(i)*((1-t(i))*(0) + (size)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(0) + (size)*t(i)) + t(i)*((1-t(i))*(size) + (0)*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + x*cos(theta);
    pathData(2, P) = dTraj.footPos(2) + x*sin(theta);
    pathData(3, P) = dTraj.footPos(3) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'b.');
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 2
t = linspace(0, 1, N);
for i = 1:N
    x = (1-t(i))*((1-t(i))*(size) + (0)*t(i)) + t(i)*((1-t(i))*(0) + (-size)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(0) + (-size/3)*t(i)) + t(i)*((1-t(i))*(-size/3) + (0)*t(i)); %Calculates the z-component of the Curve
    
    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + x*cos(theta);
    pathData(2, P) = dTraj.footPos(2) + x*sin(theta);
    pathData(3, P) = dTraj.footPos(3) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'g.');
    P = P+1; %Increment to next position in the pathData array
end

t = linspace(0, 1, size);
moveToStart = zeros(3, size);
for i = 1:size
      %Calculate next point on the path
      a = -t(i)*((dTraj.footPos(1) - pathData(1, 1)));
      b = -t(i)*((dTraj.footPos(2) - pathData(2, 1)));
      c = -t(i)*(dTraj.footPos(3) - pathData(3, 1));


      moveToStart(1, i) = dTraj.footPos(1) + a;
      moveToStart(2, i) = dTraj.footPos(2) + b;
      moveToStart(3, i) = dTraj.footPos(3) + c;


end

end