function [pathData] = GenerateFootTraj(dTraj)


%Cordinates, 3xN matrix [x; y; z]
pathData = zeros(3, dTraj.sampleCnt);
P = 1; %This will be used to append each new coordinate into the correct place in the pathData array


%Line 1
N = 70;
x = linspace(1.5, 31.5, N);
for i = 1:N
    z = ((2-19.14286)/30) * x(i) + 20;

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) + x(i);
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% view(30,30);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'r.');
    
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 1
N = 40;
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*31.5 + 35*t(i)) + t(i)*((1-t(i))*35 + 31.5*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*2 + 0*t(i)) + t(i)*((1-t(i))*0 + (-1.05426)*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) +  x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'b.');
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 2
N = 70;
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*(31.5) + (16)*t(i)) + t(i)*((1-t(i))*(16) + (-12.6)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(-1.05426) + (-7)*t(i)) + t(i)*((1-t(i))*(-7) + (-0.44296)*t(i)); %Calculates the z-component of the Curve
    
    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) +  x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'g.');
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 3
N = 40;
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*(-12.6) + (-14)*t(i)) + t(i)*((1-t(i))*(-14) + (-12.6)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(-0.44296) + (0)*t(i)) + t(i)*((1-t(i))*(0) + (2)*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) +  x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'k.');
    P = P+1; %Increment to next position in the pathData array
end

%Line 2
N = 70;
x = linspace(-12.6, -0.7, N);
for i = 2:N
    z = -((2-19)/(-0.7+12.6)) * x(i) + 20;

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) +  x(i);
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'c.');
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 4
N = 40;
t = linspace(0, 1, N);
for i = 2:(N)
    x = (1-t(i))*((1-t(i))*(-0.7) + (0)*t(i)) + t(i)*((1-t(i))*(0) + (1.5)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(19) + 20*t(i)) + t(i)*((1-t(i))*20 + 19.14286*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + (-20) +  x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + (12) + z;
% figure(2);
% disp(pathData(:, P));
% hold on;
% plot3(pathData(1, P), pathData(2, P), pathData(3, P), 'b.');
    P = P+1; %Increment to next position in the pathData array
end

end