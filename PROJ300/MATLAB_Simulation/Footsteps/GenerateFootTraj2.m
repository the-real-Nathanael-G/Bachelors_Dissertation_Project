function [pathData] = GenerateFootTraj2(dTraj)


%Cordinates, 3xN matrix [x; y; z]
pathData = zeros(3, dTraj.sampleCnt);
P = 1; %This will be used to append each new coordinate into the correct place in the pathData array

%Data points per section of the path
N = dTraj.sampleCnt / 6;


%Line 1
x = linspace(1.5, 12, N);
for i = 1:N
    z = -(7/10.5) * x(i) + 10;

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x(i);
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;
    
    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 1
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*12 + 15*t(i)) + t(i)*((1-t(i))*15 + 12*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*2 + 0*t(i)) + t(i)*((1-t(i))*0 + (-1.11513)*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;

    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 2
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*(12) + (4)*t(i)) + t(i)*((1-t(i))*(4) + (-5.6)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(-1.11513) + (-3.7)*t(i)) + t(i)*((1-t(i))*(-3.7) + (-0.5703)*t(i)); %Calculates the z-component of the Curve
    
    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;

    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 3
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*(-5.6) + (-7)*t(i)) + t(i)*((1-t(i))*(-7) + (-5.6)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(-0.5703) + 0*t(i)) + t(i)*((1-t(i))*0 + 2*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;

    P = P+1; %Increment to next position in the pathData array
end

%Line 2
x = linspace(-5.6, -0.7, N);
for i = 2:N
    z = (7/4.9) * x(i) + 10;

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x(i);
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;

    P = P+1; %Increment to next position in the pathData array
end

%Bezier Curve 4
t = linspace(0, 1, N);
for i = 2:N
    x = (1-t(i))*((1-t(i))*(-0.7) + (0)*t(i)) + t(i)*((1-t(i))*(0) + (1.5)*t(i)); %Calculates the x-component of the Curve
    z = (1-t(i))*((1-t(i))*(9) + 10*t(i)) + t(i)*((1-t(i))*10 + 9*t(i)); %Calculates the z-component of the Curve

    %Compile the Data
    pathData(1, P) = dTraj.footPos(1) + pathData(1, P) + x;
    pathData(2, P) = dTraj.footPos(2);
    pathData(3, P) = dTraj.footPos(3) + pathData(3, P) + z;

    P = P+1; %Increment to next position in the pathData array
end

end