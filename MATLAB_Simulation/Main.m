close all
clear all
clc

stationary = 0;
revs = 5;

%Link Lengths
l1 = 78.30;
l2 = 283;
l3 = 250;

%Origin Coords (Origin is within the body, as such it will follow it
%around and not be grounded to any starting location)
Origin = [0; 0; 0];

%Start of the Foot's Step Trajectory
footPos = [267.02, 0, 0.53];



%Replace angles and link lengths with these to get the Coordinate Formulas
%syms t1 t2 t3 a b c;


if (stationary)
    %Stationary Joint Angles
    Angles(:, :) = [(0)*(pi/180); (0)*(pi/180); -(0)*(pi/180)];
    %Angles(:, :) = calcIK_Geometric([l1, l2, l3], [266; 0; 0]);
    %[533; 0; 78.3]

    

else
    %Fetch coordiates for the foot Trajectory
    footTraj.footPos = footPos;
    footTraj.stepSize = 60;
    footTraj.theta = 0; %Direction the foot's trajectory is rotated by
    footTraj.sampleCnt = footTraj.stepSize*1.6;
    [footTraj.moveToStart, footTraj.pathData] = GenerateFootTrajSemi(footTraj);
    
    startTrajectory(:, :) = footTraj.moveToStart;
    footTrajectory(:, :) = footTraj.pathData;
    
    %Calculate IK, store angles needed to trace each foot's Trajectory
    startAngles(:, :) = calcIK_Geometric([l1, l2, l3], footTraj.moveToStart);
    Angles(:, :) = calcIK_Geometric([l1, l2, l3], footTraj.pathData);
    
    %Plot actutal leg motion
    %Angles(:, :) = [0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000; 0.6514, 0.6636, 0.6751, 0.6858, 0.6958, 0.7050, 0.7135, 0.7213, 0.7284, 0.7349, 0.7406, 0.7457, 0.7501, 0.7539, 0.7571, 0.7597, 0.7617, 0.7631, 0.7639, 0.7642, 0.7640, 0.7633, 0.7620, 0.7602, 0.7580, 0.7553, 0.7521, 0.7484, 0.7443, 0.7398, 0.7349, 0.7295, 0.7237, 0.7176, 0.7110, 0.7040, 0.6967, 0.6890, 0.6809, 0.6725, 0.6637, 0.6545, 0.6450, 0.6352, 0.6250, 0.6145, 0.6036, 0.5924, 0.5809, 0.5809, 0.5814, 0.5818, 0.5824, 0.5829, 0.5835, 0.5840, 0.5847, 0.5853, 0.5860, 0.5867, 0.5874, 0.5882, 0.5890, 0.5899, 0.5908, 0.5917, 0.5927, 0.5937, 0.5947, 0.5958, 0.5970, 0.5982, 0.5994, 0.6007, 0.6021, 0.6035, 0.6050, 0.6065, 0.6081, 0.6097, 0.6114, 0.6132, 0.6150, 0.6169, 0.6189, 0.6209, 0.6230, 0.6252, 0.6274, 0.6297, 0.6322, 0.6346, 0.6372, 0.6399, 0.6426, 0.6454, 0.6484; 0.1958, 0.1899, 0.1850, 0.1812, 0.1784, 0.1767, 0.1760, 0.1762, 0.1773, 0.1794, 0.1823, 0.1861, 0.1907, 0.1962, 0.2024, 0.2094, 0.2171, 0.2256, 0.2347, 0.2446, 0.2551, 0.2662, 0.2780, 0.2904, 0.3034, 0.3170, 0.3311, 0.3459, 0.3612, 0.3770, 0.3934, 0.4104, 0.4278, 0.4459, 0.4644, 0.4834, 0.5030, 0.5231, 0.5437, 0.5648, 0.5865, 0.6087, 0.6314, 0.6547, 0.6785, 0.7028, 0.7277, 0.7531, 0.7792, 0.7792, 0.7678, 0.7565, 0.7452, 0.7339, 0.7226, 0.7113, 0.7000, 0.6887, 0.6774, 0.6660, 0.6546, 0.6433, 0.6319, 0.6204, 0.6090, 0.5975, 0.5859, 0.5744, 0.5628, 0.5511, 0.5394, 0.5277, 0.5158, 0.5040, 0.4921, 0.4801, 0.4680, 0.4559, 0.4438, 0.4315, 0.4192, 0.4068, 0.3943, 0.3817, 0.3691, 0.3564, 0.3436, 0.3306, 0.3176, 0.3045, 0.2913, 0.2780, 0.2646, 0.2511, 0.2374, 0.2237, 0.2098];
end

%disp(startAngles);
disp(Angles);
writematrix(Angles(1, :),'LegAngles1.txt');
writematrix(Angles(2, :),'LegAngles2.txt');
writematrix(Angles(3, :),'LegAngles3.txt');


if (stationary == 0)
%Starting Path
[endCoords, joint3Coords, joint2Coords, joint1Coords, originCoords] = calcLegFK(startAngles, [l1, l2, l3], Origin);
%Compile separate Joint coordinates
legCoordsXstart(:, :) = [originCoords(1, :); joint1Coords(1, :); joint2Coords(1, :); joint3Coords(1, :); endCoords(1, :)];
legCoordsYstart(:, :) = [originCoords(2, :); joint1Coords(2, :); joint2Coords(2, :); joint3Coords(2, :); endCoords(2, :)];
legCoordsZstart(:, :) = [originCoords(3, :); joint1Coords(3, :); joint2Coords(3, :); joint3Coords(3, :); endCoords(3, :)];
end

%Calculate the HT Maricies and return the Coordinates of each Joint
%Calculate HT Matricies
[endCoords, joint3Coords, joint2Coords, joint1Coords, originCoords] = calcLegFK(Angles, [l1, l2, l3], Origin);

%Compile separate Joint coordinates
legCoordsX(:, :) = [originCoords(1, :); joint1Coords(1, :); joint2Coords(1, :); joint3Coords(1, :); endCoords(1, :)];
legCoordsY(:, :) = [originCoords(2, :); joint1Coords(2, :); joint2Coords(2, :); joint3Coords(2, :); endCoords(2, :)];
legCoordsZ(:, :) = [originCoords(3, :); joint1Coords(3, :); joint2Coords(3, :); joint3Coords(3, :); endCoords(3, :)];



%Plot a Stationary Model
if (stationary)
    figure(1);
    %clf;
    axis([-180,180,-80,80,-80,80]);
    view(3);
    grid on;
    box on;
    axis equal;

    %Display Foot Coordinates
    disp("End X: " + legCoordsX(5));
    disp("End Y: " + legCoordsY(5));
    disp("End Z: " + legCoordsZ(5));

    %Plot Leg
    hold on;
    plot3(legCoordsX(:, :), legCoordsY(:, :), legCoordsZ(:, :), 'ro-', 'LineWidth', 5);
    %plot3(legCoordsX(5, :), legCoordsY(5, :), legCoordsZ(5, :), 'bx', 'MarkerSize', 20);
    plot3(originCoords(1), originCoords(2), originCoords(3), 'k.', 'MarkerSize', 50);

    
else
    %Plot leg movement animation
    figure;
    az = 30;
    el = 30;
    increase = true;
    startDone = false;
    [~, n] = size(footTrajectory);
    for r = 1:revs
        for idx = 1:n
            %Clear last frame
            clf;
            hold on;
            
            %Plot layout
            axis([-10,350,-200,350,-100,350]);
            axis('equal');
            grid on;

            if (increase == true && az < 95)
                az = az + 0.25;
            else
                increase = false;
                az = az - 0.25;
                if (az == 30)
                    increase = true;
                end
            end
            %view(az, el);
            view(0, 0);

            plot3(footPos(1), footPos(2), footPos(3), 'bx', 'MarkerSize', 10);
            plot3(originCoords(1), originCoords(2), originCoords(3), 'k.', 'MarkerSize', 50);
            
            if(r == 1 && ~startDone)
                for j = 1:length(startTrajectory)
                    axis([-10,350,-200,350,-100,350]);
                    axis('equal');
                    view(0, 0);

                    %Plot Arm and Foot Path
                    plot3(legCoordsXstart(:, j), legCoordsYstart(:, j), legCoordsZstart(:, j), 'ro-', 'LineWidth', 5, 'MarkerSize', 10);
                    plot3(startTrajectory(1, :), startTrajectory(2, :), startTrajectory(3, :), 'c.');
                    
                    pause(0.01);
                    clf;
                    hold on;
                end
                startDone = true;
            end


            %Plot Arm and Foot Path
            plot3(legCoordsX(:, idx), legCoordsY(:, idx), legCoordsZ(:, idx), 'ro-', 'LineWidth', 5, 'MarkerSize', 10);
            plot3(footTrajectory(1, :), footTrajectory(2, :), footTrajectory(3, :), 'm.');

    
            %Wait
            pause(0.01);
        end
    end
end


