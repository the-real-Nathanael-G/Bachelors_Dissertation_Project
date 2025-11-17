function [endCoords, joint3Coords, joint2Coords, joint1Coords, originCoords] = calcLegFK(tAngles, L, Origin)

%Set up the Leg DH Parameters
%Origin -> Joint 1 (They are in the same location so no change needed)
Leg{1}.theta = 0;
Leg{1}.d = 0;
Leg{1}.alpha = 0;
Leg{1}.r = 0;
%Joint 1 -> Joint 2
Leg{2}.theta = tAngles(1, :);
Leg{2}.d = L(1);
Leg{2}.alpha = pi/2;
Leg{2}.r = 0;
%Joint 2 -> Joint 3
Leg{3}.theta = tAngles(2, :);% + (37)*(pi/180);
Leg{3}.d = 0;
Leg{3}.alpha = 0;
Leg{3}.r = L(2);
%Joint 3 -> Foot
Leg{4}.theta = tAngles(3, :);% - (90+37)*(pi/180);
Leg{4}.d = 0;
Leg{4}.alpha = 0;
Leg{4}.r = L(3);


%No. of Sample Sets in 'tAngles'
[~, n] = size(tAngles);
%disp("No. of Sample Sets: " + n);

%Initialise Coordinate Arrays
originCoords = zeros(3, n);
joint1Coords = zeros(3, n);
joint2Coords = zeros(3, n);
joint3Coords = zeros(3, n);
endCoords = zeros(3, n);

%Loop through all Sets of Angles in 'tAngles' and Calculate the Corresponding Coordinates
for i = 1:n
    % %Calculate Homogeneous Transformation Matricies per Link
    H0_1 = [cos(Leg{1}.theta) -sin(Leg{1}.theta)*cos(Leg{1}.alpha) sin(Leg{1}.theta)*sin(Leg{1}.alpha) Leg{1}.r*cos(Leg{1}.theta); sin(Leg{1}.theta) cos(Leg{1}.theta)*cos(Leg{1}.alpha) -cos(Leg{1}.theta)*sin(Leg{1}.alpha) Leg{1}.r*sin(Leg{1}.theta); 0 sin(Leg{1}.alpha) cos(Leg{1}.alpha) Leg{1}.d; 0 0 0 1];
    H1_2 = [cos(Leg{2}.theta(i)) -sin(Leg{2}.theta(i))*cos(Leg{2}.alpha) sin(Leg{2}.theta(i))*sin(Leg{2}.alpha) Leg{2}.r*cos(Leg{2}.theta(i)); sin(Leg{2}.theta(i)) cos(Leg{2}.theta(i))*cos(Leg{2}.alpha) -cos(Leg{2}.theta(i))*sin(Leg{2}.alpha) Leg{2}.r*sin(Leg{2}.theta(i)); 0 sin(Leg{2}.alpha) cos(Leg{2}.alpha) Leg{2}.d; 0 0 0 1];
    H2_3 = [cos(Leg{3}.theta(i)) -sin(Leg{3}.theta(i))*cos(Leg{3}.alpha) sin(Leg{3}.theta(i))*sin(Leg{3}.alpha) Leg{3}.r*cos(Leg{3}.theta(i)); sin(Leg{3}.theta(i)) cos(Leg{3}.theta(i))*cos(Leg{3}.alpha) -cos(Leg{3}.theta(i))*sin(Leg{3}.alpha) Leg{3}.r*sin(Leg{3}.theta(i)); 0 sin(Leg{3}.alpha) cos(Leg{3}.alpha) Leg{3}.d; 0 0 0 1];
    H3_4 = [cos(Leg{4}.theta(i)) -sin(Leg{4}.theta(i))*cos(Leg{4}.alpha) sin(Leg{4}.theta(i))*sin(Leg{4}.alpha) Leg{4}.r*cos(Leg{4}.theta(i)); sin(Leg{4}.theta(i)) cos(Leg{4}.theta(i))*cos(Leg{4}.alpha) -cos(Leg{4}.theta(i))*sin(Leg{4}.alpha) Leg{4}.r*sin(Leg{4}.theta(i)); 0 sin(Leg{4}.alpha) cos(Leg{4}.alpha) Leg{4}.d; 0 0 0 1];
    
    %Calculate for 0 -> Joint
    H0_2 = H0_1*H1_2;
    H0_3 = H0_2*H2_3;
    H0_4 = H0_3*H3_4;

    %'Trim' unneccesary bottom row of HT Matrix to make it 3xm
    H0_1(4, :) = [];
    H0_2(4, :) = [];
    H0_3(4, :) = [];
    H0_4(4, :) = [];

    %Isolate the Coordinates & Populate Output Arrays
    originCoords(:, i) = Origin;
    joint1Coords(:, i) = H0_1*[0; 0; 0; 1];
    joint2Coords(:, i) = H0_2*[0; 0; 0; 1];
    joint3Coords(:, i) = H0_3*[0; 0; 0; 1];
    endCoords(:, i) = H0_4*[0; 0; 0; 1];
end
end
