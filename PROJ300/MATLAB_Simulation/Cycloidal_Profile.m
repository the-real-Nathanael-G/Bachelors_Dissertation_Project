
P = 100; %Plot Points
N = 11; %No. of Rollers (Red. ratio - 1)
R = 30; %Radius to roller centre
Rr = 4; %Roller radius
E = 2; %Eccentricity

phi = linspace(0, 2*pi, P);
psi = zeros(1, P);

Cx = zeros(1, P);
Cy = zeros(1, P);

for i = 1:P
    num = sin(1-N)*phi(i);
    den = (R/E*N)-cos(1-N)*phi(i);
    psi(i) = atan(num/den); %Angle between rollers and lobes
    %disp(psi(i));

    Cx(i) = R*cos(phi(i)) - Rr*cos(phi(i)+psi(i)) - E*cos(N*phi(i));
    Cy(i) = -R*sin(phi(i)) + Rr*sin(phi(i)+psi(i)) + E*sin(N*phi(i));
end

plot(Cx, Cy, 'r.-');

