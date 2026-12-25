% Planar two-link arm: link i has length l, width w, height h, mass m.
% Each link is a box, its joint in the middle of one end face.
l1 = 0.5;  w1 = 0.2;  h1 = 0.1;   m1 = 5;
l2 = 0.4;  w2 = 0.1;  h2 = 0.05;  m2 = 4;

global arm
lc1 = l1/2;                          % joint to centre of mass
lc2 = l2/2;
I1 = (1/12)*m1*(l1^2 + w1^2);        % about the centre of mass, along the joint axis
I2 = (1/12)*m2*(l2^2 + w2^2);

g_c = 9.81;
B = [5.4 0; 0 5.1];                  % viscous joint friction

arm = [l1 lc1 m1 I1 l2 lc2 m2 I2 g_c];
