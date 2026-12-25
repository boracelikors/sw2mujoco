% Cart on a rail with a pole hanging from a pin. q = [x; theta], theta = 0 hanging down.
rho = 2700;                                   % aluminium pole: 20 x 300 x 10 mm
L = 0.300;  W = 0.020;  T = 0.010;
r = 0.008;  a = 0.015;                        % hole for the pin, distance from the top end

m_box = rho*L*W*T;                            % full bar minus the hole
m_hole = rho*pi*r^2*T;
mp = m_box - m_hole;
lc = m_box*(L/2 - a)/mp;                      % pin to centre of mass
I_pin = (1/12)*m_box*(L^2 + W^2) + m_box*(L/2 - a)^2 - (1/2)*m_hole*r^2;
Ip = I_pin - mp*lc^2;                         % about the centre of mass

mc = 1200*(0.120*0.060*0.080 + pi*r^2*0.020); % plastic cart with its pin
g_c = 9.81;
b = [0.4 0.002];                              % friction: rail (N s/m), pin (N m s/rad)

K = [-6.3 32.5 -6.1 4.3];                     % state feedback that holds the pole upright (LQR)
