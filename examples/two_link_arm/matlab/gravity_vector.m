function g = gravity_vector(q)
global arm
v = num2cell(arm); [l1, lc1, m1, ~, ~, lc2, m2, ~, g_c] = v{:};
g2 = m2*lc2*g_c*cos(q(1) + q(2));
g = [(m1*lc1 + m2*l1)*g_c*cos(q(1)) + g2; g2];
end
