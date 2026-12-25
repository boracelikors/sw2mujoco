function D = inertia_matrix(q)
global arm
v = num2cell(arm); [l1, lc1, m1, I1, ~, lc2, m2, I2, ~] = v{:};
c2 = cos(q(2));
D = zeros(2);
D(1,1) = m1*lc1^2 + I1 + m2*(l1^2 + lc2^2 + 2*l1*lc2*c2) + I2;
D(1,2) = m2*(lc2^2 + l1*lc2*c2) + I2;
D(2,1) = D(1,2);
D(2,2) = m2*lc2^2 + I2;
end
