function C = coriolis_matrix(q, qd)
global arm
v = num2cell(arm); [l1, ~, ~, ~, ~, lc2, m2, ~, ~] = v{:};
h = -m2*l1*lc2*sin(q(2));
C = [h*qd(2), h*(qd(1) + qd(2)); -h*qd(1), 0];
end
