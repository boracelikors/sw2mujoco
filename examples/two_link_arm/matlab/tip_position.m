function p = tip_position(q)
global arm
l1 = arm(1); l2 = arm(5);
p = [l1*cos(q(1)) + l2*cos(q(1) + q(2)); l1*sin(q(1)) + l2*sin(q(1) + q(2))];
end
