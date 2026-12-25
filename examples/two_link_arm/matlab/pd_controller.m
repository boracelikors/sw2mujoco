function tau = pd_controller(q, qd)
% PD control with gravity compensation, from any pose to the target pose.
target = [pi/3; pi/4];
Kp = diag([120 40]);
Kd = diag([25 8]);
tau = Kp*(target - q) - Kd*qd + gravity_vector(q);
end
