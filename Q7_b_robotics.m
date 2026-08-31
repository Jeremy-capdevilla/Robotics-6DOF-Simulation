syms theta1 theta2 d3 theta4 theta5 theta6 real
clc
% Modified D-H parameters (i = 1 to 6)
alpha = deg2rad([0, 90, -90, 0, 90, -90]);  % α_{i-1} in radians
a = [0, 0, 0, 0, 0, 0];                     % a_{i-1}
d = [2.5, 0.5, d3, 1, 1, 0.5];              % d_i
theta = [theta1, theta2, 0, theta4, theta5, theta6]; % θ_i

% Compute transformation matrices using modified D-H
T = sym(zeros(4, 4, 6));
T0 = eye(4);
for i = 1:6
    ct = cos(theta(i));
    st = sin(theta(i));
    ca = cos(alpha(i));
    sa = sin(alpha(i));
   
    % Modified D-H transformation matrix
    Ti = [ ct,   -st,    0,    a(i);
           st*ca, ct*ca, -sa, -sa*d(i);
           st*sa, ct*sa,  ca,  ca*d(i);
           0,     0,     0,    1 ];
   
    T0 = T0 * Ti;
    T(:, :, i) = T0;
end

% End-effector position
o6 = T(1:3, 4, 6);

% Initialize Jacobian matrix
J = sym(zeros(6, 6));

for i = 1:6
    if i == 1
        T0_im1 = eye(4);
    else
        T0_im1 = T(:, :, i-1);
    end
   
    z_im1 = T0_im1(1:3, 3); % Z-axis of frame i-1
    o_im1 = T0_im1(1:3, 4); % Origin of frame i-1
   
    if i == 3
        % Prismatic joint (d3)
        J(:, i) = [z_im1; zeros(3, 1)];
    else
        % Revolute joint
        o_diff = o6 - o_im1;
        J(1:3, i) = cross(z_im1, o_diff);
        J(4:6, i) = z_im1;
    end
end

J = vpa(simplify(J), 4);
disp(J)