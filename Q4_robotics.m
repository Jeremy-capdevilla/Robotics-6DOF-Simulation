%Q4

xxx = input('input if you want use numeric enter 0 if you want variable enter 1:');

if xxx == 1
 syms theta1 theta2 theta4 theta5 theta6 d3 real
else
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Define numerical joint values 
    theta1 = 0;  
    theta2 = 60;    
    d3 = 0.2;      
    theta4 = 0;   
    theta5 = 0;    
    theta6 = 0;     
    
    % Convert angles to radians
    theta1 = deg2rad(theta1);
    theta2 = deg2rad(theta2);
    theta4 = deg2rad(theta4);
    theta5 = deg2rad(theta5);
    theta6 = deg2rad(theta6);
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end


% D-H Parameters (i = 1 to 6)
alpha = deg2rad([0, 90, -90, 0, 90, -90]);  % α(i-1) in radians
a = [0, 0, 0, 0, 0, 0];                     % a(i-1) 
d = [2.5, 0.5, d3, 1, 1, 0.5];                  % d(i)
theta = [theta1, theta2, 0, theta4, theta5, theta6]; % θ(i)

% Initialize transformation matrices
T = cell(1, 6); 

% Compute individual transformations T_{i-1,i}
for i = 1:6
    % Current D-H parameters
    alpha_prev = alpha(i);
    a_prev = a(i);
    d_i = d(i);
    theta_i = theta(i);
    
    % Transformation matrix formula
    T{i} = [ 
        cos(theta_i), -sin(theta_i), 0, a_prev;
        sin(theta_i)*cos(alpha_prev), cos(theta_i)*cos(alpha_prev), -sin(alpha_prev), -sin(alpha_prev)*d_i;
        sin(theta_i)*sin(alpha_prev), cos(theta_i)*sin(alpha_prev), cos(alpha_prev), cos(alpha_prev)*d_i;
        0, 0, 0, 1 
    ];
end

% Multiply all transformations: T06 = T01 * T12 * T23 * T34 * T45 * T56
T06 = T{1} * T{2} * T{3} * T{4} * T{5} * T{6};

if xxx == 1
    T06 = simplify(T06); % Simplify is used for simplifying the algebric equation for example sin^2+cos^2 write as 1
end


% Display results
disp('Individual Transformation Matrices:');
for i = 1:6
    fprintf('T%d%d:\n', i-1, i);
    disp(T{i});
end

disp('Final Transformation Matrix T06:');
disp(T06);


% Extract rotation matrix R (3x3) and translation vector t (3x1)
R = T06(1:3, 1:3); % Top-left 3x3 block
t = T06(1:3, 4);   % Top-right 3x1 block

% Display results
disp('Rotation Matrix R:');
disp(R);

disp('Translation Vector t:');
disp(t);






%Q4

% Extract rotation matrix R (3x3) and translation vector t (3x1)
R = T06(1:3, 1:3); % Top-left 3x3 block
t = T06(1:3, 4);   % Top-right 3x1 block


% Compute rotation representations based on R
if xxx == 0
    % Numeric calculations
    % Fixed Angles (XYZ)
    beta = asin(-R(3,1));
    if abs(cos(beta)) > 1e-6
        alpha = atan2(R(2,1), R(1,1));
        gamma = atan2(R(3,2), R(3,3));
    else
        alpha = 0;
        gamma = atan2(-R(1,2), R(2,2));
    end
    fixed_angles = rad2deg([alpha, beta, gamma]);
    
    % Euler Angles (ZYZ)
    beta_euler = acos(R(3,3));
    if abs(sin(beta_euler)) > 1e-6
        alpha_euler = atan2(R(2,3), R(1,3));
        gamma_euler = atan2(R(3,2), -R(3,1));
    else
        alpha_euler = 0;
        gamma_euler = atan2(R(1,2), R(1,1));
    end
    euler_angles = rad2deg([alpha_euler, beta_euler, gamma_euler]);
    
    % Axis-Angle Representation
    theta_axis = acos((trace(R) - 1)/2);
    if abs(theta_axis) < 1e-6
        k = [0; 0; 0];
    else
        k = (1/(2*sin(theta_axis))) * [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
    end
    axis_angle = [rad2deg(theta_axis), k'];
    
    % Euler Parameters (Quaternion)
    if theta_axis == 0
        q = [1; 0; 0; 0];
    else
        q = [cos(theta_axis/2); k * sin(theta_axis/2)];
    end
    euler_params = q';
    
    % Display results
    disp('Fixed Angles (XYZ) [deg]:');
    disp(fixed_angles);
    disp('Euler Angles (ZYZ) [deg]:');
    disp(euler_angles);
    disp('Axis-Angle [theta (deg), kx, ky, kz]:');
    disp(axis_angle);
    disp('Euler Parameters (Quaternion):');
    disp(euler_params);
else
    % Symbolic calculations
    % Fixed Angles (XYZ)
    alpha = atan2(R(2,1), R(1,1));
    beta = asin(-R(3,1));
    gamma = atan2(R(3,2), R(3,3));
    fixed_angles = [alpha, beta, gamma];
    
    % Euler Angles (ZYZ)
    alpha_euler = atan2(R(2,3), R(1,3));
    beta_euler = acos(R(3,3));
    gamma_euler = atan2(R(3,2), -R(3,1));
    euler_angles = [alpha_euler, beta_euler, gamma_euler];
    
    % Axis-Angle Representation
    theta_axis = acos((trace(R) - 1)/2);
    k = (1/(2*sin(theta_axis))) * [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
    axis_angle = [theta_axis, k'];
    
    % Euler Parameters (Quaternion)
    q = [cos(theta_axis/2); k * sin(theta_axis/2)];
    euler_params = q.';
    
    % Simplify results
    fixed_angles = simplify(fixed_angles);
    euler_angles = simplify(euler_angles);
    axis_angle = simplify(axis_angle);
    euler_params = simplify(euler_params);
    
    % Display results
    disp('Fixed Angles (XYZ) [rad]:');
    disp(fixed_angles);
    disp('Euler Angles (ZYZ) [rad]:');
    disp(euler_angles);
    disp('Axis-Angle [theta (rad), kx, ky, kz]:');
    disp(axis_angle);
    disp('Euler Parameters (Quaternion):');
    disp(euler_params);
end
