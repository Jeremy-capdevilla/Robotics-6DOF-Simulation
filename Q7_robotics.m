% Clear workspace
clear all;
clc;

% DH parameters
alpha = deg2rad([0, 90, -90, 0, 90, -90]);
a = [0, 0, 0, 0, 0, 0];
d_base = [2.5, 0.5, 0, 1, 1, 0.5];

% Joint types: 0=revolute, 1=prismatic
joint_types = [0, 0, 1, 0, 0, 0];

% Joint values (example)
q_val = [0, 0, 0, 0, 0, 0];

% Number of joints
n = length(q_val);

% Helper function to create DH matrix
dh_matrix = @(theta, d, a, alpha) [cos(theta),           -sin(theta),           0,             a;
         sin(theta)*cos(alpha), cos(theta)*cos(alpha), -sin(alpha),  -d*sin(alpha);
         sin(theta)*sin(alpha), cos(theta)*sin(alpha), cos(alpha),   d*cos(alpha);
         0,                    0,                     0,             1];

%% Step 1: Compute individual transformation matrices
Ti = cell(1, n);
for i = 1:n
    if joint_types(i) == 0 % revolute
        theta = q_val(i);
        d = d_base(i);
    else % prismatic
        theta = 0;
        d = d_base(i) + q_val(i);
    end
    Ti{i} = dh_matrix(theta, d, a(i), alpha(i));
end

%% Step 2: Compute cumulative transformations
T_cum = cell(1, n);
T_cum{1} = Ti{1};
for j = 2:n
    T_cum{j} = T_cum{j-1} * Ti{j};
end
T6_0 = T_cum{n};

%% Step 3: Compute T_rest matrices (transformations from joint i to end-effector)
T_rest = cell(1, n);
T_rest{n} = eye(4);
for j = n-1:-1:1
    T_rest{j} = Ti{j+1} * T_rest{j+1};
end

%% Step 4: Compute derivatives of transformation matrices
dTi_dqi = cell(1, n);
for i = 1:n
    if joint_types(i) == 0 % revolute joint
        theta = q_val(i);
        alpha_i = alpha(i);
        dT = [ ...
            -sin(theta), -cos(theta), 0, 0; ...
             cos(theta)*cos(alpha_i), -sin(theta)*cos(alpha_i), 0, 0; ...
             cos(theta)*sin(alpha_i), -sin(theta)*sin(alpha_i), 0, 0; ...
             0, 0, 0, 0];
    else % prismatic joint
        dT = zeros(4,4);
        dT(3,4) = 1; % Only z-component changes
    end
    dTi_dqi{i} = dT;
end

%% Step 5: Compute common Jacobian (12x6)
common_jacobian = zeros(12, n);
for i = 1:n
    if i == 1
        A = eye(4);
    else
        A = T_cum{i-1};
    end
    C = T_rest{i};
    B = dTi_dqi{i};
    dT_dqi = A * B * C;
    
    % Position derivatives (rows 1-3)
    common_jacobian(1:3, i) = dT_dqi(1:3, 4);
    
    % Rotation matrix derivatives (rows 4-12)
    common_jacobian(4:12, i) = reshape(dT_dqi(1:3, 1:3), 9, 1);
end

%% Step 6: Compute basic Jacobian (6x6)
basic_jacobian = zeros(6, n);
R = T6_0(1:3, 1:3); % End-effector rotation matrix

for i = 1:n
    % Linear velocity components (rows 1-3)
    basic_jacobian(1:3, i) = common_jacobian(1:3, i);
    
    % Angular velocity components (rows 4-6)
    dR = reshape(common_jacobian(4:12, i), 3, 3);
    S = dR * R'; % Skew-symmetric matrix of angular velocity
    basic_jacobian(4:6, i) = [S(3,2); S(1,3); S(2,1)]; % Extract angular velocity
end

%% Display results
disp('Common Jacobian (12x6):');
disp(common_jacobian);

disp('Basic Jacobian (6x6):');
disp(basic_jacobian);

% Optional: Display end-effector pose
disp('End-effector transformation matrix T6_0:');
disp(T6_0);