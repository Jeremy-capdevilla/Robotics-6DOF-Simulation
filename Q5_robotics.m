%% Robot Workspace and Animation Q5
clc; clear; close all;

%% ====== D-H Parameters ======
alpha = deg2rad([0, 90, -90, 0, 90, -90]);
a = [0, 0, 0, 0, 0, 0];
d_base = [2.5, 0.5, 1, 1, 1, 0.5];
theta_base = [0, 0, 0, 0, 0, 0];

%% ====== Joint Limits ======
joint_limits = [
    -pi,  pi;       % theta1
    -pi, pi;    % theta2
    -1, 0;       % d3
    -pi, pi;        % theta4
    -pi, pi;    % theta5
    -pi, pi;        % theta6
];

%% ====== Workspace Analysis ======
num_samples = 100000;
fprintf('Calculating workspace with %d samples...\n', num_samples);

% Generate random configurations
q = zeros(num_samples, 6);
for i = 1:6
    if i == 3
        q(:,i) = joint_limits(i,1) + (joint_limits(i,2)-joint_limits(i,1))*rand(num_samples,1);
    else
        q(:,i) = joint_limits(i,1) + (joint_limits(i,2)-joint_limits(i,1))*rand(num_samples,1);
    end
end

% Calculate end-effector positions
ee_pos = zeros(num_samples, 3);
for k = 1:num_samples
    T_total = eye(4);
    for i = 1:6
        if i == 3
            d_i = q(k,i);
        else
            d_i = d_base(i);
        end
        
        T = dh_transform(alpha(i), a(i), d_i, q(k,i));
        T_total = T_total * T;
    end
    ee_pos(k,:) = T_total(1:3,4)';
end

% Plot workspace
figure('Name','Workspace Analysis');
scatter3(ee_pos(:,1), ee_pos(:,2), ee_pos(:,3), 3, 'b');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Robot Workspace Volume');
axis equal; grid on; rotate3d on;

%% ====== Robot Animation ======
fprintf('Preparing animation...\n');

% Trajectory parameters
num_steps = 100;
t = linspace(0, 2*pi, num_steps);
trajectory = [
    0.5*sin(t);         % theta1
    0.5*cos(t);         % theta2
    1 + 0.3*sin(2*t);   % d3
    0.5*sin(1.5*t);     % theta4
    0.3*cos(2*t);       % theta5
    0.5*sin(0.5*t)      % theta6
];

% Initialize figure
fig = figure('Name','Robot Animation');
ax = axes('Parent', fig);
hold(ax, 'on');
axis(ax, 'equal');
grid(ax, 'on');
view(ax, 3);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
axis([-6 6 -6 6 0 6]);

% Animation loop
for k = 1:num_steps
    % Clear previous frame
    if exist('links', 'var')
        delete(links);
        delete(joints);
    end
    
    % Calculate forward kinematics
    joint_pos = calculateForwardKinematics(trajectory(:,k), alpha, a, d_base);
    
    % Plot robot
    joints = scatter3(joint_pos(:,1), joint_pos(:,2), joint_pos(:,3), ...
             'filled', 'MarkerFaceColor', 'r');
    links = plot3(joint_pos(:,1), joint_pos(:,2), joint_pos(:,3), ...
             'b-o', 'LineWidth', 2, 'MarkerSize', 6);
    
    title(sprintf('End Effector Position: [%.2f, %.2f, %.2f]', ...
        joint_pos(end,1), joint_pos(end,2), joint_pos(end,3)));
    drawnow
    pause(0.05);
end

fprintf('Animation complete!\n');

%% ====== Function Definitions ======
function T = dh_transform(alpha, a, d, theta)
    T = [cos(theta),           -sin(theta),           0,             a;
         sin(theta)*cos(alpha), cos(theta)*cos(alpha), -sin(alpha),  -d*sin(alpha);
         sin(theta)*sin(alpha), cos(theta)*sin(alpha), cos(alpha),   d*cos(alpha);
         0,                    0,                     0,             1];
end

function joint_pos = calculateForwardKinematics(q, alpha, a, d_base)
    joint_pos = zeros(7,3);  % Base + 6 joints
    joint_pos(1,:) = [0 0 0];
    
    T_accum = eye(4);
    for i = 1:6
        if i == 3
            d_i = q(i);
        else
            d_i = d_base(i);
        end
        
        T = dh_transform(alpha(i), a(i), d_i, q(i));
        T_accum = T_accum * T;
        joint_pos(i+1,:) = T_accum(1:3,4)';
    end
end