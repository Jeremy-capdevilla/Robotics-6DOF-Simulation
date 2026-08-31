%Q3 
clc; clear; close all;

% D-H Parameters 
alpha = deg2rad([0, 90, -90, 0, 90, -90]);  
a = [0, 0, 0, 0, 0, 0];                      
d_base = [2.5, 0.5, 0, 1, 1, 0.5];       

% Time parameters 
t_total = 10;      
fps = 30;           % Frames per second
time = linspace(0, t_total, t_total*fps);

% Define joint trajectories 
theta1_traj = linspace(0, 2*pi, length(time));          % Full rotation
theta2_traj = pi/2 + pi/4*sin(2*pi*time/t_total);       % Sinusoidal
d3_traj = 0.5 + 0.3*sin(2*pi*time/t_total);             % Prismatic joint movement
theta4_traj = pi/4*sin(4*pi*time/t_total);              % Faster oscillation
theta5_traj = pi/6*cos(2*pi*time/t_total);              % Cosine motion
theta6_traj = linspace(0, pi, length(time));            % Linear rotation

% Save as timeseries objects (Simulink-friendly)
theta1_ts = timeseries(theta1_traj, time, 'Name', 'theta1');
theta2_ts = timeseries(theta2_traj, time, 'Name', 'theta2');
d3_ts = timeseries(d3_traj, time, 'Name', 'd3');
theta4_ts = timeseries(theta4_traj, time, 'Name', 'theta4');
theta5_ts = timeseries(theta5_traj, time, 'Name', 'theta5');
theta6_ts = timeseries(theta6_traj, time, 'Name', 'theta6');

% Save to workspace
assignin('base', 'theta1_ts', theta1_ts);
assignin('base', 'theta2_ts', theta2_ts);
assignin('base', 'd3_ts', d3_ts);
assignin('base', 'theta4_ts', theta4_ts);
assignin('base', 'theta5_ts', theta5_ts);
assignin('base', 'theta6_ts', theta6_ts);

%figure for animation
figure('Color', 'white');
ax = axes('XLim', [-3 3], 'YLim', [-3 3], 'ZLim', [0 5]);
view(3);
grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('6-DOF Robot Arm Animation');
hold on;

% Initialize graphics
h_links = plot3([0 0], [0 0], [0 0], 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 6);
h_end = plot3(0, 0, 0, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
legend('Robot Links', 'End Effector');

% Animation loop
for k = 1:length(time)
    % Update joint values from trajectories
    theta1 = theta1_traj(k);
    theta2 = theta2_traj(k);
    d3 = d3_traj(k);
    theta4 = theta4_traj(k);
    theta5 = theta5_traj(k);
    theta6 = theta6_traj(k);
    
    % Initialize transformation matrices
    T = cell(1, 6); 
    
    % Compute transformations for each joint
    for i = 1:6
        alpha_prev = alpha(i);
        a_prev = a(i);
        d_i = d_base(i);
        theta_i = 0;  % Initialize
        
        % Handle prismatic joint (d3)
        if i == 3
            d_i = d3;
        end
        
        % Handle revolute joints
        switch i
            case 1, theta_i = theta1;
            case 2, theta_i = theta2;
            case 4, theta_i = theta4;
            case 5, theta_i = theta5;
            case 6, theta_i = theta6;
        end
        
        % D-H Transformation Matrix
        T{i} = [ 
            cos(theta_i), -sin(theta_i), 0, a_prev;
            sin(theta_i)*cos(alpha_prev), cos(theta_i)*cos(alpha_prev), -sin(alpha_prev), -sin(alpha_prev)*d_i;
            sin(theta_i)*sin(alpha_prev), cos(theta_i)*sin(alpha_prev), cos(alpha_prev), cos(alpha_prev)*d_i;
            0, 0, 0, 1 
        ];
    end
    
    % Compute full kinematic chain
    T01 = T{1};
    T02 = T01 * T{2};
    T03 = T02 * T{3};
    T04 = T03 * T{4};
    T05 = T04 * T{5};
    T06 = T05 * T{6};
    
    % Extract positions
    p0 = [0; 0; 0];
    p1 = T01(1:3, 4);
    p2 = T02(1:3, 4);
    p3 = T03(1:3, 4);
    p4 = T04(1:3, 4);
    p5 = T05(1:3, 4);
    p6 = T06(1:3, 4);
    
    % Update plot
    set(h_links, 'XData', [p0(1) p1(1) p2(1) p3(1) p4(1) p5(1) p6(1)], ...
                 'YData', [p0(2) p1(2) p2(2) p3(2) p4(2) p5(2) p6(2)], ...
                 'ZData', [p0(3) p1(3) p2(3) p3(3) p4(3) p5(3) p6(3)]);
    set(h_end, 'XData', p6(1), 'YData', p6(2), 'ZData', p6(3));
    
    % Add end effector trace
    if k == 1
        trace = plot3(p6(1), p6(2), p6(3), 'g-', 'LineWidth', 1);
    else
        xdata = [get(trace, 'XData') p6(1)];
        ydata = [get(trace, 'YData') p6(2)];
        zdata = [get(trace, 'ZData') p6(3)];
        set(trace, 'XData', xdata, 'YData', ydata, 'ZData', zdata);
    end
    
    drawnow;
    pause(1/fps);
end