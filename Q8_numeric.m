clc; clear; close all;

% D-H Parameters
alpha = deg2rad([0, 90, -90, 0, 90, -90]);
a = [0, 0, 0, 0, 0, 0];
d_base = [2.5, 0.5, 0, 1, 1, 0.5];

% Desired End-Effector Position
p_desired = [0.7706; -1.2768; 3.0167];
R_desired = [-0.2919 -0.7645 -0.5748;
    0.7645 0.1746 -0.6205;
    0.5748 -0.6205 0.5335];

% Inverse Kinematics with multiple solutions
fk_func = @(q) forward_kinematics_position(q, alpha, a, d_base) - p_desired;
options = optimoptions('fsolve', 'Display', 'off', 'Algorithm', 'trust-region-dogleg');

% Create 10 different initial guesses
initial_guesses = [
    % theta1   theta2   d3      theta4   theta5   theta6
    pi/6,      pi/6,    -0.5,    pi/6,     pi/6,     pi/6;    % Guess 1
    1.0,      0.5,    -0.3,    0.5,     0.5,     0.5;    % Guess 2
    -1.0,    -0.5,    -0.7,   -0.5,    -0.5,    -0.5;    % Guess 3
    0.5,      1.0,    -0.2,    1.0,     1.0,     1.0;    % Guess 4
    -0.5,    -1.0,    -0.8,   -1.0,    -1.0,    -1.0;    % Guess 5
    0.3,     -0.3,    -0.4,    0.3,    -0.3,     0.3;    % Guess 6
    -0.7,     0.7,    -0.6,   -0.7,     0.7,    -0.7;    % Guess 7
    1.5,     -0.8,    -0.1,    0.8,    -0.5,     0.5;    % Guess 8
    -1.2,     0.3,    -0.9,   -0.3,     0.6,    -0.4;    % Guess 9
    0.8,     -1.5,    -0.5,    1.2,    -0.8,     0.7     % Guess 10
    ]';

% Storage for valid solutions
solutions = {};
solution_errors = [];
solution_flags = [];

% Try each initial guess
for i = 1:size(initial_guesses, 2)
    q0 = initial_guesses(:,i);
   
    % Solve IK with current guess
    [q_sol, fval, exitflag] = fsolve(fk_func, q0, options);
   
    % Apply d3 constraint
    q_sol(3) = max(-1, min(0, q_sol(3)));
   
    % Verify solution
    p_reached = forward_kinematics_position(q_sol, alpha, a, d_base);
    error_norm = norm(p_desired - p_reached);
   
    % Check if solution is valid and unique
    if exitflag > 0 && error_norm < 0.1
        is_new = true;
        for j = 1:length(solutions)
            if norm(q_sol - solutions{j}) < 0.2
                is_new = false;
                break;
            end
        end
       
        if is_new
            solutions{end+1} = q_sol;
            solution_errors(end+1) = error_norm;
            solution_flags(end+1) = exitflag;
        end
    end
end

% Display all solutions
if isempty(solutions)
    error('No valid solutions found. Try different initial guesses or desired position.');
else
    fprintf('\n===== Found %d valid solutions =====\n', length(solutions));
    for i = 1:length(solutions)
        q_sol = solutions{i};
        fprintf('\n--- Solution %d (Error: %.4f m, ExitFlag: %d) ---\n', ...
               i, solution_errors(i), solution_flags(i));
        fprintf('theta1 = %.4f rad (%.2f°)\n', q_sol(1), rad2deg(q_sol(1)));
        fprintf('theta2 = %.4f rad (%.2f°)\n', q_sol(2), rad2deg(q_sol(2)));
        fprintf('d3     = %.4f m (constrained to [-1,0])\n', q_sol(3));
        fprintf('theta4 = %.4f rad (%.2f°)\n', q_sol(4), rad2deg(q_sol(4)));
        fprintf('theta5 = %.4f rad (%.2f°)\n', q_sol(5), rad2deg(q_sol(5)));
        fprintf('theta6 = %.4f rad (%.2f°)\n', q_sol(6), rad2deg(q_sol(6)));
    end
end

% Animation of all solutions
figure('Color', 'white', 'Position', [100 100 1200 800]);
colors = lines(length(solutions));

% Determine subplot layout
rows = ceil(length(solutions)/3);
cols = min(3, length(solutions));

for sol_idx = 1:length(solutions)
    q_sol = solutions{sol_idx};
   
    subplot(rows, cols, sol_idx);
    ax = axes('XLim', [-3 3], 'YLim', [-3 3], 'ZLim', [0 5]);
    view(3); grid on;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title(sprintf('Sol %d (Err: %.3f m)', sol_idx, solution_errors(sol_idx)));
    hold on;
   
    plot3(p_desired(1), p_desired(2), p_desired(3), 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
   
    h_links = plot3(0, 0, 0, '-o', 'LineWidth', 2, 'MarkerSize', 5, 'Color', colors(sol_idx,:));
    h_end = plot3(0, 0, 0, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
   
    % Animate
    steps = 30;
    q_start = zeros(6,1);
    Q_traj = zeros(6, steps);
    for i = 1:6
        if i == 3
            Q_traj(i,:) = linspace(max(-1, min(0, q_start(i))), ...
                          max(-1, min(0, q_sol(i))), steps);
        else
            Q_traj(i,:) = linspace(q_start(i), q_sol(i), steps);
        end
    end
   
    for k = 1:steps
        qk = Q_traj(:,k);
        [positions, p_end] = forward_kinematics_all(qk, alpha, a, d_base);
       
        set(h_links, 'XData', positions(1,:), 'YData', positions(2,:), 'ZData', positions(3,:));
        set(h_end, 'XData', p_end(1), 'YData', p_end(2), 'ZData', p_end(3));
        drawnow;
        pause(0.02);
    end
end

% Helper functions (same as before)
function p_end = forward_kinematics_position(q, alpha, a, d_base)
    T = eye(4);
    for i = 1:6
        if i == 3
            d_i = q(3); theta_i = 0;
        else
            d_i = d_base(i); theta_i = q(i);
        end
        alpha_i = alpha(i); a_i = a(i);

        A = [cos(theta_i), -sin(theta_i), 0, a_i;
             sin(theta_i)*cos(alpha_i), cos(theta_i)*cos(alpha_i), -sin(alpha_i), -sin(alpha_i)*d_i;
             sin(theta_i)*sin(alpha_i), cos(theta_i)*sin(alpha_i), cos(alpha_i), cos(alpha_i)*d_i;
             0, 0, 0, 1];
        T = T * A;
    end
    p_end = T(1:3,4);
end

function [positions, p_end] = forward_kinematics_all(q, alpha, a, d_base)
    T = eye(4);
    positions = zeros(3,7);
    for i = 1:6
        if i == 3
            d_i = q(3); theta_i = 0;
        else
            d_i = d_base(i); theta_i = q(i);
        end
        alpha_i = alpha(i); a_i = a(i);

        A = [cos(theta_i), -sin(theta_i), 0, a_i;
             sin(theta_i)*cos(alpha_i), cos(theta_i)*cos(alpha_i), -sin(alpha_i), -sin(alpha_i)*d_i;
             sin(theta_i)*sin(alpha_i), cos(theta_i)*sin(alpha_i), cos(alpha_i), cos(alpha_i)*d_i;
             0, 0, 0, 1];
        T = T * A;
        positions(:,i+1) = T(1:3,4);
    end
    p_end = positions(:,7);
end

