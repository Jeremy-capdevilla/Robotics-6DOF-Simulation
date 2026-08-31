clc; clear;

%% ====== Provided Rotation and Position Matrices ======
R_matrices = cell(1, 6);
R_matrices{1} = eye(3);
R_matrices{2} = [1 0 0; 0 0 1; 0 -1 0];
R_matrices{3} = [1 0 0; 0 0 -1; 0 1 0];
R_matrices{4} = eye(3);
R_matrices{5} = [1 0 0; 0 0 1; 0 -1 0];
R_matrices{6} = [1 0 0; 0 0 -1; 0 1 0];

P_vectors = cell(1, 6);
P_vectors{1} = [0; 0; 2.5];
P_vectors{2} = [0; -0.5; 0];
P_vectors{3} = [0; 0; 0];
P_vectors{4} = [0; 0; 1];
P_vectors{5} = [0; -1; 0];
P_vectors{6} = [0; 0.5; 0];

joint_types = [0, 0, 1, 0, 0, 0];
q_dot_num = [0.1; 0.2; 0.05; 0.1; -0.05; 0.2];
syms q_dot1 q_dot2 q_dot3 q_dot4 q_dot5 q_dot6
q_dot_sym = [q_dot1; q_dot2; q_dot3; q_dot4; q_dot5; q_dot6];
R6_0 = eye(3);

%% ====== Compute symbolic and numerical local velocities and Jacobian ======
[omega_local_sym, v_local_sym, omega_local_num, v_local_num, J] = compute_velocities(R_matrices, P_vectors, joint_types, q_dot_sym, q_dot_num);

%% ====== Compute v6_0 and w6_0 using R6_0 ======
v6_6_sym = v_local_sym(:,end);
w6_6_sym = omega_local_sym(:,end);
v6_6_num = v_local_num(:,end);
w6_6_num = omega_local_num(:,end);

T = [R6_0 zeros(3); zeros(3) R6_0];
end_effector_sym = [v6_6_sym; w6_6_sym];
end_effector_num = [v6_6_num; w6_6_num];
result_sym = T * end_effector_sym;
result_num = T * end_effector_num;
v6_0_sym = result_sym(1:3);
w6_0_sym = result_sym(4:6);
v6_0_num = result_num(1:3);
w6_0_num = result_num(4:6);

%% ====== Display results ======
disp('=== Symbolic Local Velocities ===');
disp('Symbolic Angular velocities omega of each joint frame (local frame):');
for i = 2:length(omega_local_sym)
    fprintf('omega_%d_local = \n', i-1);
    disp(omega_local_sym(:,i));
end

disp('Symbolic Linear velocities v of each joint frame (local frame):');
for i = 2:length(v_local_sym)
    fprintf('v_%d_local = \n', i-1);
    disp(v_local_sym(:,i));
end

disp('=== Numerical Local Velocities ===');
disp('Numerical Angular velocities omega of each joint frame (local frame) (rad/s):');
for i = 2:length(omega_local_num)
    fprintf('omega_%d_local = [%.4f, %.4f, %.4f]\n', i-1, omega_local_num(1,i), omega_local_num(2,i), omega_local_num(3,i));
end

disp('Numerical Linear velocities v of each joint frame (local frame) (m/s):');
for i = 2:length(v_local_num)
    fprintf('v_%d_local = [%.4f, %.4f, %.4f]\n', i-1, v_local_num(1,i), v_local_num(2,i), v_local_num(3,i));
end

disp('=== Transformation Using R6_0 ===');
disp('Formula: [v6_0; w6_0] = [R6_0 0; 0 R6_0] [v6_6; w6_6]');
disp('Since R6_0 = eye(3), [v6_0; w6_0] = [v6_6; w6_6]');
disp('Symbolic v6_0:');
disp(v6_0_sym);
disp('Symbolic w6_0:');
disp(w6_0_sym);
disp('Numerical v6_0 (m/s):');
disp(v6_0_num);
disp('Numerical w6_0 (rad/s):');
disp(w6_0_num);

disp('Basic Jacobian matrix J (symbolic):');
disp(J);

%% ====== Functions ======
function [omega_local_sym, v_local_sym, omega_local_num, v_local_num, J] = compute_velocities(R_matrices, P_vectors, joint_types, q_dot_sym, q_dot_num)
    n = length(R_matrices);
    R_matrices_sym = cell(1, n);
    P_vectors_sym = cell(1, n);
    for i = 1:n
        R_matrices_sym{i} = sym(R_matrices{i});
        P_vectors_sym{i} = sym(P_vectors{i});
    end
    
    omega_local_sym = sym(zeros(3, n+1));
    v_local_sym = sym(zeros(3, n+1));
    omega_local_sym(:,1) = [0; 0; 0];
    v_local_sym(:,1) = [0; 0; 0];
    
    omega_local_num = zeros(3, n+1);
    v_local_num = zeros(3, n+1);
    omega_local_num(:,1) = [0; 0; 0];
    v_local_num(:,1) = [0; 0; 0];
    
    for i = 1:n
        R_i_i_minus_1_sym = R_matrices_sym{i};
        p_i_i_minus_1_sym = P_vectors_sym{i};
        R_i_i_minus_1_num = R_matrices{i};
        p_i_i_minus_1_num = P_vectors{i};
        
        omega_prev_sym = omega_local_sym(:,i);
        S_omega_sym = [0, -omega_prev_sym(3), omega_prev_sym(2); 
                       omega_prev_sym(3), 0, -omega_prev_sym(1); 
                       -omega_prev_sym(2), omega_prev_sym(1), 0];
        
        omega_prev_num = omega_local_num(:,i);
        S_omega_num = [0, -omega_prev_num(3), omega_prev_num(2); 
                       omega_prev_num(3), 0, -omega_prev_num(1); 
                       -omega_prev_num(2), omega_prev_num(1), 0];
        
        if i == n % Last link (Revolute)
            omega_local_sym(:,i+1) = R_i_i_minus_1_sym * omega_local_sym(:,i) + [0; 0; q_dot_sym(i)];
            v_local_sym(:,i+1) = R_i_i_minus_1_sym * (v_local_sym(:,i) + S_omega_sym * p_i_i_minus_1_sym);
            
            omega_local_num(:,i+1) = R_i_i_minus_1_num * omega_local_num(:,i) + [0; 0; q_dot_num(i)];
            v_local_num(:,i+1) = R_i_i_minus_1_num * (v_local_num(:,i) + S_omega_num * p_i_i_minus_1_num);
        elseif joint_types(i) == 0 % Revolute
            omega_local_sym(:,i+1) = R_i_i_minus_1_sym * omega_local_sym(:,i) + [0; 0; q_dot_sym(i)];
            v_local_sym(:,i+1) = R_i_i_minus_1_sym * (v_local_sym(:,i) + S_omega_sym * p_i_i_minus_1_sym);
            
            omega_local_num(:,i+1) = R_i_i_minus_1_num * omega_local_num(:,i) + [0; 0; q_dot_num(i)];
            v_local_num(:,i+1) = R_i_i_minus_1_num * (v_local_num(:,i) + S_omega_num * p_i_i_minus_1_num);
        else % Prismatic
            omega_local_sym(:,i+1) = R_i_i_minus_1_sym * omega_local_sym(:,i);
            v_local_sym(:,i+1) = R_i_i_minus_1_sym * (v_local_sym(:,i) + S_omega_sym * p_i_i_minus_1_sym) + [0; 0; q_dot_sym(i)];
            
            omega_local_num(:,i+1) = R_i_i_minus_1_num * omega_local_num(:,i);
            v_local_num(:,i+1) = R_i_i_minus_1_num * (v_local_num(:,i) + S_omega_num * p_i_i_minus_1_num) + [0; 0; q_dot_num(i)];
        end
        omega_local_sym(:,i+1) = simplify(omega_local_sym(:,i+1));
        v_local_sym(:,i+1) = simplify(v_local_sym(:,i+1));
    end
    
    v6_6 = v_local_sym(:,end);
    w6_6 = omega_local_sym(:,end);
    end_effector_velocity = [v6_6; w6_6];
    J = sym(zeros(6, n));
    for j = 1:n
        for k = 1:6
            J(k,j) = simplify(diff(end_effector_velocity(k), q_dot_sym(j)));
        end
    end
end
