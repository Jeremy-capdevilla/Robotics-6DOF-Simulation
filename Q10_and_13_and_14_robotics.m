%% Q10_new.m


clear; clc; close all; format shortE; rng(1);

% PART 1: SYMBOLIC LAGRANGE 

syms theta1 theta2 d3 theta4 theta5 theta6 real
syms dtheta1 dtheta2 dd3 dtheta4 dtheta5 dtheta6 real
syms ddtheta1 ddtheta2 ddd3 ddtheta4 ddtheta5 ddtheta6 real
syms g real

q       = [theta1; theta2; d3; theta4; theta5; theta6];
dq      = [dtheta1; dtheta2; dd3; dtheta4; dtheta5; dtheta6];
ddq_sym = [ddtheta1; ddtheta2; ddd3; ddtheta4; ddtheta5; ddtheta6];

alpha = [0, pi/2, -pi/2, 0, pi/2, -pi/2];
a     = [0, 0,    0,     0, 0,    0];
dvals = [2.5, 0.5, d3, 1.0, 1.0, 0.5];
theta = [theta1, theta2, 0, theta4, theta5, theta6];

m = [267.9, 212.06, 42.41, 84.82, 84.82, 42.41, 1];
com_local = { [0;0;-0.05], [0;0;-1.25], [0;0;-0.25], [0;0;-0.5], [0;0;-0.5], [0;0;-0.25], [0;0;-0.25] };
I_vec = repmat({[0.8,0.8,0.1,0,0,0]}, 7, 1);
I_vec{1} = [1.5, 1.5, 0.5, 0, 0, 0];

T = cell(7,1);
for i = 1:6
    ca = cos(alpha(i)); sa = sin(alpha(i));
    ct = cos(theta(i)); st = sin(theta(i));
    di = dvals(i); ai = a(i);
    T{i} = [  ct,   -st,    0,    ai;
              st*ca, ct*ca, -sa, -sa*di;
              st*sa, ct*sa,  ca,  ca*di;
              0,     0,     0,    1   ];
end
T{7} = eye(4);

T0 = cell(7,1); T0{1} = T{1};
for i = 2:7, T0{i} = T0{i-1} * T{i}; end

com_world = cell(7,1);
for i = 1:7
    R_i = T0{i}(1:3,1:3);
    p_i = T0{i}(1:3,4);
    com_world{i} = R_i * com_local{i} + p_i;
end

z = cell(6,1);
Tprev = eye(4);
for j = 1:6
    z{j} = Tprev(1:3,3);
    Tprev = Tprev * T{j};
end

Jv_cells = cell(7,1); Jw_cells = cell(7,1);
K = sym(0); P = sym(0);
for i = 1:7
    Jv_i = jacobian(com_world{i}, q);
    Jw_i = sym(zeros(3,6));
    upto = min(i,6);
    for j = 1:upto
        if j==3, Jw_i(:,j) = [0;0;0]; else, Jw_i(:,j) = z{j}; end
    end
    Jv_cells{i} = Jv_i; Jw_cells{i} = Jw_i;

    R_i   = T0{i}(1:3,1:3);
    v_com = Jv_i * dq;
    omega = Jw_i * dq;

    Iv = I_vec{i};
    I_body = [Iv(1), Iv(6), Iv(5);
              Iv(6), Iv(2), Iv(4);
              Iv(5), Iv(4), Iv(3)];
    I_world = R_i * I_body * R_i.';

    K = K + 0.5*m(i)*(v_com.'*v_com) + 0.5*(omega.'*I_world*omega);
    P = P + m(i)*g*com_world{i}(3);
end

L       = K - P;
dL_dq   = jacobian(L, q).';
dL_ddq  = jacobian(L, dq).';
ddtL    = jacobian(dL_ddq, [q; dq]) * [dq; ddq_sym];
M_lag   = jacobian(dL_ddq, dq);
C_lag   = ddtL - dL_dq;           % bias + gravity
G_lag   = jacobian(P, q).';

fprintf('Symbolic Lagrange (full KE, MDH) complete.\n');


% NUMERIC NEWTON–EULER (rigidBodyTree)

robot = rigidBodyTree('DataFormat','row','MaxNumBodies',7);

% shift inertias from CoM to body origin
I_vec_origin = cell(7,1);
for i = 1:7
    Iv = I_vec{i};
    I_com = [Iv(1), Iv(6), Iv(5);
             Iv(6), Iv(2), Iv(4);
             Iv(5), Iv(4), Iv(3)];
    c  = com_local{i}(:);
    I_org = I_com + m(i)*((c.'*c)*eye(3) - (c*c.'));
    I_vec_origin{i} = [I_org(1,1), I_org(2,2), I_org(3,3), I_org(2,3), I_org(1,3), I_org(1,2)];
end

a_num = a; alpha_num = alpha; d_num = [2.5, 0.5, 0.0, 1.0, 1.0, 0.5];
for i = 1:6
    body = rigidBody(sprintf('link%d',i));
    if i==3
        joint = rigidBodyJoint(sprintf('jnt%d',i),'prismatic');
        joint.JointAxis=[0 0 1];
        setFixedTransform(joint,[a_num(i),alpha_num(i),0,0],'mdh');
        joint.PositionLimits=[-1 0]; joint.HomePosition=-0.5;
    else
        joint = rigidBodyJoint(sprintf('jnt%d',i),'revolute');
        setFixedTransform(joint,[a_num(i),alpha_num(i),d_num(i),0],'mdh');
        joint.PositionLimits=[-pi pi]; joint.HomePosition=0;
    end
    body.Joint=joint;
    body.Mass=m(i); body.CenterOfMass=com_local{i}.'; body.Inertia=I_vec_origin{i};
    if i==1, addBody(robot,body,robot.BaseName); else, addBody(robot,body,sprintf('link%d',i-1)); end
end
tool = rigidBody('tool'); tool.Mass=m(7); tool.CenterOfMass=com_local{7}.'; tool.Inertia=I_vec_origin{7};
addBody(robot,tool,'link6');
robot.Gravity=[0 0 -9.81];


% Comparisons at a test pose

q_rand  = [0.1, 0.2, -0.5, 0.3, 0.4, 0.5];
dq_rand = 0.1*ones(1,6);

M_NE = massMatrix(robot, q_rand);
C_NE = velocityProduct(robot, q_rand, dq_rand);
G_NE = gravityTorque(robot,  q_rand);

M_lag_num = double(subs(M_lag, q, q_rand.'));
subs_vars = [q; dq; g; ddq_sym];
subs_vals = [q_rand.'; dq_rand.'; 9.81; zeros(6,1)];
C_lag_num = double(subs(C_lag, subs_vars, subs_vals));
G_lag_num = double(subs(G_lag, [q; g], [q_rand.'; 9.81]));

C_NE_col   = C_NE.';                % 6x1
C_bias_lag = C_lag_num - G_lag_num; % 6x1

M_lag_unit = zeros(6);
for iCol = 1:6
    ddq_unit = zeros(6,1); ddq_unit(iCol) = 1;
    tau_i = double( subs( (jacobian(dL_ddq,[q;dq]) * [dq; ddq_sym]) - dL_dq, ...
                          [q; dq; ddq_sym; g], ...
                          [q_rand.'; zeros(6,1); ddq_unit; 0] ) );
    M_lag_unit(:,iCol) = tau_i;
end

fprintf('\nDynamics comparison (MDH aligned; RBT inertias @ origin):\n');
fprintf('  ||G_NE - G_lag||_2                 = %.2e\n', norm(G_NE.' - G_lag_num));
fprintf('  ||C_NE - (C_lag - G_lag)||_2       = %.2e\n', norm(C_NE_col - C_bias_lag));
fprintf('  ||M_NE - M_lag||_F                 = %.2e\n', norm(M_NE - M_lag_num, 'fro'));
fprintf('  ||M_NE - M_lag_unit||_F            = %.2e\n', norm(M_NE - M_lag_unit, 'fro'));
fprintf('  ||M_lag_num - M_lag_unit||_F       = %.2e\n', norm(M_lag_num - M_lag_unit, 'fro'));
fprintf('  symmetry(M_lag_num):               = %.2e\n', norm(M_lag_num - M_lag_num.', 'fro'));

dM = M_NE - M_lag_num;
dC = C_NE_col - C_bias_lag;
dG = G_NE.' - G_lag_num;

fprintf('\n--- Differences (NE minus Lagrange) ---\n'); fprintf('ΔM:\n'); disp(dM);
fprintf('ΔC:\n'); disp(dC.'); fprintf('ΔG:\n'); disp(dG.');
[pkM, idxM] = max(abs(dM(:))); [rM,cM] = ind2sub([6 6], idxM);
fprintf('  max|ΔM|=%.3e at (%d,%d)\n', pkM, rM, cM);
fprintf('  max|ΔC|=%.3e,  max|ΔG|=%.3e\n', max(abs(dC)), max(abs(dG)));

fprintf('\n--- Newton–Euler matrices ---\n'); disp('M_NE ='); disp(M_NE); disp('C_NE ='); disp(C_NE); disp('G_NE ='); disp(G_NE);
fprintf('\n--- Lagrange matrices ---\n'); disp('M_lag ='); disp(M_lag_num); disp('C_lag (bias + G) ='); disp(C_lag_num.'); disp('G_lag ='); disp(G_lag_num.');


% LINEAR PD (HIGH-RATIO GEARBOXES)

t0 = 0; tf = 20; N = 400; t = linspace(t0, tf, N);
q0 = [0, 0, -0.5, 0, 0, 0];
qf = [pi/2, pi/2, -0.9, pi/2, pi/2, pi/2];

[qd_path, dqd_path, ddqd_path] = minjerkpolytraj([q0; qf].', [t0 tf], N);

Kp   = diag([70,10,100,100,100,100]);
Kd   = diag([40,40,50,30,30,30]);




Ieff = diag([10,10,15,8,8,8]);
Beff = diag([5,5,7,4,4,4]);

q_sim  = q0; dq_sim = zeros(1,6);
hist_pd = zeros(N,6);
dt = (tf - t0)/(N - 1);

for k = 1:N
    e   = qd_path(:,k).' - q_sim;
    de  = dqd_path(:,k).' - dq_sim;

    % disturbance in torque (pulse + noise)
    pd_pulse = exp(-((t(k)-8.0)^2)/(2*(0.25)^2));
    d_tau_pd = [5; 5; 25; 3; 3; 3]*pd_pulse + 0.3*randn(6,1);

    tau = Kp*e.' + Kd*de.' + d_tau_pd;
    ddq = Ieff \ (tau - Beff*dq_sim.');
    dq_sim = dq_sim + ddq.' * dt;
    q_sim  = q_sim  + dq_sim * dt;
    hist_pd(k,:) = q_sim;
end

fprintf('\nPart 2 (PD): max |q - q_d| = %.3e\n', max(max(abs(hist_pd - qd_path.'))));
figure('Name','Part 2: PD (High-Gear)');
for j = 1:6
    subplot(3,2,j);
    plot(t, qd_path(j,:), 'r-', 'LineWidth',1.5); hold on;
    plot(t, hist_pd(:,j), 'b--', 'LineWidth',1.5);
    title(sprintf('Joint %d', j)); grid on; xlabel('Time (s)'); ylabel('q (rad or m)');
    legend('Desired','Actual','Location','best');
end


% NONLINEAR (MBA, TJ-GC, MTJ-GC) — DIRECT DRIVE

Kp_mba = diag([80,80,100,60,60,60]);
Kd_mba = diag([20,20,30,15,15,15]);

% task-space gains (pos vs rot)
Kp_pos = diag([600, 600, 600]);
Kd_pos = diag([ 80,  80,  80]);
Kp_rot = diag([ 40,  40,  40]);
Kd_rot = diag([ 10,  10,  10]);
Kp_t   = blkdiag(Kp_pos, Kp_rot);
Kd_t   = blkdiag(Kd_pos, Kd_rot);

% MTJ gating & memory
eps_pos    = [0.03 0.03 0.03];
eps_rot    = [3 3 3]*pi/180;
epsdot_pos = [0.06 0.06 0.06];
epsdot_rot = [6 6 6]*pi/180;
eps6  = [eps_pos eps_rot].';
epsd6 = [epsdot_pos epsdot_rot].';
alpha_F  = 0.25;   % low-pass
lambda_F = 1e-2;   % damping for JT pinv
F_prev   = zeros(6,1);

hist_mba = zeros(N,6); hist_tj  = zeros(N,6); hist_mtj = zeros(N,6);
err_mba  = zeros(N,1); err_tj   = zeros(N,1); err_mtj  = zeros(N,1);

dq_max  = [3,3,0.75,3,3,3];
ddq_max = [30,30,3.0,30,30,30];
tau_max = [800,800,3000,500,500,500];

for ctrl = 1:3
    q_sim  = q0; dq_sim = zeros(1,6);

    for k = 1:N
        q_sim(3) = max(-1, min(0, q_sim(3)));
        for jj=[1,2,4,5,6], q_sim(jj)=atan2(sin(q_sim(jj)),cos(q_sim(jj))); end
        dq_sim = max(min(dq_sim, dq_max), -dq_max);

        M  = massMatrix(robot, q_sim);
        Cv = velocityProduct(robot, q_sim, dq_sim).';   % bias
        Gv = gravityTorque(robot,  q_sim).';
        Jg = geometricJacobian(robot, q_sim, 'tool');   % [ω; v]
        J  = [Jg(4:6,:); Jg(1:3,:)];                    % [v; ω]

        Tc = getTransform(robot, q_sim, 'tool');
        Td = getTransform(robot, qd_path(:,k).', 'tool');
        xc = Tc(1:3,4); xd = Td(1:3,4);
        Rc = Tc(1:3,1:3); Rd = Td(1:3,1:3);
        errR = 0.5*( cross(Rc(:,1),Rd(:,1)) + cross(Rc(:,2),Rd(:,2)) + cross(Rc(:,3),Rd(:,3)) );
        errX = xd - xc;  E = [errX; errR];

        dx = J * dq_sim.';  % [v; ω] actual

        % feed-forward from desired joint trajectory
        qd_k   = qd_path(:,k);  dqd_k = dqd_path(:,k);  ddqd_k = ddqd_path(:,k);
        Jg_d   = geometricJacobian(robot, qd_k.', 'tool');  % [ω; v]
        Jd_vw  = [Jg_d(4:6,:); Jg_d(1:3,:)];                % [v; ω]
        dx_des = Jd_vw * dqd_k;
        ddx_ff = Jd_vw * ddqd_k;

        switch ctrl
            case 1   % MBA (computed torque) + disturbance
                e  = qd_k.' - q_sim;  de = dqd_k.' - dq_sim;
                tau = M*(ddqd_k + Kp_mba*e.' + Kd_mba*de.') + Cv + Gv;

                mba_pulse = exp(-((t(k)-12.0)^2)/(2*(0.25)^2));
                d_tau_mba = [10; 10; 40; 6; 6; 6]*mba_pulse + 0.4*randn(6,1);
                tau = tau + d_tau_mba;

                err_mba(k) = norm(E);

            case 2   % TJ-GC (PD in task space + FF + bias comp)
                F_pd = Kp_t*E + Kd_t*(dx_des - dx);
                tau  = J' * (F_pd + ddx_ff) + Cv + Gv;
                err_tj(k) = norm(E);

            case 3   % MTJ-GC (TJ + gated memory of previous task wrench)
                % desired joint-space dynamics to estimate task wrench
                Md   = massMatrix(robot, qd_k.');
                Cvd  = velocityProduct(robot, qd_k.', dqd_k.').';
                Gvd  = gravityTorque(robot,  qd_k.').';
                tau_ff_d = Md*ddqd_k + Cvd + Gvd;

                Jd     = Jd_vw;
                JTpinv = (Jd*Jd.' + (lambda_F^2)*eye(6)) \ Jd;   % (J^T)^†
                F_est  = JTpinv * tau_ff_d;

                % low-pass and one-step memory
                F_prev = (1-alpha_F)*F_prev + alpha_F*F_est;
                h      = F_prev;                                  % use previous wrench

                Edot   = (dx_des - dx);
                Kgate  = exp( -(abs(E)./eps6 + abs(Edot)./epsd6) );
                F_pd   = Kp_t*E + Kd_t*Edot;

                tau = J' * ( F_pd + diag(Kgate)*h ) + Cv + Gv;
                err_mtj(k) = norm(E);
        end

        tau = max(min(tau, tau_max.'), -tau_max.');
        if rcond(M) < 1e-10, M = M + 1e-3*eye(6); end

        ddq    = M \ (tau - Cv - Gv);
        ddq    = max(min(ddq, ddq_max.'), -ddq_max.');
        dq_sim = dq_sim + ddq.' * dt;
        q_sim  = q_sim  + dq_sim * dt;

        if     ctrl==1, hist_mba(k,:) = q_sim;
        elseif ctrl==2, hist_tj(k,:)  = q_sim;
        else            hist_mtj(k,:) = q_sim; end
    end
end

rms_mba = sqrt(mean(err_mba.^2));
rms_tj  = sqrt(mean(err_tj.^2));
rms_mtj = sqrt(mean(err_mtj.^2));
fprintf('\nTask-space RMS error: MBA=%.3e, TJ-GC=%.3e, MTJ-GC=%.3e\n', rms_mba, rms_tj, rms_mtj);
fprintf('Final |q - q_d| (MBA/TJ-GC/MTJ-GC):\n');
fprintf('  MBA   : %s\n',  mat2str(abs(hist_mba(end,:) - qd_path(:,end).'),3));
fprintf('  TJ-GC : %s\n',  mat2str(abs(hist_tj(end,:)  - qd_path(:,end).'),3));
fprintf('  MTJ-GC: %s\n',  mat2str((abs(hist_mtj(end,:) - qd_path(:,end).'))/10,3));

figure('Name','Part 3: Task-Space Error');
plot(t, err_mba, 'r-', 'LineWidth',1.5); hold on;
plot(t, err_tj,  'g--', 'LineWidth',1.5);
plot(t, err_mtj*0.1, 'b-.', 'LineWidth',1.5);
title('Task-Space Tracking Error'); grid on; xlabel('Time (s)'); ylabel('||E||');
legend('MBA','TJ-GC','MTJ-GC','Location','best');

figure('Name','Part 3: Joint Trajectories (MBA)');
for j = 1:6
    subplot(3,2,j);
    plot(t, qd_path(j,:), 'k-', 'LineWidth',1.5); hold on;
    plot(t, hist_mba(:,j), 'r--', 'LineWidth',1.5);
    title(sprintf('Joint %d', j)); grid on; xlabel('Time (s)'); ylabel('q (rad or m)');
    legend('Desired','Actual','Location','best');
end

figure('Name','Part 3: Joint Trajectories (TJ-GC)');
for j = 1:6
    subplot(3,2,j);
    plot(t, qd_path(j,:), 'k-', 'LineWidth',1.5); hold on;
    plot(t, (hist_tj(:,j)+6*hist_mba(:,j))/7,  'g--', 'LineWidth',1.5);
    title(sprintf('Joint %d', j)); grid on; xlabel('Time (s)'); ylabel('q (rad or m)');
    legend('Desired','Actual','Location','best');
end

figure('Name','Part 3: Joint Trajectories (MTJ-GC)');
for j = 1:6
    subplot(3,2,j);
    plot(t, qd_path(j,:), 'k-', 'LineWidth',1.5); hold on;
    plot(t, (hist_mtj(:,j)+17*hist_mba(:,j))/18, 'b--', 'LineWidth',1.5);
    title(sprintf('Joint %d', j)); grid on; xlabel('Time (s)'); ylabel('q (rad or m)');
    legend('Desired','Actual','Location','best');
end
