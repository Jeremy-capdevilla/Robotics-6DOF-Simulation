% Q11_new.m  
clear; clc; close all; format shortG;

% Robot (MDH) — kinematics only
alpha = [0, pi/2, -pi/2, 0, pi/2, -pi/2];
a     = [0, 0,    0,     0, 0,    0];
d_fix = [2.5, 0.5, 0.0,  1.0, 1.0, 0.5];   
JLIM  = struct('rev',[-pi,pi], 'pris',[-1,0]);

robot = rigidBodyTree('DataFormat','row','MaxNumBodies',7);
for i = 1:6
    body = rigidBody(sprintf('link%d',i));
    if i==3
        j = rigidBodyJoint(sprintf('jnt%d',i),'prismatic');
        j.JointAxis=[0 0 1]; setFixedTransform(j,[a(i),alpha(i),0,0],'mdh');
        j.PositionLimits = JLIM.pris; j.HomePosition=-0.5;
    else
        j = rigidBodyJoint(sprintf('jnt%d',i),'revolute');
        setFixedTransform(j,[a(i),alpha(i),d_fix(i),0],'mdh');
        j.PositionLimits = JLIM.rev; j.HomePosition=0;
    end
    body.Joint=j;
    if i==1, addBody(robot,body,robot.BaseName); else, addBody(robot,body,sprintf('link%d',i-1)); end
end
tool = rigidBody('tool'); addBody(robot,tool,'link6');



% Start/goal task-space poses
qA = [0.2, 0.2, -0.5, -0.5, 0, 0];
TA = getTransform(robot,qA,'tool'); pA = TA(1:3,4); RA = TA(1:3,1:3);

dp = [0.3; -0.20; 0.10];   % displacement
RB = RA;                    
pB = pA + dp; TB = [RB, pB; 0 0 0 1];

ik  = inverseKinematics('RigidBodyTree',robot);
wts = [1 1 1  1 1 1];

% IK to reach TB from qA (2 outputs)
[qB, solnInfo] = ik('tool', TB, wts, qA);
if isstruct(qB), qB = [qB.JointPosition]; qB = qB(:).'; end
ok = true;
if isfield(solnInfo,'ExitFlag'), ok = solnInfo.ExitFlag > 0;
elseif isfield(solnInfo,'Status'), ok = strcmpi(solnInfo.Status,'success');
end
if ~ok
    [qB, ~] = ik('tool', TB, wts, zeros(1,6));
    if isstruct(qB), qB = [qB.JointPosition]; qB = qB(:).'; end
end
% Clamp to limits
qB(1)=max(min(qB(1),JLIM.rev(2)),JLIM.rev(1));
qB(2)=max(min(qB(2),JLIM.rev(2)),JLIM.rev(1));
qB(3)=max(min(qB(3),JLIM.pris(2)),JLIM.pris(1));
qB(4)=max(min(qB(4),JLIM.rev(2)),JLIM.rev(1));
qB(5)=max(min(qB(5),JLIM.rev(2)),JLIM.rev(1));
qB(6)=max(min(qB(6),JLIM.rev(2)),JLIM.rev(1));

fprintf('Start qA = %s\n', mat2str(qA,3));
fprintf('Goal  qB = %s (IK to TB)\n', mat2str(qB,3));



% Time grid + min-jerk scalar
tf = 5; N = 250; t = linspace(0,tf,N);
s  = 10*(t/tf).^3 - 15*(t/tf).^4 + 6*(t/tf).^5;



% Method 1) JS-Quintic between qA and qB (zero vel/acc at ends)
q_js = zeros(N,6);
tau  = t/tf;
for j=1:6
    q_js(:,j) = qA(j) + (qB(j)-qA(j))*(10*tau.^3 - 15*tau.^4 + 6*tau.^5);
end



% Method 2) Task Space -Line + sequential IK (straight End to End path)
p_line = pA + (pB - pA).*s;        % 3×N
q_ik   = zeros(N,6);
q_seed = qA;
for k = 1:N
    Tk = [RA, p_line(:,k); 0 0 0 1];
    [qk, ~] = ik('tool', Tk, wts, q_seed);
    if isstruct(qk), qk = [qk.JointPosition]; qk = qk(:).'; end
    % clamp + warm start
    qk(1)=max(min(qk(1),JLIM.rev(2)),JLIM.rev(1));
    qk(2)=max(min(qk(2),JLIM.rev(2)),JLIM.rev(1));
    qk(3)=max(min(qk(3),JLIM.pris(2)),JLIM.pris(1));
    qk(4)=max(min(qk(4),JLIM.rev(2)),JLIM.rev(1));
    qk(5)=max(min(qk(5),JLIM.rev(2)),JLIM.rev(1));
    qk(6)=max(min(qk(6),JLIM.rev(2)),JLIM.rev(1));
    q_ik(k,:) = qk; q_seed = qk;
end



% -------- Method 3) Resolved-Rate (DLS) along the same line (NEW) --------
Kp_pos = 2.0*eye(3); Kp_rot = 2.0*eye(3);
lambda = 0.05; k_null = 0.5;
q_rr = zeros(N,6); q_rr(1,:)=qA;
for k = 2:N
    qk = q_rr(k-1,:);
    Tcur = getTransform(robot,qk,'tool'); Rc=Tcur(1:3,1:3); pc=Tcur(1:3,4);
    err_rot = 0.5*(cross(Rc(:,1),RA(:,1))+cross(Rc(:,2),RA(:,2))+cross(Rc(:,3),RA(:,3)));
    err_pos = p_line(:,k) - pc;
    v_ff    = (p_line(:,k)-p_line(:,k-1)) / (t(k)-t(k-1));
    twist_des = [Kp_rot*err_rot; Kp_pos*err_pos + v_ff];   % [ω; v]

    Jg    = geometricJacobian(robot,qk,'tool');            % 6×6 [ω; v]
    Jhash = Jg.' / (Jg*Jg.' + (lambda^2)*eye(6));          % DLS pinv
    dq    = (Jhash * twist_des).';                         % 1×6

    % nullspace bias to mid-range
    q_mid = [0,0,mean(JLIM.pris),0,0,0];
    Nproj = eye(6) - Jhash*Jg;
    dq    = dq + (k_null * ((q_mid - qk) * Nproj));

    % integrate + wrap/clamp
    dt = t(k)-t(k-1);
    qn = qk + dq*dt;
    for jj=[1,2,4,5,6], qn(jj)=atan2(sin(qn(jj)),cos(qn(jj))); end
    qn(3)=max(min(qn(3),JLIM.pris(2)),JLIM.pris(1));
    q_rr(k,:) = qn;
end



% Forward kinematics (proper 4×4×N stacks)
TA_js = zeros(4,4,N); TA_ik = zeros(4,4,N); TA_rr = zeros(4,4,N);
for kk=1:N
    TA_js(:,:,kk) = getTransform(robot,q_js(kk,:),'tool');
    TA_ik(:,:,kk) = getTransform(robot,q_ik(kk,:),'tool');
    TA_rr(:,:,kk) = getTransform(robot,q_rr(kk,:),'tool');
end
p_js = squeeze(TA_js(1:3,4,:));
p_ik = squeeze(TA_ik(1:3,4,:));
p_rr = squeeze(TA_rr(1:3,4,:));

% Pose error metric at final time
poseErr = @(T) norm([ (T(1:3,4)-(pB)); ...
   0.5*(cross(T(1:3,1),RB(:,1))+cross(T(1:3,2),RB(:,2))+cross(T(1:3,3),RB(:,3))) ]);

fprintf('\nFinal task error (||[dp; drot]||):\n');
fprintf('  JS-Quintic : %.3e\n', poseErr(TA_js(:,:,end)));
fprintf('  TS+IK      : %.3e\n', poseErr(TA_ik(:,:,end)));
fprintf('  Resolved   : %.3e\n', poseErr(TA_rr(:,:,end)));



% Max joint rate (divide by column vector of dt using bsxfun)
dtv = diff(t(:));                 % (N-1)×1
speed_js = bsxfun(@rdivide, diff(q_js), dtv);   % (N-1)×6
speed_ik = bsxfun(@rdivide, diff(q_ik), dtv);
speed_rr = bsxfun(@rdivide, diff(q_rr), dtv);
maxRate = @(spd) max(max(abs(spd)));

fprintf('Max joint rate (rad/s or m/s):\n');
fprintf('  JS-Quintic : %.3f\n', maxRate(speed_js));
fprintf('  TS+IK      : %.3f\n', maxRate(speed_ik));
fprintf('  Resolved   : %.3f\n', maxRate(speed_rr));



% Plots
figure('Name','Joint Trajectories (All Methods)');
lbl = {'q1','q2','d3','q4','q5','q6'};
for j=1:6
    subplot(3,2,j);
    plot(t, q_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t, q_ik(:,j), 'g--', 'LineWidth',1.3);
    plot(t, q_rr(:,j), 'b-.', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel(lbl{j});
    title(sprintf('Joint %d',j));
    if j==1, legend('JS-Quintic','TS+IK','Resolved-Rate','Location','best'); end
end

figure('Name','End-Effector Paths');
plot3(p_js(1,:),p_js(2,:),p_js(3,:),'r-','LineWidth',1.5); hold on;
plot3(p_ik(1,:),p_ik(2,:),p_ik(3,:),'g--','LineWidth',1.5);
plot3(p_rr(1,:),p_rr(2,:),p_rr(3,:),'b-.','LineWidth',1.5);
plot3([pA(1) pB(1)],[pA(2) pB(2)],[pA(3) pB(3)],'k:','LineWidth',2);
grid on; axis equal; xlabel('x'); ylabel('y'); zlabel('z');
legend('JS-Quintic','TS+IK','Resolved-Rate','Desired line','Location','best');
title('End-Effector Cartesian Paths');

%% ===== Per-joint velocity and acceleration plots (three methods) =====
t_vel = 0.5*(t(1:end-1) + t(2:end));        
t_acc = 0.5*(t_vel(1:end-1) + t_vel(2:end));
dtv2  = diff(t_vel(:));
acc_js = bsxfun(@rdivide, diff(speed_js), dtv2);
acc_ik = bsxfun(@rdivide, diff(speed_ik), dtv2);
acc_rr = bsxfun(@rdivide, diff(speed_rr), dtv2);

figure('Name','Joint Velocities (All Methods)');
for j=1:6
    subplot(3,2,j);
    plot(t_vel, speed_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t_vel, speed_ik(:,j), 'g--', 'LineWidth',1.3);
    plot(t_vel, speed_rr(:,j), 'b-.', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel([lbl{j} 'dot']);
    title(sprintf('Joint %d Velocity',j));
    if j==1, legend('JS-Quintic','TS+IK','Resolved-Rate','Location','best'); end
end

figure('Name','Joint Accelerations (All Methods)');
for j=1:6
    subplot(3,2,j);
    plot(t_acc, acc_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t_acc, acc_ik(:,j), 'g--', 'LineWidth',1.3);
    plot(t_acc, acc_rr(:,j), 'b-.', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel([lbl{j} 'ddot']);
    title(sprintf('Joint %d Acceleration',j));
    if j==1, legend('JS-Quintic','TS+IK','Resolved-Rate','Location','best'); end
end
