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

% ==== Added: define a third point C and its IK ====
dp2 = [0.15; 0.15; -0.10];                 % you can edit the second leg’s displacement
pC  = pB + dp2;  RC = RA;  TC = [RC, pC; 0 0 0 1];
[qC, solnInfo2] = ik('tool', TC, wts, qB); % warm start from qB
if isstruct(qC), qC = [qC.JointPosition]; qC = qC(:).'; end
ok2 = true;
if isfield(solnInfo2,'ExitFlag'), ok2 = solnInfo2.ExitFlag > 0;
elseif isfield(solnInfo2,'Status'), ok2 = strcmpi(solnInfo2.Status,'success');
end
if ~ok2
    [qC, ~] = ik('tool', TC, wts, zeros(1,6));
    if isstruct(qC), qC = [qC.JointPosition]; qC = qC(:).'; end
end
qC(1)=max(min(qC(1),JLIM.rev(2)),JLIM.rev(1));
qC(2)=max(min(qC(2),JLIM.rev(2)),JLIM.rev(1));
qC(3)=max(min(qC(3),JLIM.pris(2)),JLIM.pris(1));
qC(4)=max(min(qC(4),JLIM.rev(2)),JLIM.rev(1));
qC(5)=max(min(qC(5),JLIM.rev(2)),JLIM.rev(1));
qC(6)=max(min(qC(6),JLIM.rev(2)),JLIM.rev(1));
fprintf('Goal  qC = %s (IK to TC)\n', mat2str(qC,3));



% Time grid + min-jerk scalar
tf = 5; N = 250; t = linspace(0,tf,N);
s  = 10*(t/tf).^3 - 15*(t/tf).^4 + 6*(t/tf).^5;

% ==== Added: split total time into two min-jerk segments (A->B and B->C) ====
tf1 = tf/2;  tf2 = tf/2;
N1  = ceil(N/2); 
N2  = N - N1 + 1;                  % include endpoint once
t1  = linspace(0,tf1,N1);
t2  = linspace(0,tf2,N2);
s1  = 10*(t1/tf1).^3 - 15*(t1/tf1).^4 + 6*(t1/tf1).^5;
s2  = 10*(t2/tf2).^3 - 15*(t2/tf2).^4 + 6*(t2/tf2).^5;
t   = [t1, tf1 + t2(2:end)];       % combined time (size N1+N2-1)



% Method 1) JS-Quintic between qA and qB (zero vel/acc at ends)
q_js_12 = zeros(N1,6);
tau1  = t1/tf1;
for j=1:6
    q_js_12(:,j) = qA(j) + (qB(j)-qA(j))*(10*tau1.^3 - 15*tau1.^4 + 6*tau1.^5);
end
% ==== Added: second JS-Quintic from qB to qC, then concatenate ====
q_js_23 = zeros(N2,6);
tau2 = t2/tf2;
for j=1:6
    q_js_23(:,j) = qB(j) + (qC(j)-qB(j))*(10*tau2.^3 - 15*tau2.^4 + 6*tau2.^5);
end
q_js = [q_js_12; q_js_23(2:end,:)];   % avoid duplicating the mid waypoint



% Method 2) Task Space -Line + sequential IK (straight End to End path)
p_line1 = pA + (pB - pA).*s1;        % 3×N1
p_line2 = pB + (pC - pB).*s2;        % 3×N2
q_ik   = zeros(N1+N2-1,6);
q_seed = qA;
for k = 1:N1
    Tk = [RA, p_line1(:,k); 0 0 0 1];
    [qk, ~] = ik('tool', Tk, wts, q_seed);
    if isstruct(qk), qk = [qk.JointPosition]; qk = qk(:).'; end
    qk(1)=max(min(qk(1),JLIM.rev(2)),JLIM.rev(1));
    qk(2)=max(min(qk(2),JLIM.rev(2)),JLIM.rev(1));
    qk(3)=max(min(qk(3),JLIM.pris(2)),JLIM.pris(1));
    qk(4)=max(min(qk(4),JLIM.rev(2)),JLIM.rev(1));
    qk(5)=max(min(qk(5),JLIM.rev(2)),JLIM.rev(1));
    qk(6)=max(min(qk(6),JLIM.rev(2)),JLIM.rev(1));
    q_ik(k,:) = qk; q_seed = qk;
end
q_seed = q_ik(N1,:);                 % continue from B
for k = 2:N2
    Tk = [RA, p_line2(:,k); 0 0 0 1];
    [qk, ~] = ik('tool', Tk, wts, q_seed);
    if isstruct(qk), qk = [qk.JointPosition]; qk = qk(:).'; end
    qk(1)=max(min(qk(1),JLIM.rev(2)),JLIM.rev(1));
    qk(2)=max(min(qk(2),JLIM.rev(2)),JLIM.rev(1));
    qk(3)=max(min(qk(3),JLIM.pris(2)),JLIM.pris(1));
    qk(4)=max(min(qk(4),JLIM.rev(2)),JLIM.rev(1));
    qk(5)=max(min(qk(5),JLIM.rev(2)),JLIM.rev(1));
    qk(6)=max(min(qk(6),JLIM.rev(2)),JLIM.rev(1));
    q_ik(N1+k-1,:) = qk; q_seed = qk;
end



% Forward kinematics (proper 4×4×N stacks)
TA_js = zeros(4,4,length(t)); TA_ik = zeros(4,4,length(t));
for kk=1:length(t)
    TA_js(:,:,kk) = getTransform(robot,q_js(kk,:),'tool');
    TA_ik(:,:,kk) = getTransform(robot,q_ik(kk,:),'tool');
end
p_js = squeeze(TA_js(1:3,4,:));
p_ik = squeeze(TA_ik(1:3,4,:));

% Pose error metric at final time
poseErr = @(T) norm([ (T(1:3,4)-(pC)); ...
   0.5*(cross(T(1:3,1),RC(:,1))+cross(T(1:3,2),RC(:,2))+cross(T(1:3,3),RC(:,3))) ]);

fprintf('\nFinal task error (||[dp; drot]||):\n');
fprintf('  JS-Quintic : %.3e\n', poseErr(TA_js(:,:,end)));
fprintf('  TS+IK      : %.3e\n', poseErr(TA_ik(:,:,end)));



% Max joint rate (divide by column vector of dt using bsxfun)
dtv = diff(t(:));                 % (Ntot-1)×1
speed_js = bsxfun(@rdivide, diff(q_js), dtv);   % (Ntot-1)×6
speed_ik = bsxfun(@rdivide, diff(q_ik), dtv);
maxRate = @(spd) max(max(abs(spd)));

fprintf('Max joint rate (rad/s or m/s):\n');
fprintf('  JS-Quintic : %.3f\n', maxRate(speed_js));
fprintf('  TS+IK      : %.3f\n', maxRate(speed_ik));


% Plots
figure('Name','Joint Trajectories (All Methods)');
lbl = {'q1','q2','d3','q4','q5','q6'};
for j=1:6
    subplot(3,2,j);
    plot(t, q_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t, q_ik(:,j), 'g--', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel(lbl{j});
    title(sprintf('Joint %d',j));
    if j==1, legend('JS-Quintic','TS+IK','Location','best'); end
end

figure('Name','End-Effector Paths');
plot3(p_js(1,:),p_js(2,:),p_js(3,:),'r-','LineWidth',1.5); hold on;
plot3(p_ik(1,:),p_ik(2,:),p_ik(3,:),'g--','LineWidth',1.5);
plot3([pA(1) pB(1)],[pA(2) pB(2)],[pA(3) pB(3)],'k:','LineWidth',2);   % desired leg 1
plot3([pB(1) pC(1)],[pB(2) pC(2)],[pB(3) pC(3)],'k:','LineWidth',2);   % desired leg 2
grid on; axis equal; xlabel('x'); ylabel('y'); zlabel('z');
legend('JS-Quintic','TS+IK','Desired line (A→B)','Desired line (B→C)','Location','best');
title('End-Effector Cartesian Paths');

%% ===== Per-joint velocity and acceleration plots (two methods) =====
% time vectors for velocity (midpoints) and acceleration (second midpoints)
t_vel = 0.5*(t(1:end-1) + t(2:end));        % length Ntot-1
t_acc = 0.5*(t_vel(1:end-1) + t_vel(2:end));% length Ntot-2

% accelerations via finite-difference of velocities
dtv2  = diff(t_vel(:));                      % (Ntot-2)×1
acc_js = bsxfun(@rdivide, diff(speed_js), dtv2);   % (Ntot-2)×6
acc_ik = bsxfun(@rdivide, diff(speed_ik), dtv2);

% Velocity plots
figure('Name','Joint Velocities (JS-Quintic vs TS+IK)');
for j=1:6
    subplot(3,2,j);
    plot(t_vel, speed_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t_vel, speed_ik(:,j), 'g--', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel([lbl{j} 'dot']);
    title(sprintf('Joint %d Velocity',j));
    if j==1, legend('JS-Quintic','TS+IK','Location','best'); end
end

% Acceleration plots
figure('Name','Joint Accelerations (JS-Quintic vs TS+IK)');
for j=1:6
    subplot(3,2,j);
    plot(t_acc, acc_js(:,j), 'r-', 'LineWidth',1.3); hold on;
    plot(t_acc, acc_ik(:,j), 'g--', 'LineWidth',1.3);
    grid on; xlabel('Time (s)'); ylabel([lbl{j} 'ddot']);
    title(sprintf('Joint %d Acceleration',j));
    if j==1, legend('JS-Quintic','TS+IK','Location','best'); end
end
