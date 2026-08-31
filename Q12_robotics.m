% Q12_torque.m — Time-Optimal Path Parameterization with TORQUE limits
clear; clc; close all; format shortG;

%% ---------------- Robot (MDH) ----------------
alpha = [0,  pi/2, -pi/2, 0,  pi/2, -pi/2];
a     = [0,  0,     0,    0,  0,     0];
d_fix = [2.5, 0.5,  0.0,  1.0,1.0,   0.5];
JLIM  = struct('rev',[-pi,pi], 'pris',[-1,0]);

robot = rigidBodyTree('DataFormat','row','MaxNumBodies',7);
for i = 1:6
    body = rigidBody(sprintf('link%d',i));
    if i==3
        j = rigidBodyJoint(sprintf('jnt%d',i),'prismatic');
        j.JointAxis=[0 0 1];
        setFixedTransform(j,[a(i),alpha(i),0,0],'mdh');
        j.PositionLimits = JLIM.pris; j.HomePosition=-0.5;
    else
        j = rigidBodyJoint(sprintf('jnt%d',i),'revolute');
        setFixedTransform(j,[a(i),alpha(i),d_fix(i),0],'mdh');
        j.PositionLimits = JLIM.rev; j.HomePosition=0;
    end
    body.Joint = j;
    if i==1, addBody(robot,body,robot.BaseName);
    else,    addBody(robot,body,sprintf('link%d',i-1));
    end
end
tool = rigidBody('tool'); addBody(robot,tool,'link6');
robot.Gravity = [0 0 -9.81];

%% ------------- TORQUE LIMITS (EDIT HERE) --------------
% Units: [N·m] for revolute, [N] for prismatic (joint 3)
tau_max = [800; 800; 3000; 500; 500; 500];
tau_min = -tau_max;

% (Optional) very loose velocity ceiling to avoid blowups (not a hard spec)
vmax_soft = [20; 20; 2.0; 20; 20; 20];

%% ------------- Start/Goal pose (as before) -------------
qA = [0.2, 0.2, -0.5, -0.5, 0, 0];
TA = getTransform(robot,qA,'tool');  pA = TA(1:3,4);  RA = TA(1:3,1:3);

dp = [0.25; -0.20; 0.10];
axis_tool = [0 0 1];   theta_deg = 45;
RB = RA * axang2rotm([axis_tool deg2rad(theta_deg)]);
pB = pA + dp;  TB = [RB, pB; 0 0 0 1];

% IK for qB (same pattern as before)
ik  = inverseKinematics('RigidBodyTree',robot);
wts = [1 1 1  1 1 1];
[qB, info] = ik('tool', TB, wts, qA);
if isstruct(qB), qB = [qB.JointPosition]; qB = qB(:).'; end
ok = true;
if isfield(info,'ExitFlag'), ok = info.ExitFlag > 0;
elseif isfield(info,'Status'), ok = strcmpi(info.Status,'success'); end
if ~ok
    [qB, ~] = ik('tool', TB, wts, zeros(1,6));
    if isstruct(qB), qB = [qB.JointPosition]; qB = qB(:).'; end
end
for jj=[1,2,4,5,6], qB(jj)=atan2(sin(qB(jj)),cos(qB(jj))); end
qB(3)=min(max(qB(3),JLIM.pris(1)),JLIM.pris(2));

fprintf('qA = %s\n', mat2str(qA,3));
fprintf('qB (IK) = %s\n', mat2str(qB,3));

%% ------------- Path q(s): line in p, geodesic in R -------------
Np = 1200; s = linspace(0,1,Np).';
p_line = bsxfun(@plus, pA, bsxfun(@times,(pB-pA), s(:).'));  % 3xNp
R_AB  = RA.' * RB;  axang = rotm2axang(R_AB);  u = axang(1:3); th = axang(4);

q_path = zeros(Np,6);
q_seed = qA;
for k=1:Np
    Rk = RA * axang2rotm([u th*s(k)]);
    Tk = [Rk, p_line(:,k); 0 0 0 1];
    [qk, ~] = ik('tool', Tk, wts, q_seed);
    if isstruct(qk), qk = [qk.JointPosition]; qk = qk(:).'; end
    for jj=[1,2,4,5,6], qk(jj)=atan2(sin(qk(jj)),cos(qk(jj))); end
    qk(3)=min(max(qk(3),JLIM.pris(1)),JLIM.pris(2));
    q_path(k,:) = qk; q_seed = qk;
end

%% ------------- Derivatives q'(s), q''(s) -----------------------
dqds  = zeros(Np,6); d2qds = zeros(Np,6);
for j=1:6
    dqds(1,j)  = (q_path(2,j)-q_path(1,j))/(s(2)-s(1));
    dqds(Np,j) = (q_path(Np,j)-q_path(Np-1,j))/(s(Np)-s(Np-1));
    for k=2:Np-1
        dqds(k,j) = (q_path(k+1,j)-q_path(k-1,j))/(s(k+1)-s(k-1));
    end
    d2qds(1,j) = (q_path(3,j)-2*q_path(2,j)+q_path(1,j))/((s(2)-s(1))*(s(3)-s(2)));
    for k=2:Np-1
        d2qds(k,j) = (q_path(k+1,j)-2*q_path(k,j)+q_path(k-1,j))/((s(k)-s(k-1))*(s(k+1)-s(k)));
    end
    d2qds(Np,j)=(q_path(Np,j)-2*q_path(Np-1,j)+q_path(Np-2,j))/((s(Np-1)-s(Np-2))*(s(Np)-s(Np-1)));
end
if exist('sgolayfilt','file')==2
    order=3; win=11;
    for j=1:6
        dqds(:,j)  = sgolayfilt(dqds(:,j), order, win);
        d2qds(:,j) = sgolayfilt(d2qds(:,j),order, win);
    end
end

%% ------------- TOPP with TORQUE bounds -------------------------
epsA = 1e-10;         % small for A_i sign handling
epsq = 1e-12;

% soft velocity ceiling along path (from vmax_soft)
sdot_max_soft = zeros(Np,1);
for k=1:Np
    qp = max(abs(dqds(k,:)).', epsq);
    sdot_max_soft(k) = min(vmax_soft ./ qp);
end

% Forward pass
sdot_f = zeros(Np,1);  sdot_f(1) = 0;
for k=1:Np-1
    sdot = sdot_f(k);
    qk   = q_path(k,:);
    qp   = dqds(k,:).';                  % 6x1
    qpp  = d2qds(k,:).';                 % 6x1
    qdot = (qp*sdot).';                  % 1x6

    M = massMatrix(robot, qk);           % 6x6
    h = velocityProduct(robot, qk, qdot).' + gravityTorque(robot, qk).';  % 6x1

    A = M*qp;                            % 6x1  multiplies sddot
    B = M*(qpp*(sdot^2)) + h;            % 6x1  bias at current sdot

    lb = -inf; ub = +inf;
    for i=1:6
        Ai = A(i); Bi = B(i); tmax=tau_max(i); tmin=tau_min(i);
        if Ai >  epsA
            lb = max(lb, (tmin - Bi)/Ai);
            ub = min(ub, (tmax - Bi)/Ai);
        elseif Ai < -epsA
            lb = max(lb, (tmax - Bi)/Ai);  % note swapped due to negative Ai
            ub = min(ub, (tmin - Bi)/Ai);
        else
            % Ai ~ 0: torque ~ Bi; must be within [tmin,tmax], else infeasible
            if Bi < tmin-1e-9 || Bi > tmax+1e-9
                lb = +inf; ub = -inf;     % infeasible, will clamp sdot growth
            end
        end
    end

    ds   = s(k+1)-s(k);
    ub   = min(ub, +1e6);                % numeric cap
    if ub < -1e-12, ub = -1e-12; end     % avoid negative explosion

    sdot_next = sqrt( max(0, sdot^2 + 2*ub*ds) );
    sdot_f(k+1) = min(sdot_next, sdot_max_soft(k+1));
end

% Backward pass
sdot_b = zeros(Np,1);  sdot_b(Np) = 0;
for k=Np:-1:2
    sdot = sdot_b(k);
    qk   = q_path(k,:);
    qp   = dqds(k,:).';  qpp = d2qds(k,:).';
    qdot = (qp*sdot).';

    M = massMatrix(robot, qk);
    h = velocityProduct(robot, qk, qdot).' + gravityTorque(robot, qk).';

    A = M*qp;
    B = M*(qpp*(sdot^2)) + h;

    lb = -inf; ub = +inf;
    for i=1:6
        Ai = A(i); Bi = B(i); tmax=tau_max(i); tmin=tau_min(i);
        if Ai >  epsA
            lb = max(lb, (tmin - Bi)/Ai);
            ub = min(ub, (tmax - Bi)/Ai);
        elseif Ai < -epsA
            lb = max(lb, (tmax - Bi)/Ai);
            ub = min(ub, (tmin - Bi)/Ai);
        else
            if Bi < tmin-1e-9 || Bi > tmax+1e-9
                lb = +inf; ub = -inf;
            end
        end
    end

    ds = s(k) - s(k-1);
    lb = max(lb, -1e6);                  % numeric cap
    sdot_prev = sqrt( max(0, sdot^2 - 2*lb*ds) );
    sdot_b(k-1) = min(sdot_prev, sdot_max_soft(k-1));
end

% Combine envelopes (min)
sdot = min(sdot_f, sdot_b);

% Time stamps
t = zeros(Np,1);
for k=1:Np-1
    ds = s(k+1)-s(k); den = sdot(k)+sdot(k+1); if den<1e-12, den=1e-12; end
    t(k+1) = t(k) + 2*ds/den;
end
T_total = t(end);

% Reconstruct sddot, qd, qdd, and torques
sddot = zeros(Np,1);
for k=2:Np
    ds = s(k)-s(k-1);
    sddot(k) = (sdot(k)^2 - sdot(k-1)^2)/max(2*ds,1e-12);
end
q_t  = q_path;
qd_t = dqds .* sdot;
qdd_t= d2qds .* (sdot.^2) + dqds .* sddot;

tau_t = zeros(Np,6);
for k=1:Np
    qk = q_t(k,:); qdk = qd_t(k,:); qddk = qdd_t(k,:);
    M = massMatrix(robot, qk);
    h = velocityProduct(robot, qk, qdk).'+ gravityTorque(robot, qk).';
    tau_t(k,:) = (M*qddk.' + h).';
end

% Overshoot report
ov_tau = max(max( max(tau_t - tau_max.', 0), max(tau_min.' - tau_t, 0) ));
fprintf('\nTime-optimal (torque-limited) complete. Total time: %.3f s\n', T_total);
fprintf('Max torque overshoot: %.3e\n', ov_tau);

%% ------------- EE path (for plot) -------------------------------
TA_seq = zeros(4,4,Np);
for k=1:Np, TA_seq(:,:,k)=getTransform(robot,q_t(k,:),'tool'); end
p_seq = squeeze(TA_seq(1:3,4,:));

%% ------------- Plots -------------------------------------------
lbl={'q1','q2','d3','q4','q5','q6'};
figure('Name','Torque-Limited Time-Optimal Trajectory');
subplot(4,1,1); plot(t,q_t,'LineWidth',1.2); grid on; xlabel('t'); ylabel('q'); title('q(t)'); legend(lbl,'Location','eastoutside');
subplot(4,1,2); plot(t,qd_t,'LineWidth',1.2); grid on; xlabel('t'); ylabel('qd'); title('qd(t)');
subplot(4,1,3); plot(t,qdd_t,'LineWidth',1.2); grid on; xlabel('t'); ylabel('qdd'); title('qdd(t)');
subplot(4,1,4); plot(t,tau_t,'LineWidth',1.2); grid on; xlabel('t'); ylabel('\tau'); title('\tau(t) vs limits'); hold on;
for j=1:6
    y=tau_max(j); plot([t(1) t(end)],[ y y],'k:'); plot([t(1) t(end)],[-y -y],'k:');
end

figure('Name','EE Path (A -> B, orientation changes)');
plot3(p_seq(1,:),p_seq(2,:),p_seq(3,:),'b-','LineWidth',1.5); hold on;
plot3([pA(1) pB(1)],[pA(2) pB(2)],[pA(3) pB(3)],'k:','LineWidth',2);
plot3(pA(1),pA(2),pA(3),'go','MarkerFaceColor','g','MarkerSize',7);
plot3(pB(1),pB(2),pB(3),'ro','MarkerFaceColor','r','MarkerSize',7);
grid on; axis equal; xlabel('x'); ylabel('y'); zlabel('z');
legend('Actual EE path','Desired position line','A','B','Location','best');
title(sprintf('Torque-Limited TOPP (T = %.3f s)', T_total));
