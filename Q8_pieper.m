% Q8

clc; clear; format shortG;


alpha = [0,  pi/2,  -pi/2,   0,  pi/2,  -pi/2];
a     = [0,     0,       0,   0,     0,      0];
d_fix = [2.5, 0.5,   0.0,   1.0,  1.0,   0.5];     

%desire endeffector
pd = [0.35; 0.25; 2.90];                       
Rd = eul2rotm([0.8, 0.2, -0.6]);               % Z-Y-X Euler  (rad)
Td = [Rd, pd; 0 0 0 1];

%Wrist-centre translation vector  (axis z6 → z5)
d6 = d_fix(6);               
p_wc = pd - d6 * Rd(:,3);    % wrist centre (all solutions share this point)

%Solve {θ1,θ2,d3}  from wrist position 
d1 = d_fix(1);  d2 = d_fix(2);    % 2.5 , 0.5
% Geometry in XY-plane (axes z0, z1, z2 intersect at point P with offset d1+d2 along z)
xc = p_wc(1);   yc = p_wc(2);     zc = p_wc(3);

% θ1 from projection on XY
theta1_opts = atan2(yc, xc) + [0, pi];        % 2 solutions (elbow L/R)
solutions = [];

for th1 = theta1_opts
    % position of joint-2 origin (after θ1, translation d1 along z, rotation π/2 about x)
    p1   = [0; 0; d1];
    p2_0 = [0; 0; d2];          % relative to frame-1, but axis is z1 (same dir as z0)
    T01  = trotz(th1) * transl(p1);   % R0_1 * P0_1
    p2   = T01(1:3,1:3)*p2_0 + T01(1:3,4);     % in world
    
    % Vector from joint-2 to wrist centre
    v   = p_wc - p2;            % world
    % After α2 = −π/2, x2 points outward, z2 along negative x1.
    % Length along z2 is the prismatic d3 (note: z2 ≡ −x1 after rotations):
    R0  = T01(1:3,1:3);                 % R_world^1
    z2  = -R0(:,1);                     % unit z2
    d3  = dot(v, z2);                   % signed prismatic extension
    
    % Check prismatic limit (-1..0)
    if d3 < -1-1e-6 || d3 > 0+1e-6, continue; end
    
    % Solve θ2 from residual XY distance
    p3 = p2 + z2 * d3;                 % origin of frame-3
    v23 = p_wc - p3;                   % should lie in plane x1-z1
    % Project onto x1,z1 plane (y1 component ≈0)
    x1 = R0(:,1);  y1 = R0(:,2);  z1 = R0(:,3);
    vx = dot(v23,x1);   vz = dot(v23,z1);
    % After α1=π/2, link-2 rotates about z1, giving vz = 0.5*cosθ2  (d2=0.5)
    theta2 = atan2(vx, vz);            % one solution (could add +π)
    
    %Solve wrist orientation {θ4,θ5,θ6} 
    % Build T0_3 with {θ1,θ2,d3}
    q123 = [th1, theta2, d3];
    T03 = FK_3(q123, alpha, a, d_fix);    % helper below
    R03 = T03(1:3,1:3);
    
    R36 = R03.' * Rd;                     % desired wrist rotation
    % Decompose R36 = Rz(θ4) Ry(θ5) Rz(θ6) (ZYZ)
    th5 = acos( clamp(R36(3,3), -1, 1) );        % acos(cosθ5)
    if abs(th5) < 1e-6                     % θ5 ≈0 → infinite solutions
        th4 = 0;  th6 = atan2(-R36(1,2), R36(1,1));
        solutions = [solutions; th1, theta2, d3, th4, th5, th6];
    else
        th4 = atan2( R36(2,3),  R36(1,3) );
        th6 = atan2( R36(3,2), -R36(3,1) );
        % add both elbow up/down (±θ5)
        solutions = [solutions; th1, theta2, d3, th4,  th5, th6];
        solutions = [solutions; th1, theta2, d3, th4+pi, -th5, th6+pi];
    end
end

%Forward-kinematics check
fprintf('\nFound %d candidate solution(s).\n', size(solutions,1));
for k=1:size(solutions,1)
    qk = solutions(k,:);
    Tk = FK_all(qk, alpha, a, d_fix);     % full FK
    err_p = norm( Tk(1:3,4)-pd );
    err_R = 0.5*norm( vee(Tk(1:3,1:3).'*Rd - Rd.'*Tk(1:3,1:3)) );
    fprintf('Sol %2d:  q = %s\n', k, mat2str(qk,3));
    fprintf('         ‖Δp‖=%.2e m,  ‖ΔR‖=%.2e rad\n', err_p, err_R);
end

%functions
function T = FK_3(q123, alpha, a, d_fix)   % T0_3
    q1=q123(1); q2=q123(2); d3=q123(3);
    d=[d_fix(1:2), d3];
    theta=[q1 q2 0];
    T=eye(4);
    for i=1:3
        ca=cos(alpha(i)); sa=sin(alpha(i));
        ct=cos(theta(i)); st=sin(theta(i));
        T=T*[ ct -st 0  0;
              st*ca ct*ca -sa -sa*d(i);
              st*sa ct*sa  ca  ca*d(i);
              0 0 0 1];
    end
end
function T = FK_all(q, alpha, a, d_fix)    % full FK 0→6
    d=[d_fix(1:2), q(3), d_fix(4:6)];
    theta=[q(1:2) 0 q(4:6)];
    T=eye(4);
    for i=1:6
        ca=cos(alpha(i)); sa=sin(alpha(i));
        ct=cos(theta(i)); st=sin(theta(i));
        T=T*[ ct -st 0  0;
              st*ca ct*ca -sa -sa*d(i);
              st*sa ct*sa  ca  ca*d(i);
              0 0 0 1];
    end
end
function v = vee(R)                         % skew-sym → vector
    v=[R(3,2); R(1,3); R(2,1)];
end
function c = clamp(x,l,u), c=max(min(x,u),l); end
function T = transl(p), T=[eye(3) p(:); 0 0 0 1]; end
function T = trotz(t), c=cos(t);s=sin(t); T=[c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1]; end
