theta1 = pi/6;
theta2 = pi/6;
d3 = -1;
theta4 = pi/6;
theta5 = pi/6;
theta6 = pi/6;

T_6_0 = calculate_T6_0(theta1, theta2, d3, theta4, theta5, theta6);
disp('Transformation Matrix T_6_0:');
disp(T_6_0);

function T_6_0 = calculate_T6_0(theta1, theta2, d3, theta4, theta5, theta6)
    alpha = deg2rad([0, 90, -90, 0, 90, -90]);
    a = [0, 0, 0, 0, 0, 0];
    d = [2.5, 0.5, d3, 1, 1, 0.5];
    theta = [theta1, theta2, 0, theta4, theta5, theta6];
    T = eye(4); 

    for i = 1:6
        Ti = [ 
            cos(theta(i)), -sin(theta(i)), 0, a(i);
            sin(theta(i)) * cos(alpha(i)), cos(theta(i)) * cos(alpha(i)), -sin(alpha(i)), -sin(alpha(i)) * d(i);
            sin(theta(i)) * sin(alpha(i)), cos(theta(i)) * sin(alpha(i)), cos(alpha(i)), cos(alpha(i)) * d(i);
            0, 0, 0, 1 
        ];

        T = T * Ti; 
    end

    T_6_0 = T;
end
