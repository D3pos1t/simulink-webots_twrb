function BIKE_D=bike_dynamic_rk4
         BIKE_D.rk4= @rk4_integrator;
         BIKE_D.rk4_all= @rk4_integrator_all;
         BIKE_D.dynamic_bike_s=@dynamics_bike_sstop;
end

function x_next = rk4_integrator(x, u, dt,  rb_params)
    % RK4 积分（CasADi 符号运算，需与动力学方程兼容）
    import casadi.*
    
     [k1, ~] = dynamics_bike_sstop(x, u, rb_params);  % 获取完整导数
    [k2, ~] = dynamics_bike_sstop(x + dt/2*k1, u, rb_params);
    [k3, ~] = dynamics_bike_sstop(x + dt/2*k2, u, rb_params);
    [k4, ~] = dynamics_bike_sstop(x + dt*k3, u, rb_params);
    
    x_next = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
function x_next_all = rk4_integrator_all(x, u, dt,  rb_params)
    % RK4 积分（CasADi 符号运算，需与动力学方程兼容）
    import casadi.*

    [~, k1] = dynamics_bike_sstop(x, u, rb_params);  % 获取完整导数
    [~, k2] = dynamics_bike_sstop(x + dt/2*k1, u, rb_params);
    [~, k3] = dynamics_bike_sstop(x + dt/2*k2, u, rb_params);
    [~, k4] = dynamics_bike_sstop(x + dt*k3, u, rb_params);
    
    x_next_all = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end


function [dxdt,dxdt_all] = dynamics_bike_sstop(x, u, rb_params)
    % 非线性动力学方程（CasADi 符号运算，需匹配 D/C/G 矩阵）
    import casadi.*
    
    % 1. 提取状态与参数
    phi = x(1);         phi_dot = x(2);
    
    theta_f = x(3);     theta_f_dot = x(4);
%     delta_f=x(5);      delta_f_dot=x(6);
    M_b = rb_params.M_b;    M_fork = rb_params.M_fork;
    M_w = rb_params.M_w;    M = M_b + 2*(M_fork + M_w); % 总质量（对称假设）
    g = rb_params.g;        l_g = rb_params.l_g;
    h_g = rb_params.h_g;    l = rb_params.l;
    R_1 = rb_params.R_1;    eta = rb_params.eta;
    
    J_bxx = rb_params.J_bxx;    J_byy = rb_params.J_byy;
    J_bzz = rb_params.J_bzz;    J_fkxx = rb_params.J_fkxx;
    J_fkyy = rb_params.J_fkyy;  J_fkzz = rb_params.J_fkzz;
    J_fyy = rb_params.J_fyy;
    
    %%
    delta_f=pi/4;
    delta_f_dot=0;
    % 2. 构建广义坐标与导数
    q = [phi; theta_f;delta_f];          q_dot = [phi_dot; theta_f_dot];%固定床车把转角用于定车
    q_all = [phi; theta_f;delta_f];          q_dot_all = [phi_dot; theta_f_dot;delta_f_dot];%变化车把转角
    tau = [0; u(1)];                % 输入力矩（仅 theta_f 轴）
    tau_all=[0;u(1);0];
% 公共子表达式定义（提取重复计算部分）
% 三角函数简写
cdf = cos(delta_f);
sdf = sin(delta_f);
ceta = cos(eta);
seta = sin(eta);

% D矩阵中的公共子表达式
D_common1 = J_fkxx*cdf^2*ceta^2 + J_fkyy*sdf^2*ceta^2;
D_common2 = (J_fkzz*R_1*sdf*ceta)/l;

% C矩阵中的复杂子表达式
C_expr1 = J_fkxx*R_1*cdf^3*ceta*seta - J_fkyy*R_1*cdf^3*ceta*seta - ...
          J_fkyy*R_1*sdf^3*ceta*phi + J_fkyy*R_1*cdf*ceta*seta - ...
          J_fkzz*R_1*cdf*ceta*seta + J_fkxx*R_1*sdf*ceta*phi - ...
          2*J_fkxx*R_1*cdf*sdf^2*ceta*seta + 2*J_fkyy*R_1*cdf*sdf^2*ceta*seta - ...
          3*J_fkxx*R_1*cdf^2*sdf*ceta*phi + 2*J_fkyy*R_1*cdf^2*sdf*ceta*phi;
C_expr2 = J_fkzz*R_1*sdf*ceta*phi;
C_expr3 = (J_bzz*R_1^2*sdf^2*phi - J_byy*R_1^2*sdf^2*phi + ...
          J_fkxx*R_1^2*sdf^2*(sdf + cdf*seta*phi)*(cdf*seta - sdf*phi) - ...
          J_fkyy*R_1^2*sdf^2*(cdf - sdf*seta*phi)*(cdf*phi + sdf*seta) + ...
          J_fkzz*R_1^2*sdf^2*ceta^2*phi)/l^2;
C_expr4 = (J_bzz*R_1^2*cdf*sdf - ...
          (M*R_1^2*(2*l^2*cdf*sdf - 2*l_g^2*cdf*sdf))/2 - ...
          J_fyy*l^2*cdf*sdf + ...
          J_fkxx*R_1^2*cdf*sdf*(cdf*seta - sdf*phi)^2 + ...
          J_fkyy*R_1^2*cdf*sdf*(cdf*phi + sdf*seta)^2 - ...
          J_fkxx*R_1^2*sdf^2*(cdf*phi + sdf*seta)*(cdf*seta - sdf*phi) + ...
          J_fkyy*R_1^2*sdf^2*(cdf*phi + sdf*seta)*(cdf*seta - sdf*phi) + ...
          J_fkzz*R_1^2*cdf*sdf*ceta^2 + ...
          J_byy*R_1^2*cdf*sdf*phi^2)/l^2;
C_expr5 = (J_fkxx*R_1*cdf^3*ceta - J_fkxx*R_1*cdf*ceta + ...
          J_fkyy*R_1*cdf*sdf^2*ceta - J_fkyy*R_1*sdf*ceta*seta*phi + ...
          J_fkzz*R_1*sdf*ceta*seta*phi - ...
          J_fkxx*R_1*cdf^2*sdf*ceta*seta*phi + ...
          J_fkyy*R_1*cdf^2*sdf*ceta*seta*phi)/l;

% 公共系数
coeff1 = (J_fkxx - J_fkyy)*cdf*sdf*ceta^2;
coeff2 = (C_expr1 - C_expr2)/(2*l);

%% D矩阵定义（使用公共子表达式）
d11 = M*h_g^2 + D_common1 + J_fkzz*seta^2 + J_bxx;
d12 = J_fkzz*seta;
d13 = -(J_fkxx*R_1*cdf^3*ceta*phi - J_fkxx*R_1*cdf*ceta*phi + ...
        (J_fkyy - J_fkzz)*R_1*sdf*ceta*seta + ...
        (J_fkxx - J_fkyy)*R_1*cdf^2*sdf*ceta*seta + ...
        J_fkyy*R_1*cdf*sdf^2*ceta*phi)/l;
d22 = J_fkzz;
d23 = D_common2;
d33 = J_fyy*(1 + cdf^2) + ...
      (M*R_1^2*(l^2*(1 - sdf^2) + l_g^2*sdf^2))/l^2 + ...
      (J_bzz*R_1^2*sdf^2)/l^2 + ...
      (J_byy*R_1^2*sdf^2*phi^2)/l^2 + ...
      (J_fkxx*R_1^2*sdf^2*(cdf*seta - sdf*phi)^2 + ...
       J_fkyy*R_1^2*sdf^2*(cdf*phi + sdf*seta)^2 + ...
       J_fkzz*R_1^2*sdf^2*ceta^2)/l^2;

% 构建对称D矩阵
 D = [d11, d13, d12;
     d13, d33, d23;
     d12, d23, d22];
% % 计算顺序主子式
% det1 = D(1,1);  % 一阶主子式
% det2 = det(D(1:2,1:2));  % 二阶主子式
% det3 = det(D);  % 三阶主子式

% 判断条件
% is_positive_definite = (det1 > 0) && ...
%                      (det2 > 0) && ...
%                      (det3 > 0);
% 
% if is_positive_definite
%     disp('D是正定矩阵');
% else
%     disp('D不是正定矩阵');
% end
% C矩阵定义（使用公共子表达式和系数）
% 第一行
c11 = -coeff1 * delta_f_dot;
c12 = -coeff1 * phi_dot - coeff2 * theta_f_dot;
c13 = C_expr3 * theta_f_dot - coeff2 * delta_f_dot;

% 第二行
c21 = coeff1 * phi_dot + coeff2 * theta_f_dot;
c22 = 0;
c23 = coeff2 * phi_dot - C_expr4 * theta_f_dot;

% 第三行
c31 = -C_expr3 * theta_f_dot - (coeff2 + C_expr2/(2*l)) * delta_f_dot - C_expr5 * phi_dot;
c32 = C_expr4 * theta_f_dot - (coeff2 + C_expr2/(2*l)) * phi_dot + (J_fkzz*R_1*cdf*ceta)/l * delta_f_dot;
c33 = C_expr4 * delta_f_dot - C_expr3 * phi_dot;

% 构建C矩阵
    C = [c11, c13, c12;
     c31, c33, c32;
     c21, c23, c22];
    D_mat=[d11,d13;
        d13,d33];
    C_mat = [c11 ,c13;
            c31,c33];  % 示例，实际需补充
    
    % 5. 计算 G 矩阵（2x1，重力项）
    G_mat = [-M*h_g*g*sin(phi); 0];
    G=[-M*h_g*g*sin(phi); 0;0];
    % 6. 求解加速度 q_ddot = D^{-1} (tau - C*q_dot - G)
    q_ddot = (D_mat) \(tau - C_mat*q_dot - G_mat);
    q_ddot_all=(D) \(tau_all - C*q_dot_all - G);
    % 7. 状态导数
    dxdt = [phi_dot; q_ddot(1); theta_f_dot; q_ddot(2)];
    dxdt_all = [phi_dot; q_ddot_all(1); theta_f_dot; q_ddot_all(2);delta_f_dot;q_ddot_all(3)];
end
