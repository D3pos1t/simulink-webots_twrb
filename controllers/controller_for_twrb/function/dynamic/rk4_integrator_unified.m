function x_next = rk4_integrator_unified(x, u, dt, rb_params, model_type)
    % 统一RK4积分器 - 支持不同维度模型
    k1 = dynamics_bike_unified(x, u, rb_params, model_type);
    
    % 根据输入维度调整中间状态
    k2 = dynamics_bike_unified(x + dt/2*k1, u, rb_params, model_type);
    k3 = dynamics_bike_unified(x + dt/2*k2, u, rb_params, model_type);
    k4 = dynamics_bike_unified(x + dt*k3, u, rb_params, model_type);
    
    x_next = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
function dxdt = dynamics_bike_unified(x, u, rb_params, model_type)
    % 统一动力学模型 - 支持4维和6维切换
    import casadi.*
    
    % 1. 解析模型类型
%     if nargin < 4 || isempty(model_type)
%         model_type = 'variable'; % 默认6维模型
%     end
    
 % 1. 提取状态与参数
        
        M_b = rb_params.M_b;    M_fork = rb_params.M_fork;
        M_w = rb_params.M_w;    M = M_b + 2*(M_fork + M_w); % 总质量（对称假设）
        g = rb_params.g;        l_g = rb_params.l_g;
        h_g = rb_params.h_g;    l = rb_params.l;
        R_1 = rb_params.R_1;    eta = rb_params.eta;
        
        J_bxx = rb_params.J_bxx;    J_byy = rb_params.J_byy;
        J_bzz = rb_params.J_bzz;    J_fkxx = rb_params.J_fkxx;
        J_fkyy = rb_params.J_fkyy;  J_fkzz = rb_params.J_fkzz;
        J_fyy = rb_params.J_fyy;
    % 3. 根据模型类型处理状态和控制输入
    if strcmpi(model_type, 'fixed')
        % 4维模型 - 固定delta_f
        phi = x(1);         phi_dot = x(2);
        theta_f = x(3);     theta_f_dot = x(4);
        delta_f = pi/4;     delta_f_dot = 0; % 固定值
        
        q = [phi; theta_f;delta_f];
        q_dot = [phi_dot; theta_f_dot;delta_f_dot];
        tau = [0; u(1);0]; % 只使用u(1)
    else
        % 6维模型 - 变化delta_f
        phi = x(1);         phi_dot = x(2);
        theta_f = x(3);     theta_f_dot = x(4);
        delta_f = x(5);     delta_f_dot = x(6);
        
        q = [phi; theta_f; delta_f];
        q_dot = [phi_dot; theta_f_dot; delta_f_dot];
        tau = [0; u(1); u(2)]; % 使用u(1)和u(2)
    end
    
    % 4. 构建动力学矩阵 (使用之前的计算逻辑)
    % [这里插入您原有的D、C、G矩阵计算代码]
    % 保持原有计算逻辑不变...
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
%     D_mat=[d11,d13;
%         d13,d33];
%     C_mat = [c11 ,c13;
%             c31,c33];  % 示例，实际需补充
%     
%     % 5. 计算 G 矩阵（2x1，重力项）
%     G_mat = [-M*h_g*g*sin(phi); 0];
    G=[-M*h_g*g*sin(phi); 0;0]; 
    % 5. 计算加速度
    q_ddot = D \ (tau - C*q_dot - G);
    
    % 6. 组装状态导数
    if strcmpi(model_type, 'fixed')
        dxdt = [phi_dot; q_ddot(1); theta_f_dot; q_ddot(2)];
    else
        dxdt = [phi_dot; q_ddot(1); theta_f_dot; q_ddot(2); delta_f_dot; q_ddot(3)];
    end
%    
end