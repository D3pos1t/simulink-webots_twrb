 
% function build_nmpc_solver(rb_params)
    import casadi.*
%     rb_params = init_rb_params();
    % ----------------------
    % 1. 系统参数
    % ----------------------
    dt = 0.005;          % 采样时间
    Np = 12;            % 预测时域
%     delta_f = pi/4;     % 固定转向角
%     delta_f_dot = 0;    % 转向角速度为0
    Q = diag([3000000000, 60000,100000, 1]);  % 状态权重
    R = 1;            % 控制权重
    x_ref = [0; 0; 0; 0];       % 参考状态（直立）
    u_min = -30;        % 控制下限
    u_max = 30;         % 控制上限
    x_min = [-pi/4; -inf; -inf; -inf]; % 状态下限
    x_max = [pi/4; inf; inf; inf];     % 状态上限
    
    % ----------------------
    % 2. 定义符号变量（状态和控制）
    % ----------------------
    nx = 4;  % 状态维度：[phi, phi_dot, theta_f, theta_f_dot]
    nu = 1;  % 控制维度：[T_theta_f]
    
    % 创建符号变量表示状态和控制轨迹
    opti = Opti();  % 创建优化器
    X = opti.variable(nx, Np+1);  % 状态轨迹 (nx × Np+1)
    U = opti.variable(nu, Np);    % 控制轨迹 (nu × Np)
    x0 = opti.parameter(nx, 1);          % 定义初始状态参数
    opti.subject_to(X(:,1) == x0);       % 添加初始状态约束

    % ----------------------
    % 3. 构建目标函数
    % ----------------------
    obj = 0;
    for k = 1:Np
        % 状态误差
        obj = obj + (X(:,k) - x_ref).' * Q * (X(:,k) - x_ref);
        % 控制输入
        obj = obj + (U(:,k).' * R * U(:,k));
    end
    % 终端状态误差
    obj = obj + (X(:,Np+1) - x_ref).' * Q * (X(:,Np+1) - x_ref);
    
    % ----------------------
    % 4. 构建动力学约束
    % ----------------------
    RK4=bike_dynamic_rk4;
   
    g = [];
    for k = 1:Np
        % 使用符号变量调用动力学函数
        x_next = RK4.rk4(X(:,k), U(:,k), dt,  rb_params);
        g = [g; X(:,k+1) - x_next];  % 状态转移约束
    end
    
    % ----------------------
    % 5. 构建优化问题
    % ----------------------
    
    opti.minimize(obj);% 目标函数
    opti.subject_to(g == 0); % 动力学约束
    opti.subject_to(x_min <= X<= x_max); % 状态约束
    opti.subject_to(u_min <= U<= u_max);  % 控制约束
    
    % 配置求解器
    opts = struct('ipopt', struct( ...
        'max_iter', 100, ...
        'print_level', 0, ...  % 关闭日志
        'acceptable_tol', 1e-6 ...
    ));
    opti.solver('ipopt', opts);
    
    % ----------------------
    % 6. 保存求解器
    % ----------------------
solver = opti.to_function('solver', {x0}, {U(:,1)}, {'x0'}, {'u_opt'});
% solver = opti.to_function('solver', ...
%         'inames', {'x0'}, ...      % 输入名称：x0
%         'in', {X(:,1)}, ...        % 输入变量：X(:,1)
%         'onames', {'u_opt'}, ...   % 输出名称：u_opt
%         'out', {U(:,1)});          % 输出变量：U(:,1)
% solver = opti.to_function('solver', {'x0'}, {X(:,1)}, {'u_opt'}, {U(:,1)});
% solver = opti.to_function('solver', {x0}, {U(:,1)});
%     solver = opti.to_function('solver', {X(:,1)}, {U(:,1)});
    % 使用 CasADi 专用保存方法
solver.save('nmpc_solver.casadi');

% 保存其他必要参数
save('nmpc_params.mat', 'nx', 'nu', 'Np', 'dt', 'Q', 'R', 'x_ref', 'u_min', 'u_max');
% 测试求解器
test_x = [0.1; 0.1; 0.1; 0.1]; % 测试状态
sol = solver('x0', test_x);
u_opt = full(sol.u_opt);
fprintf('测试输出: %.4f\n', u_opt);
% end