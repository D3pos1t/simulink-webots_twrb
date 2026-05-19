% function nmpc_solver_variable(rb_params, model_type)
    import casadi.*
    
    % 1. 模型类型处理
%     if nargin < 2 || isempty(model_type)
%         model_type = 'variable'; % 默认6维模型
%     end
    opti = Opti();
    dt=0.005;
    Np=12;
    % 2. 根据模型类型设置参数
    switch lower(model_type)
        case 'fixed'
            nx = 4;  nu = 1;
%             x_ref = [0; 0; 0; 0];
            x_ref = opti.parameter(4, 1);
            u_min = [-50]; u_max = [50];
            x_min = [-pi/18; -inf; -inf; -inf];
            x_max = [pi/18; inf; inf; inf];
            Q = diag([3000000000, 60000, -100000, -1]);
            R = diag([1]);
            
        case 'variable'
            nx = 6;  nu = 2;
%             x_ref = [0; 0; 0; 0; 0; 0];
            x_ref = opti.parameter(6, 1);
            u_min = [-50; -10]; u_max = [50; 10];
            x_min = [-pi/18; -inf; -inf; -inf; -pi/3; -inf];
            x_max = [pi/18; inf; inf; inf; pi/3; inf];
            Q = diag([3000000000, 60000, -100000, -1, 1e6, 1e3]);
            R = diag([1, 0.1]);
    end
    
    % 3. 创建统一积分器函数句柄
    rk4_func = @(x, u) rk4_integrator_unified(...
        x, u, dt, rb_params, model_type);
    
    % 4. 构建优化问题 (保持原有结构)
    
    X = opti.variable(nx, Np+1);
    U = opti.variable(nu, Np);
    x0 = opti.parameter(nx, 1);
    opti.subject_to(X(:,1) == x0); %初始状态约束
    % 5. 构建目标函数
  
     obj = 0;
    for k = 1:Np
        obj = obj + (X(:,k) - x_ref).' * Q * (X(:,k) - x_ref);
        obj = obj + (U(:,k).' * R * U(:,k));
    end
    obj = obj + (X(:,Np+1) - x_ref).' * Q * (X(:,Np+1) - x_ref);
    % 6. 动力学约束
    g=[];
    for k = 1:Np
        x_next = rk4_func(X(:,k), U(:,k));
        g=[g;X(:,k+1)-x_next];
%         opti.subject_to(X(:,k+1) == x_next);
    end
    
    %7构建优化问题.
     opti.minimize(obj);% 目标函数
    opti.subject_to(g == 0); % 动力学约束
    opti.subject_to(x_min <= X<= x_max); % 状态约束
    opti.subject_to(u_min <= U<= u_max);  % 控制约束
    
     %8配置求解器
    opts = struct('ipopt', struct( ...
        'max_iter', 100, ...
        'print_level', 0, ...  % 关闭日志
        'acceptable_tol', 1e-6 ...
    ));
    opti.solver('ipopt', opts);

    % 7. 保存时包含模型类型信息
       solver = opti.to_function('solver', {x0, x_ref}, {U(:,1)}, ...
                             {'x0', 'x_ref'}, {'u_opt'});

%      solver.save('nmpc_solver_variable.casadi');

        % 保存其他必要参数
    save('nmpc_params_variable.mat', 'nx', 'nu', 'Np', 'dt', 'Q', 'R', 'x_ref', 'u_min', 'u_max');
% 测试求解器
    test_x_ref = zeros(size(x_ref));
    test_x = [0.1; 0.1; 0.1; 0.1;0.1;0.1]; % 测试状态
    sol = solver('x0', test_x, 'x_ref', test_x_ref);
    u_opt = full(sol.u_opt);
    fprintf('测试输出: %.4f\n', u_opt);


    solver.save(sprintf('nmpc_solver_%s.casadi', model_type));
%     save(sprintf('nmpc_params_%s.mat', model_type), ...);
% end