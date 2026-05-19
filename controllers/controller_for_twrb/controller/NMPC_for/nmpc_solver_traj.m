%  function nmpc_solver_traj(rb_params, model_type)
    import casadi.*
    
    % 1. 模型类型处理

    opti = Opti();
    dt=0.005;
    Np=10;
    % 2. 根据模型类型设置参数
 
    nx = 6;  nu = 2;

% 约束
    phi_max    = deg2rad(5);
    delta_refmax  = deg2rad(25);
    delta_max=deg2rad(43);
    ed_max=0.5;
    epsi_max=deg2rad(7);

    deltad_max = deg2rad(120);
    
%   x_ref = [0; 0; 0; 0];
    x_ref = opti.parameter(6, 1);
    u_min = [-delta_refmax;-delta_refmax]; u_max = [delta_refmax;delta_refmax];
    x_min = [-phi_max; -inf; -delta_max;-delta_max ;-ed_max;-epsi_max];
    x_max = [phi_max; inf; delta_max;delta_max ;ed_max;epsi_max];
    Q = diag([20, 5, 1, 1,10, 5]);
    R = diag([1,1]);
  
    
    % 3. 创建统一积分器函数句柄
    rk4_func = @(x, u,p) RK4_dynamic_traj(...
        x, u, dt, rb_params,p);
    % 在 nmpc_solver_two_wheel.m 中
  
    % 4. 构建优化问题 (保持原有结构)
    
    X = opti.variable(nx, Np+1);
    U = opti.variable(nu, Np);
    P=opti.parameter(2,1);%%当parameter还是variable？
    x0 = opti.parameter(nx, 1);
    
    opti.subject_to(X(:,1) == x0);
    %初始状态约束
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
        x_next = rk4_func(X(:,k), U(:,k),P);
        g=[g;X(:,k+1)-x_next];
%         opti.subject_to(X(:,k+1) == x_next);
    end
   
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
    solver = opti.to_function('solver', {x0, x_ref,P}, {U(:,1)}, ...
                             {'x0', 'x_ref','P'}, {'u_opt'});


    solver.save('nmpc_traj.casadi')
        % 保存其他必要参数
    save('nmpc_params_variable.mat', 'nx', 'nu', 'Np', 'dt', 'Q', 'R', 'x_ref', 'u_min', 'u_max');
% 测试求解器
    test_x_ref = zeros(size(x_ref));
    test_x = 0.01*ones(size(x_ref));
    test_p=0.1*ones(2,1);% 测试状态
    sol = solver('x0', test_x, 'x_ref', test_x_ref,'P',test_p);
    u_opt = full(sol.u_opt);
    fprintf('测试输出: %.4f\n', u_opt);
ones

