function nmpc_traj_sfunc(block)
    % Level-2 MATLAB-file S-Function for NMPC with fixed 6-state model
    setup(block);
end

function setup(block)
    %% 固定端口维度（不再需要动态切换）
    nx = 6;  % 状态维度
    np=2;%p的维度
    nu = 2;  % 控制维度
    
    %% 注册输入输出端口
    block.NumInputPorts  = 3;  % 状态 + 参考轨迹
    block.NumOutputPorts = 1;  % 控制输出
    
    %% 设置端口属性
    block.InputPort(1).Dimensions        = nx;  % 固定6维状态
    block.InputPort(1).DatatypeID        = 0;   % double
    block.InputPort(1).Complexity        = 'Real';
    block.InputPort(1).DirectFeedthrough = false;
    
    block.InputPort(2).Dimensions        = nx;  % 固定6维参考
    block.InputPort(2).DatatypeID        = 0;   % double
    block.InputPort(2).Complexity        = 'Real';
    block.InputPort(2).DirectFeedthrough = false;

    block.InputPort(3).Dimensions        = np;  % 固定4维参考
    block.InputPort(3).DatatypeID        = 0;   % double
    block.InputPort(3).Complexity        = 'Real';
    block.InputPort(3).DirectFeedthrough = false;
    
    block.OutputPort(1).Dimensions       = nu;  % 固定2维控制
    block.OutputPort(1).DatatypeID       = 0;   % double
    block.OutputPort(1).Complexity       = 'Real';

    %% 设置采样时间
    block.SampleTimes = [0.005 0]; % [period, offset]
    
    %% 设置状态合规性
    block.SimStateCompliance = 'DefaultSimState';
    
    %% 注册方法
    block.RegBlockMethod('PostPropagationSetup', @DoPostPropSetup);
    block.RegBlockMethod('InitializeConditions', @InitializeConditions);
    block.RegBlockMethod('Outputs', @Outputs);
    block.RegBlockMethod('Terminate', @Terminate);
end

function DoPostPropSetup(block)
    %% 设置Dwork存储控制值
    block.NumDworks = 3;
    
    % Dwork(1): 上一次控制值
    block.Dwork(1).Name            = 'lastU';
    block.Dwork(1).Dimensions      = 2;  % 2维控制
    block.Dwork(1).DatatypeID      = 0;  % double
    block.Dwork(1).Complexity      = 'Real';
    
    % Dwork(2): 上一次参考状态
    block.Dwork(2).Name            = 'lastXref';
    block.Dwork(2).Dimensions      = 6;  % 6维状态
    block.Dwork(2).DatatypeID      = 0;  % double
    block.Dwork(2).Complexity      = 'Real';
    % Dwork(3): 上一次其他参考状态
    block.Dwork(3).Name            = 'lastPref';
    block.Dwork(3).Dimensions      = 2;  % 6维状态
    block.Dwork(3).DatatypeID      = 0;  % double
    block.Dwork(3).Complexity      = 'Real';
end

function InitializeConditions(block)
    %% 加载求解器
    try
        % 加载6维模型求解器
        solver = casadi.Function.load('nmpc_traj.casadi');
        
        % 初始化Dwork
        block.Dwork(1).Data = [0; 0];  % 控制向量
        block.Dwork(2).Data = zeros(6,1);  % 参考状态
        block.Dwork(3).Data = zeros(2,1);
        % 存储求解器到UserData
        set_param(block.BlockHandle, 'UserData', solver);
        
        fprintf('NMPC控制器初始化成功（6维模型）\n');
        
    catch e
        error('初始化失败: %s', e.message);
    end
end

function Outputs(block)
    %% 获取当前状态和参考
    x = block.InputPort(1).Data;
    x_ref = block.InputPort(2).Data;
    p=block.InputPort(3).Data;
    %% 获取求解器
    solver = get_param(block.BlockHandle, 'UserData');
    if isempty(solver)
        error('求解器未初始化');
    end
    
    %% 获取上一次控制值
    last_u = block.Dwork(1).Data;
    
    %% 存储参考值
    block.Dwork(2).Data = x_ref;
    
    %% 求解优化问题
    try
        % 调用求解器
        sol = solver('x0', x, 'x_ref', x_ref,'P',p);
        u_opt = full(sol.u_opt);
        
        % 确保输出是2维
        if numel(u_opt) == 1
            u_opt = [u_opt; 0];
        elseif numel(u_opt) > 2
            u_opt = u_opt(1:2);
        end
        
    catch e
        % 失败时使用上一次的控制值
        u_opt = last_u;
        warning('求解失败: %s', e.message);
    end
    
    %% 设置输出并存储控制值
    block.OutputPort(1).Data = u_opt;
    block.Dwork(1).Data = u_opt;
end

function Terminate(block)
    %% 清理资源
    set_param(block.BlockHandle, 'UserData', []);
end