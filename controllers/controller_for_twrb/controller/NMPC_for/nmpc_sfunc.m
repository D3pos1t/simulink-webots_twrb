
function nmpc_sfunc(block)
    % Level-2 MATLAB-file S-Function for NMPC controller
    setup(block);
end

function setup(block)
    %% Register number of input and output ports
    block.NumInputPorts  = 1;
    block.NumOutputPorts = 1;
    
    %% Setup port properties
    block.InputPort(1).Dimensions        = 4;  % State vector [phi; phi_dot; theta_f; theta_f_dot]
    block.InputPort(1).DatatypeID        = 0;   % double
    block.InputPort(1).Complexity        = 'Real';
    block.InputPort(1).DirectFeedthrough = false;
    
    block.OutputPort(1).Dimensions       = 1;   % Control input T_theta_f
    block.OutputPort(1).DatatypeID       = 0;   % double
    block.OutputPort(1).Complexity       = 'Real';

    %% Set block sample time
    block.SampleTimes = [0.01 0]; % [period, offset]
    
    %% Set the block simStateCompliance
    block.SimStateCompliance = 'DefaultSimState';
    
    %% Set to SimViewing device
    block.SetSimViewingDevice(true);
    
    %% Run accelerator on TLC
    block.SetAccelRunOnTLC(false);
    
    %% Register methods
    block.RegBlockMethod('PostPropagationSetup', @DoPostPropSetup);
    block.RegBlockMethod('InitializeConditions', @InitializeConditions);
    block.RegBlockMethod('Outputs', @Outputs);
    block.RegBlockMethod('Terminate', @Terminate);
end

function DoPostPropSetup(block)
    %% Setup Dwork for storing last control value
    block.NumDworks = 1;
    
    % Dwork(1): Last control value
    block.Dwork(1).Name            = 'lastU';
    block.Dwork(1).Dimensions      = 1;
    block.Dwork(1).DatatypeID      = 0; % double
    block.Dwork(1).Complexity      = 'Real';
    block.Dwork(1).UsedAsDiscState = false;
end

function InitializeConditions(block)
    %% Load solver and initialize last control value
    try
        % Load CasADi solver
        solver = casadi.Function.load('nmpc_solver.casadi');
        
        % Store solver reference in UserData
        set_param(block.BlockHandle, 'UserData', solver);
        
        % Initialize last control value
        block.Dwork(1).Data = 0;
        
    catch e
        error('NMPC initialization failed: %s', e.message);
    end
end

function Outputs(block)
    %% Get current state
    x = block.InputPort(1).Data;
    
    %% Get solver and last control
    solver = get_param(block.BlockHandle, 'UserData');
    last_u = block.Dwork(1).Data;
    
    %% Solve optimization problem
    try
        % Call solver
        sol = solver('x0', x);
        u_opt = full(sol.u_opt);
        
        % Ensure scalar output
        if ~isscalar(u_opt)
            u_opt = u_opt(1); % Take first element if vector
        end
    catch e
        % Use last control value on failure
        u_opt = last_u;
        warning('NMPC solve failed: %s', e.message);
    end
    
    %% Set output and store last control
    block.OutputPort(1).Data = u_opt;
    block.Dwork(1).Data = u_opt;
end

function Terminate(block)
    %% Cleanup
    % Clear UserData to prevent memory leaks
    set_param(block.BlockHandle, 'UserData', []);
end