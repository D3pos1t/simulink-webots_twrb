% classdef untitled < matlab.System
%     % untitled Add summary here
%     %
%     % This template includes the minimum set of functions required
%     % to define a System object with discrete state.
% 
%     % Public, tunable properties
%     properties
% 
%     end
% 
%     properties (DiscreteState)
% 
%     end
% 
%     % Pre-computed constants
%     properties (Access = private)
% 
%     end
% 
%     methods (Access = protected)
%         function setupImpl(obj)
%             % Perform one-time calculations, such as computing constants
%         end
% 
%         function y = stepImpl(obj,u)
%             % Implement algorithm. Calculate y as a function of input u and
%             % discrete states.
%             y = u;
%         end
% 
%         function resetImpl(obj)
%             % Initialize / reset discrete-state properties
%         end
%     end
% end
classdef DisturbanceObserver < matlab.System
    % DISTURBANCEOBSERVER 神经网络扰动观测器 (Simulink兼容版)
    
    properties
        net  % 神经网络模型
    end
    
    properties(Access = private)
        isLearning = false; % 在线学习标志
    end
    
    methods(Access = protected)
        function setupImpl(obj)
            % 初始化神经网络 (仅执行一次)
            layers = [
                featureInputLayer(10)   % 输入：8状态+2控制
                fullyConnectedLayer(20)
                reluLayer
                fullyConnectedLayer(15)
                reluLayer
                fullyConnectedLayer(3)  % 输出：3维扰动估计
            ];
            
            obj.net = dlnetwork(layers);
        end
        
        % 必须使用 stepImpl 而不是 step
        function dist_est = stepImpl(obj, x, u, residual, learn_enable)
            % 前向传播计算扰动估计
            input = [x; u];
            dist_est = predict(obj.net, dlarray(input, 'CB'));
            dist_est = extractdata(dist_est)';
            
            % 在线学习更新 (当使能信号为true时)
            obj.isLearning = logical(learn_enable);
            if obj.isLearning
                gradients = dlgradient(@(net) lossFcn(net, x, u, residual), obj.net.Learnables);
                obj.net = dlupdate(@(w,g) w - 0.001*g, obj.net.Learnables, gradients);
            end
        end
        
        % 定义输入端口数量 (必须实现)
        function num = getNumInputsImpl(~)
            num = 4; % x, u, residual, learn_enable
        end
        
        % 定义输出端口数量 (必须实现)
        function num = getNumOutputsImpl(~)
            num = 1; % dist_est
        end
        
        % 定义输入端口名称 (可选但推荐)
        function varargout = getInputNamesImpl(~)
            varargout = {'x', 'u', 'residual', 'learn_en'};
        end
        
        % 定义输出端口名称 (可选但推荐)
        function varargout = getOutputNamesImpl(~)
            varargout = {'dist_est'};
        end
    end
    
    methods
        function l = lossFcn(net, x, u, residual)
            % 损失函数 (保持私有)
            pred = forward(net, dlarray([x; u], 'CB'));
            l = mse(pred, dlarray(residual, 'CB'));
        end
    end
end