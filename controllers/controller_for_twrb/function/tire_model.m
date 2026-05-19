function tire=tire_model
          tire.stiffness=@getTireStiffness;
          tire.deformed_points=@applyTireDeformation;
          tire.fx_fy=magicFormulaTire;
end
%定义结构体
function stiffness = getTireStiffness(pressure)
    % 胎压对接触刚度的影响模型
    % pressure: 胎压 (kPa)
    base_stiffness = 5e4; % 基准刚度
    P0 = 120; % 标准胎压 (kPa)
    
    stiffness = base_stiffness * (pressure / P0)^0.7;
end
function deformed_points = applyTireDeformation(points, Fz, pressure)
    % 根据垂向载荷和胎压计算轮胎变形
    k = getTireStiffness(pressure);
    max_deflection = Fz / k;
    
    % 计算每个点的变形量（简化模型）
    deformed_points = points;
    for i = 1:size(points, 2)
        r = norm(points(:,i));
        deflection = max_deflection * (1 - abs(r - R)/(0.1*R)); % 变形随径向距离减小
        
        % 主要向下变形
        deformed_points(3,i) = points(3,i) - deflection;
    end
end
function [Fx, Fy] = magicFormulaTire(slip_ratio, slip_angle, Fz, params)
    % 简化版魔术公式轮胎模型
%     params=[B, C, D, E] %轮胎参数
    
    % 纵向力
    Fx = Fz * params(3) * sin(params(2) * atan(params(1)*slip_ratio - ...
        params(4)*(params(1)*slip_ratio - atan(params(1)*slip_ratio))));
    
    % 侧向力
    Fy = Fz * params(3) * sin(params(2) * atan(params(1)*slip_angle - ...
        params(4)*(params(1)*slip_angle - atan(params(1)*slip_angle))));
end