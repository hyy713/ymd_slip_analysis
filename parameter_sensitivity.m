function result = parameter_sensitivity(varargin)
%PARAMETER_SENSITIVITY 顶层入口：最大侧向加速度点横摆力矩敏感度分析。
%
% 示例：
%   result = parameter_sensitivity();
%   result = parameter_sensitivity('SweepScale',linspace(0.5,1.5,9),'Vx',10);

ymd_setup();
result = vehicle_parameter_sensitivity(varargin{:});
end
