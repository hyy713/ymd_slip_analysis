function steer = steer(steeringWheelAngle, cardataOverride)
%STEER 计算左右前轮转角。
%
% 输入：
%   steeringWheelAngle  方向盘转角 [rad]。正值表示右转。
%   cardataOverride     可选车辆参数结构体，用于敏感度分析。
%
% 输出：
%   steer.L             左前轮转角 [rad]
%   steer.R             右前轮转角 [rad]
%
% 符号约定：
%   右转时前轮转角为负，左转时前轮转角为正。

arguments
    steeringWheelAngle (1,1) double
    cardataOverride = []
end

if steeringWheelAngle == 0
    steer.L = 0;
    steer.R = 0;
    return;
end

if isempty(cardataOverride)
    base = data();
else
    base = cardataOverride;
end

wheelbase = base.wheelbase;
frontTrackWidth = base.frontTrackWidth;
steeringRatio = base.steeringRatio;
ackermannRate = base.ackermannRate;

validateattributes(wheelbase, {'double'}, {'scalar','positive'}, mfilename, 'wheelbase');
validateattributes(frontTrackWidth, {'double'}, {'scalar','positive'}, mfilename, 'frontTrackWidth');
validateattributes(steeringRatio, {'double'}, {'scalar','positive'}, mfilename, 'steeringRatio');
validateattributes(ackermannRate, {'double'}, {'scalar'}, mfilename, 'ackermannRate');

deltaAvg = steeringWheelAngle / steeringRatio;
R_abs = abs(wheelbase / tan(deltaAvg));

R_inner = max(R_abs - frontTrackWidth/2, eps(wheelbase));
R_outer = R_abs + frontTrackWidth/2;

deltaInnerIdeal_abs = atan(wheelbase / R_inner);
deltaOuterIdeal_abs = atan(wheelbase / R_outer);

deltaInner_abs = abs(deltaAvg) + ackermannRate * (deltaInnerIdeal_abs - abs(deltaAvg));
deltaOuter_abs = abs(deltaAvg) + ackermannRate * (deltaOuterIdeal_abs - abs(deltaAvg));

if steeringWheelAngle > 0
    steer.L = -deltaOuter_abs;
    steer.R = -deltaInner_abs;
else
    steer.L =  deltaInner_abs;
    steer.R =  deltaOuter_abs;
end
end
