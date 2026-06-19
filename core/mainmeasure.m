function [yaw, fourwheel_angle, fourwheel_load, fourwheel_latforce] = mainmeasure(Vx, beta, Sw_angle, R, maxIter, cardataOverride)
%MAINMEASURE YMD 主计算函数。
%
% 输入：
%   Vx               纵向速度 [m/s]
%   beta             质心侧偏角 [rad]
%   Sw_angle         方向盘转角 [rad]
%   R                转弯半径 [m]；当前主流程仍通过侧向力迭代求 ay
%   maxIter          侧向加速度迭代次数
%   cardataOverride  可选车辆参数结构体，用于敏感度分析
%
% 输出：
%   yaw                yawmeasure 输出，含 yaw.M 和 yaw.latg
%   fourwheel_angle    四轮侧偏角结构体
%   fourwheel_load     四轮垂向载荷结构体
%   fourwheel_latforce 四轮轮胎力结构体

arguments
    Vx       (1,1) double = 10
    beta     (1,1) double = 0
    Sw_angle (1,1) double = 0
    R        (1,1) double = 100
    maxIter  (1,1) double = 100
    cardataOverride = []
end

if isempty(cardataOverride)
    cardata = data();
else
    cardata = cardataOverride;
end
cardata.a = cardata.wheelbase * (1 - cardata.frontAxleLoadRatio);
cardata.b = cardata.wheelbase * cardata.frontAxleLoadRatio;

steerdata = steer(Sw_angle, cardata);

yawdata.vx   = Vx;
yawdata.beta = beta;
yawdata.vy   = Vx * beta;
yawdata.latg = 0;

% 保持原项目行为：YMD 图中 R=0 表示直线初始工况，yaw rate 初始为 0。
% 当前循环只迭代侧向加速度和载荷转移，不在循环中更新 yaw rate。
yawdata.r = yawdata.latg / max(yawdata.vx, eps);

for i = 1:maxIter
    Ay_last = yawdata.latg;

    fourwheel_angle = tireangle(yawdata, steerdata, cardata);
    fourwheel_load = latload(cardata, yawdata);
    fourwheel_latforce = latforce(fourwheel_load, fourwheel_angle);

    sumFy = fourwheel_latforce.Fy.FL * cos(steerdata.L) ...
          + fourwheel_latforce.Fy.FR * cos(steerdata.R) ...
          + fourwheel_latforce.Fy.RL + fourwheel_latforce.Fy.RR;
    Ay_new = sumFy / (cardata.sprungMass + cardata.unsprungmass * 4);

    yawdata.latg = Ay_new;

    denom = max(abs(Ay_last), eps);
    if abs(Ay_new - Ay_last) / denom < 0.001
        break;
    end
end

yaw = yawmeasure(cardata, yawdata, fourwheel_latforce, steerdata);
end
