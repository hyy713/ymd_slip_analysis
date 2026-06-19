function out = predict_hoosier43105_unitire(model, kappa, alpha_rad, Fz_N, gamma_rad, pressure_kPa, speed_kph)
%PREDICT_HOOSIER43105_UNITIRE 稳态 UniTire 风格轮胎力/力矩预测。
%
%   out = predict_hoosier43105_unitire(model, kappa, alpha_rad, Fz_N, gamma_rad)
%   out = predict_hoosier43105_unitire(model, kappa, alpha_rad, Fz_N, gamma_rad, pressure_kPa, speed_kph)
%
% 输入：
%   model        fit_hoosier43105_unitire 输出的模型结构体
%   kappa        纵向滑移率 [-]，沿用 TTC SR 符号约定
%   alpha_rad    侧偏角 [rad]，沿用 TTC/Calspan 符号约定
%   Fz_N         垂向载荷 [N]，使用正值
%   gamma_rad    外倾角 [rad]
%   pressure_kPa 胎压 [kPa]，可选；省略时使用模型名义胎压
%   speed_kph    速度 [kph]，可选；省略时使用模型名义速度
%
% 输出：
%   out          table，包含 Fx_N、Fy_N、Mx_Nm、My_Nm、Mz_Nm
%
% 说明：
%   该函数为稳态预测，不考虑松弛长度滞后。输入当前 kappa/alpha 后，
%   直接输出对应稳态力和力矩。若要计算阶跃、扫频或时域响应，请使用
%   simulate_hoosier43105_unitire。
%
% 符号约定：
%   kappa 为正时 Fx 为正；alpha 为正时 Fy 为负。

if nargin < 6 || isempty(pressure_kPa)
    pressure_kPa = model.force.P0_kPa + zeros(size(Fz_N));
end
if nargin < 7 || isempty(speed_kph)
    speed_kph = model.force.V0_kph + zeros(size(Fz_N));
end

[Fx, Fy] = localForce(kappa, alpha_rad, gamma_rad, Fz_N, model.force, pressure_kPa, speed_kph);
Mx = localMx(alpha_rad, gamma_rad, Fz_N, Fy, model.mx);
My = localMy(Fz_N, Fx, speed_kph, model.my);
Mz = localMz(kappa, alpha_rad, gamma_rad, Fz_N, Fy, model.mz);
out = table(Fx(:), Fy(:), Mx(:), My(:), Mz(:), ...
    'VariableNames', {'Fx_N','Fy_N','Mx_Nm','My_Nm','Mz_Nm'});
end

function [Fx, Fy] = localForce(kappa, alpha, gamma, Fz, force, pressure_kPa, speed_kph)
kappa = kappa(:);
alpha = alpha(:);
gamma = gamma(:);
Fz = Fz(:);
pressure_kPa = pressure_kPa(:);
speed_kph = speed_kph(:);

dfz = (Fz - force.Fz0_N) ./ force.Fz0_N;
dpi = (pressure_kPa - force.P0_kPa) ./ max(force.P0_kPa, 1);
dv = (speed_kph - force.V0_kph) ./ max(force.V0_kph, 1);
muScale = max(0.35, 1 + force.muPressureSlope .* dpi + force.muSpeedSlope .* dv);
kScale = max(0.15, 1 + force.stiffnessPressureSlope .* dpi);

mux = force.mux0 .* max(0.25, 1 + force.muxLoadSlope .* dfz) .* muScale;
muy = force.muy0 .* max(0.25, 1 + force.muyLoadSlope .* dfz) .* muScale;
Cx = force.Cx0 .* Fz .* max(0.15, 1 + force.CxLoadSlope .* dfz) .* kScale;
Cy = force.Cy0 .* Fz .* max(0.15, 1 + force.CyLoadSlope .* dfz) .* kScale;

sx = kappa;
sy = -tan(alpha);
Ux = Cx .* sx;
Uy = Cy .* sy + force.camberFyPerRad .* Fz .* gamma;

capx = mux .* Fz;
capy = muy .* Fz;
rho = sqrt((Ux ./ max(capx, 1)).^2 + (Uy ./ max(capy, 1)).^2);
rho = max(rho, 1e-9);

E = force.curvatureE;
sat = 1 - exp(-rho - E .* rho.^2 - (E.^2 + 1/12) .* rho.^3);
sat = max(min(sat, 1.35), -1.35);

Fx = capx .* sat .* (Ux ./ max(capx, 1)) ./ rho;
Fy = capy .* sat .* (Uy ./ max(capy, 1)) ./ rho;
end

function Mx = localMx(alpha, gamma, Fz, Fy, mx)
Mx = mx.camberLever_m .* Fz(:) .* gamma(:) + mx.lateralForceLever_m .* Fy(:) + ...
    mx.alphaLever_m .* Fz(:) .* tan(alpha(:)) + mx.loadOffset_m .* Fz(:);
end

function My = localMy(Fz, Fx, speed_kph, rolling)
dv = (speed_kph(:) - rolling.V0_kph) ./ max(rolling.V0_kph, 1);
rr = rolling.rr0 .* max(0.2, 1 + rolling.rrSpeedSlope .* dv);
My = -rolling.loadedRadius_m .* (rr .* Fz(:) + rolling.driveTorqueCoupling .* Fx(:));
end

function Mz = localMz(kappa, alpha, gamma, Fz, Fy, mz)
slipMag = sqrt(tan(alpha(:)).^2 + (mz.longitudinalTrailLoss .* kappa(:)).^2);
trail = mz.trail0_m .* exp(-mz.trailDecay .* slipMag);
Mz = -trail .* Fy(:) + mz.residualAlpha_m .* Fz(:) .* tan(alpha(:)) + ...
    mz.camberMz_m .* Fz(:) .* gamma(:);
end
