function out = simulate_hoosier43105_unitire(model, t_s, kappa, alpha_rad, Fz_N, gamma_rad, pressure_kPa, speed_kph, initialState)
%SIMULATE_HOOSIER43105_UNITIRE 非稳态 UniTire 风格时域仿真。
%
%   out = simulate_hoosier43105_unitire(model,t,kappa,alpha,Fz,gamma,P,V)
%
% 输入：
%   model        fit_hoosier43105_unitire 输出的模型结构体
%   t_s          时间序列 [s]
%   kappa        纵向滑移率时间序列 [-]
%   alpha_rad    侧偏角时间序列 [rad]
%   Fz_N         垂向载荷时间序列 [N]，使用正值
%   gamma_rad    外倾角时间序列 [rad]
%   pressure_kPa 胎压时间序列 [kPa]，可选
%   speed_kph    速度时间序列 [kph]，可选
%   initialState 初始有效滑移状态，可选：
%                initialState.kappa_eff
%                initialState.alpha_eff
%                initialState.gamma_eff
%
% 输出：
%   out          table，包含原始输入、有效滑移状态、松弛长度和
%                Fx_N、Fy_N、Mx_Nm、My_Nm、Mz_Nm。
%
% 瞬态模型：
%   有效滑移状态按行驶距离域的一阶松弛建立：
%   sigma_x     * dkappa_eff/ds = kappa - kappa_eff
%   sigma_y     * dalpha_eff/ds = alpha - alpha_eff
%   sigma_gamma * dgamma_eff/ds = gamma - gamma_eff
%
%   其中 ds = V * dt。得到 kappa_eff、alpha_eff、gamma_eff 后，再调用
%   稳态轮胎力/力矩模型。因此输入突变时，输出力不会瞬间跳到稳态值，
%   而是按 sigma_x、sigma_y、sigma_gamma 逐渐建立。

if nargin < 7 || isempty(pressure_kPa)
    pressure_kPa = model.force.P0_kPa + zeros(size(Fz_N));
end
if nargin < 8 || isempty(speed_kph)
    speed_kph = model.force.V0_kph + zeros(size(Fz_N));
end
if nargin < 9 || isempty(initialState)
    initialState = struct();
end

t_s = t_s(:);
kappa = kappa(:);
alpha_rad = alpha_rad(:);
Fz_N = Fz_N(:);
gamma_rad = gamma_rad(:);
pressure_kPa = pressure_kPa(:);
speed_kph = speed_kph(:);
n = numel(t_s);

kappaEff = zeros(n, 1);
alphaEff = zeros(n, 1);
gammaEff = zeros(n, 1);
kappaEff(1) = getState(initialState, 'kappa_eff', kappa(1));
alphaEff(1) = getState(initialState, 'alpha_eff', alpha_rad(1));
gammaEff(1) = getState(initialState, 'gamma_eff', gamma_rad(1));

sigmaX = zeros(n, 1);
sigmaY = zeros(n, 1);
sigmaGamma = zeros(n, 1);
for i = 1:n
    [sigmaX(i), sigmaY(i), sigmaGamma(i)] = localSigma(model, Fz_N(i), pressure_kPa(i));
    if i == 1
        continue;
    end
    dt = max(t_s(i) - t_s(i-1), 0);
    ds = max(speed_kph(i) / 3.6 * dt, 0);
    ax = 1 - exp(-ds / max(sigmaX(i), eps));
    ay = 1 - exp(-ds / max(sigmaY(i), eps));
    ag = 1 - exp(-ds / max(sigmaGamma(i), eps));
    kappaEff(i) = kappaEff(i-1) + ax * (kappa(i) - kappaEff(i-1));
    alphaEff(i) = alphaEff(i-1) + ay * (alpha_rad(i) - alphaEff(i-1));
    gammaEff(i) = gammaEff(i-1) + ag * (gamma_rad(i) - gammaEff(i-1));
end

pred = predict_hoosier43105_unitire(model, kappaEff, alphaEff, Fz_N, gammaEff, pressure_kPa, speed_kph);
out = table(t_s, kappa, alpha_rad, gamma_rad, kappaEff, alphaEff, gammaEff, ...
    Fz_N, pressure_kPa, speed_kph, sigmaX, sigmaY, sigmaGamma, ...
    pred.Fx_N, pred.Fy_N, pred.Mx_Nm, pred.My_Nm, pred.Mz_Nm, ...
    'VariableNames', {'Time_s','Kappa','Alpha_rad','Gamma_rad','KappaEff','AlphaEff_rad', ...
    'GammaEff_rad','Fz_N','Pressure_kPa','Speed_kph','SigmaX_m','SigmaY_m','SigmaGamma_m', ...
    'Fx_N','Fy_N','Mx_Nm','My_Nm','Mz_Nm'});
end

function v = getState(s, name, defaultValue)
if isfield(s, name)
    v = s.(name);
else
    v = defaultValue;
end
end

function [sx, sy, sg] = localSigma(model, Fz, pressure_kPa)
tr = model.transient;
dfz = (Fz - model.force.Fz0_N) ./ model.force.Fz0_N;
dpi = (pressure_kPa - tr.P0_kPa) ./ max(tr.P0_kPa, 1);
scale = 1 + tr.loadSlope .* dfz + tr.pressureSlope .* dpi;
sx = min(max(tr.sigmaX0_m .* scale, tr.minSigma_m), tr.maxSigma_m);
sy = min(max(tr.sigmaY0_m .* scale, tr.minSigma_m), tr.maxSigma_m);
sg = min(max(tr.sigmaGamma0_m .* scale, tr.minSigma_m), tr.maxSigma_m);
end
