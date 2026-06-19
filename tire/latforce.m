function lat = latforce(wheelload, wheelangle, slipratio, gamma, pressure_kPa, speed_kph)
%LATFORCE 使用 Hoosier 43105 UniTire 模型计算四轮轮胎力。
%
%   lat = latforce(wheelload, wheelangle)
%   lat = latforce(wheelload, wheelangle, slipratio)
%   lat = latforce(wheelload, wheelangle, slipratio, gamma, pressure_kPa, speed_kph)
%
% 输入：
%   wheelload    垂向载荷 Fz [N]，可为标量，或含 .FL .FR .RL .RR 的结构体
%   wheelangle   侧偏角 alpha [rad]，可为标量，或含 .FL .FR .RL .RR 的结构体
%   slipratio    纵向滑移率 kappa [-]，可选，默认 0
%   gamma        外倾角 [rad]，可选，默认 0
%   pressure_kPa 胎压 [kPa]，可选，默认使用 Unitire 模型名义胎压
%   speed_kph    轮胎测试/车辆速度 [kph]，可选，默认使用 Unitire 模型名义速度
%
% 输出：
%   lat.Fy       侧向力 [N]
%   lat.Fx       纵向力 [N]
%   lat.Mx       翻转力矩 [N*m]
%   lat.My       滚动阻力矩 [N*m]
%   lat.Mz       回正力矩 [N*m]
%   lat.sumFy    四轮侧向力总和 [N]，仅结构体输入时输出
%
% 符号约定：
%   保持原 YMD 项目约定：正侧偏角产生负 Fy，负侧偏角产生正 Fy。
%   该约定与当前 Hoosier 43105 Unitire 模型一致。

arguments
    wheelload
    wheelangle
    slipratio = 0
    gamma = 0
    pressure_kPa = []
    speed_kph = []
end

model = loadUnitireModel();

if isstruct(wheelload) && isstruct(wheelangle)
    wheels = {'FL', 'FR', 'RL', 'RR'};
    for i = 1:numel(wheels)
        w = wheels{i};
        Fz = wheelload.(w);
        alpha = wheelangle.(w);
        kappa = getWheelValue(slipratio, w, 0);
        camber = getWheelValue(gamma, w, 0);
        pressure = getWheelValue(pressure_kPa, w, model.force.P0_kPa);
        speed = getWheelValue(speed_kph, w, model.force.V0_kph);

        pred = predict_hoosier43105_unitire(model, kappa, alpha, Fz, camber, pressure, speed);
        lat.Fy.(w) = pred.Fy_N(1);
        lat.Fx.(w) = pred.Fx_N(1);
        lat.Mx.(w) = pred.Mx_Nm(1);
        lat.My.(w) = pred.My_Nm(1);
        lat.Mz.(w) = pred.Mz_Nm(1);
    end

    lat.sumFy = lat.Fy.FL + lat.Fy.FR + lat.Fy.RL + lat.Fy.RR;
    lat.sumFx = lat.Fx.FL + lat.Fx.FR + lat.Fx.RL + lat.Fx.RR;
else
    Fz = wheelload;
    alpha = wheelangle;
    kappa = slipratio;
    camber = gamma;
    if isempty(pressure_kPa)
        pressure_kPa = model.force.P0_kPa + zeros(size(Fz));
    end
    if isempty(speed_kph)
        speed_kph = model.force.V0_kph + zeros(size(Fz));
    end

    pred = predict_hoosier43105_unitire(model, kappa, alpha, Fz, camber, pressure_kPa, speed_kph);
    lat.Fy = reshape(pred.Fy_N, size(Fz));
    lat.Fx = reshape(pred.Fx_N, size(Fz));
    lat.Mx = reshape(pred.Mx_Nm, size(Fz));
    lat.My = reshape(pred.My_Nm, size(Fz));
    lat.Mz = reshape(pred.Mz_Nm, size(Fz));
end
end

function model = loadUnitireModel()
%LOADUNITIREMODEL 从 YMD 项目内部加载已拟合的 Hoosier 43105 Unitire 模型。
persistent cachedModel
if ~isempty(cachedModel)
    model = cachedModel;
    return;
end

thisDir = fileparts(mfilename('fullpath'));
modelPath = fullfile(thisDir, 'unitire_output', 'hoosier_43105_unitire_model.mat');
if ~exist(modelPath, 'file')
    error('latforce:ModelMissing', ...
        '未找到 Unitire 模型文件：%s。请确认 unitire_output 文件夹已复制到 ymd_slip_analysis。', modelPath);
end

s = load(modelPath, 'model');
cachedModel = s.model;
model = cachedModel;
end

function value = getWheelValue(inputValue, wheelName, defaultValue)
%GETWHEELVALUE 支持标量、空值和四轮结构体三种输入形式。
if isempty(inputValue)
    value = defaultValue;
elseif isstruct(inputValue)
    value = inputValue.(wheelName);
else
    value = inputValue;
end
end
