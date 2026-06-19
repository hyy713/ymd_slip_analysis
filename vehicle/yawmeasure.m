function yaw=yawmeasure(cardata,yawdata,fourwheel_latforce,steerdata)
% yawmeasure  计算整车横摆力矩
%
% 符号约定（逆时针为负，顺时针为正）:
%   δ 右转为负，左转为正
%   r 顺时针(右转)为正，逆时针(左转)为负
%   Fy 向右为正，向左为负
%   Mz 顺时针回正为正，逆时针回正为负
%
% 前轴横摆力矩 = 侧向力贡献 + 回正力矩贡献
%   侧向力: M_Fy = F_FL*(a*cosδ_L + tf*sinδ_L) + F_FR*(a*cosδ_R - tf*sinδ_R)
%     右转示例: δ<0, cosδ≈1, sinδ≈负, Fy>0(向右)
%       M_Fy ≈ F_FL*(a - tf*|δ|) + F_FR*(a + tf*|δ|) ≈ (F_FL+F_FR)*a > 0 ✓
%   回正力矩: 前轮 Mz 直接作用在转向节上，贡献为 -Mz
%     右转: 前轮 α<0, Mz<0 → -Mz > 0, 帮助转向 ✓
%     左转: 前轮 α>0, Mz>0 → -Mz < 0, 帮助转向 ✓
%
% 后轴横摆力矩 = 侧向力贡献 + 回正力矩贡献
%   M_R = (F_RL+F_RR)*b + M_RL + M_RR
%     右转: 后轮 α>0, Fy<0(向左) → M_R<0, 稳定力矩 ✓
%           后轮 Mz>0 → +Mz 使 M_R 减小绝对值, 减弱过度转向 ✓

a=cardata.a;
b=cardata.b;
tf=cardata.frontTrackWidth*0.5;

stl=steerdata.L;
str=steerdata.R;

% 四轮侧向力
F_FL=fourwheel_latforce.Fy.FL;
F_FR=fourwheel_latforce.Fy.FR;
F_RL=fourwheel_latforce.Fy.RL;
F_RR=fourwheel_latforce.Fy.RR;

% 四轮回正力矩
M_FL=fourwheel_latforce.Mz.FL;
M_FR=fourwheel_latforce.Mz.FR;
M_RL=fourwheel_latforce.Mz.RL;
M_RR=fourwheel_latforce.Mz.RR;

% 前轴横摆力矩（侧向力 + 回正力矩）
M_F = F_FL*(a*cos(stl) + tf*sin(stl)) + F_FR*(a*cos(str) - tf*sin(str)) - M_FL - M_FR;

% 后轴横摆力矩（侧向力 + 回正力矩）
M_R = (F_RL+F_RR)*b + M_RL + M_RR;

% 总横摆力矩（逆时针为负，顺时针为正）
yaw.M = M_F - M_R;
yaw.latg = yawdata.latg;
