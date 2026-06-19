function fourwheel = tireangle(yawdata, steerdata, cardata)
% tireangle  基于运动学关系计算四轮轮胎侧偏角
%
% 输入结构体:
%   yawdata  — 运动学数据: .vx(纵向速度), .vy(侧向速度), .r(横摆角速度)
%   steerdata — 转向数据: .L(左前轮转角), .R(右前轮转角)
%   cardata   — 车辆参数: .a(质心到前轴), .b(质心到后轴),
%                         .frontTrackWidth(前轮距), .rearTrackWidth(后轮距)

% ===== 四轮侧偏角初始化 =====
fourwheel.FL = 0;
fourwheel.FR = 0;
fourwheel.RL = 0;
fourwheel.RR = 0;

% =========================================================================
%  侧偏角计算  α_i = Vy_i / Vx_i - δ_i
%
%  速度分量:
%              V_x,i           V_y,i
%   左前 FL:  vx - (t_f/2)*r   vy + a*r
%   右前 FR:  vx + (t_f/2)*r   vy + a*r
%   左后 RL:  vx - (t_r/2)*r   vy - b*r
%   右后 RR:  vx + (t_r/2)*r   vy - b*r
% =========================================================================

% --- yawdata ---
vx = yawdata.vx;    % 纵向速度
vy = yawdata.vy;    % 侧向速度
r  = yawdata.r;     % 横摆角速度 (由主函数从 R 算出)

% --- steerdata ---
delta_L = steerdata.L;   % 左前轮转角 (rad)
delta_R = steerdata.R;   % 右前轮转角 (rad)

% --- cardata ---
a  = cardata.a;               % 质心到前轴
b  = cardata.b;               % 质心到后轴
tf = cardata.frontTrackWidth; % 前轮距
tr = cardata.rearTrackWidth;  % 后轮距

% --- 左前轮 FL: α = δ_L - atan( (vy + a*r) / (vx - tf/2*r) ) ---
%   符号: 右转(δ为负, r为正) → α为负 → Fy为正(向右) ✓
Vx_FL = vx - (tf/2) * r;
Vy_FL = vy + a * r;
fourwheel.FL = delta_L - atan2(Vy_FL, Vx_FL);

% --- 右前轮 FR: α = δ_R - atan( (vy + a*r) / (vx + tf/2*r) ) ---
Vx_FR = vx + (tf/2) * r;
Vy_FR = vy + a * r;
fourwheel.FR = delta_R - atan2(Vy_FR, Vx_FR);

% --- 左后轮 RL: 0 - atan( (vy - b*r) / (vx - tr/2*r) ) ---
Vx_RL = vx - (tr/2) * r;
Vy_RL = vy - b * r;
fourwheel.RL = -atan2(Vy_RL, Vx_RL);

% --- 右后轮 RR: 0 - atan( (vy - b*r) / (vx + tr/2*r) ) ---
Vx_RR = vx + (tr/2) * r;
Vy_RR = vy - b * r;
fourwheel.RR = -atan2(Vy_RR, Vx_RR);