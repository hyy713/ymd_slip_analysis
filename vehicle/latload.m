function wheelload = latload(cardata, yawdata)
% latload  计算四轮垂直载荷（含侧向载荷转移）
%
% 输入:
%   cardata - 车辆参数结构体（来自 data()）
%   yawdata - 运动学数据（含 .latg 侧向加速度）
%
% 输出:
%   wheelload - 结构体，含 .FL .FR .RL .RR 四轮垂直载荷 (N)
%
% 载荷转移模型:
%   簧载质量通过前后侧倾刚度分配，经侧倾中心高度传递
%   非簧载质量通过侧倾中心高度直接传递

g = 9.81;  % 重力加速度 (m/s²)
ay = yawdata.latg;

% 侧倾刚度比
kPhi = cardata.frontRollStiffness / ...
       (cardata.frontRollStiffness + cardata.rearRollStiffness);

% --- 簧载质量载荷转移 ---
% 前轴: ay·Ms·[kPhi·h_cog + (1-kPhi)·h_rcF] / tf
wf_s = ay * cardata.sprungMass * ...
       (kPhi * cardata.cogHeight + ...
        (1 - kPhi) * cardata.frontRollCenterHeight) / ...
       cardata.frontTrackWidth;

% 后轴: ay·Ms·[kPhi·h_cog + kPhi·h_rcR] / tr
wf_r = ay * cardata.sprungMass * ...
       ((1 - kPhi) * cardata.cogHeight + ...
        kPhi * cardata.rearRollCenterHeight) / ...
       cardata.rearTrackWidth;

% --- 非簧载质量载荷转移 ---
% 前/后非簧载质心近似在侧倾中心高度
wu_f = ay * cardata.unsprungmass * 2 * cardata.frontRollCenterHeight / ...
       cardata.frontTrackWidth;
wu_r = ay * cardata.unsprungmass * 2 * cardata.rearRollCenterHeight / ...
       cardata.rearTrackWidth;

% 总载荷转移
wf_f = wf_s + wu_f;
wf_r = wf_r + wu_r;

% --- 静态轮荷 + 动态转移 ---
static_f = cardata.unsprungmass + cardata.sprungMass * cardata.frontAxleLoadRatio / 2;
static_r = cardata.unsprungmass + cardata.sprungMass * (1 - cardata.frontAxleLoadRatio) / 2;

wheelload.FL = max(g * static_f + wf_f, 0);
wheelload.FR = max(g * static_f - wf_f, 0);
wheelload.RL = max(g * static_r + wf_r, 0);
wheelload.RR = max(g * static_r - wf_r, 0);
end