% =========================================================================
%  BuckBoost_MPC_Sim.m
%  基于 BuckBoost_MPC.c / BuckBoost_MPC.h 的 MATLAB 仿真
%  参考 Control\前馈\MatLab\linear.m 与 LUT.m 的风格
%
%  MPC 前馈核心公式 (来自 BuckBoost_MPC.c):
%      output = (target / (input * eta)) * full_duty * k_ff
%  其中:
%      eta       = 变换器效率 (默认 0.98)
%      full_duty = 满量程占空比比较值 (对应 D=1.0)
%      k_ff      = 前馈增益系数 (0~1.2), 默认 1.0
%      target    = 目标输出电压
%      input     = 当前输入电压
% =========================================================================

clear; clc; close all;

%% ---------------------- 参数定义 (对应 Buck_MPC_t) ----------------------
target    = 24.0;     % 目标输出电压 [V]
eta       = 0.98;     % 变换器效率
full_duty = 1000.0;   % 满量程占空比比较值 (例如 PWM 计数 0~1000)
k_ff_set  = [0.8, 0.9, 1.0, 1.05, 1.1];   % 前馈增益系数扫描集
colors    = lines(length(k_ff_set));

%% ======================== Part 1: 静态扫描特性 ========================
%  复刻 linear.m / LUT.m 的风格: 扫描输入范围, 观察前馈输出与积分输出
input_range = linspace(1, 60, 500);     % 输入电压范围 [V], 避免除零
dt = input_range(2) - input_range(1);

figure('Position', [100, 100, 1000, 600]);

% --- 1.1 前馈占空比输出 ---
subplot(1, 2, 1);
hold on;
for i = 1:length(k_ff_set)
    k_ff = k_ff_set(i);
    % 核心公式: D = (Vout_target / (Vin * eta)) * Dmax * k_ff
    duty = (target ./ (input_range * eta)) * full_duty * k_ff;
    plot(input_range, duty, 'LineWidth', 2, 'Color', colors(i,:), ...
        'DisplayName', ['k\_ff=', num2str(k_ff)]);
end
grid on;
xlabel('输入电压 Vin (V)', 'FontSize', 12);
ylabel('前馈占空比输出 (counts)', 'FontSize', 12);
title(['BuckBoost MPC前馈输出: Target=', num2str(target), 'V, \eta=', num2str(eta)], 'FontSize', 13);
plot([1, 60], [0, 0], 'k--', 'LineWidth', 1);
plot([target, target], get(gca, 'YLim'), 'r--', 'LineWidth', 1);   % Vin=target 参考线
legend('Location', 'northeast');
hold off;

% --- 1.2 积分输出 (对应 linear.m 中的积分子图) ---
subplot(1, 2, 2);
hold on;
for i = 1:length(k_ff_set)
    k_ff = k_ff_set(i);
    duty = (target ./ (input_range * eta)) * full_duty * k_ff;
    integral_output = cumsum(duty) * dt;
    plot(input_range, integral_output, 'LineWidth', 2, 'Color', colors(i,:), ...
        'DisplayName', ['k\_ff=', num2str(k_ff)]);
end
grid on;
xlabel('输入电压 Vin (V)', 'FontSize', 12);
ylabel('Integral Output (积分输出)', 'FontSize', 12);
title(['积分量输出: Target=', num2str(target), 'V'], 'FontSize', 13);
plot([1, 60], [0, 0], 'k--', 'LineWidth', 1);
plot([target, target], get(gca, 'YLim'), 'r--', 'LineWidth', 1);
legend('Location', 'northeast');
hold off;

%% ======================== Part 4: Boost 前馈静态扫描特性 ========================
%  对应 Boost_MPC_Update 修改后的核心公式 (来自 BuckBoost_MPC.c):
%      Boost: Vout = Vin*eta / (1-D)  =>  D = 1 - Vin*eta / Vout
%  限幅: [0, 0.99*full_duty), 占空比不可达满量程(否则电感饱和失控)
%
%  扫描目标电压范围, 观察 Boost 前馈输出与积分输出
%  (Vin 固定, 扫描 Vout_target: Boost 模式下目标恒 > 输入)

Vin_boost   = 12.0;                          % Boost 输入电压 [V] (固定)
target_range = linspace(Vin_boost+0.5, 60, 500); % 目标电压范围 (必须 > Vin)
dt_b = target_range(2) - target_range(1);

figure('Position', [100, 100, 1000, 600]);

% --- 4.1 前馈占空比输出 ---
subplot(1, 2, 1);
hold on;
for i = 1:length(k_ff_set)
    k_ff = k_ff_set(i);
    % Boost核心公式: D = (1 - Vin*eta/Vout) * Dmax * k_ff
    duty_boost = (1.0 - (Vin_boost * eta ./ target_range)) * full_duty * k_ff;
    % 限幅 [0, 0.99*full_duty)
    duty_boost = max(min(duty_boost, 0.99*full_duty), 0.0);
    plot(target_range, duty_boost, 'LineWidth', 2, 'Color', colors(i,:), ...
        'DisplayName', ['k\_ff=', num2str(k_ff)]);
end
grid on;
xlabel('目标电压 Vout (V)', 'FontSize', 12);
ylabel('前馈占空比输出 (counts)', 'FontSize', 12);
title(['Boost MPC前馈输出: Vin=', num2str(Vin_boost), 'V, \eta=', num2str(eta)], 'FontSize', 13);
plot([Vin_boost, Vin_boost], get(gca, 'YLim'), 'r--', 'LineWidth', 1);  % Vout=Vin 参考线(分界)
legend('Location', 'southeast');
hold off;

% --- 4.2 积分输出 (对应 Part 1 的积分子图) ---
subplot(1, 2, 2);
hold on;
for i = 1:length(k_ff_set)
    k_ff = k_ff_set(i);
    duty_boost = (1.0 - (Vin_boost * eta ./ target_range)) * full_duty * k_ff;
    duty_boost = max(min(duty_boost, 0.99*full_duty), 0.0);
    integral_boost = cumsum(duty_boost) * dt_b;
    plot(target_range, integral_boost, 'LineWidth', 2, 'Color', colors(i,:), ...
        'DisplayName', ['k\_ff=', num2str(k_ff)]);
end
grid on;
xlabel('目标电压 Vout (V)', 'FontSize', 12);
ylabel('Integral Output (积分输出)', 'FontSize', 12);
title(['Boost 积分量输出: Vin=', num2str(Vin_boost), 'V'], 'FontSize', 13);
plot([Vin_boost, Vin_boost], get(gca, 'YLim'), 'r--', 'LineWidth', 1);
legend('Location', 'southeast');
hold off;

%% ======================== Part 2: 效率影响分析 ========================
%  对比不同 eta 下的前馈特性, 验证查表补偿效率的必要性
eta_set = [0.85, 0.90, 0.95, 0.98, 1.00];
colors2 = parula(length(eta_set));
k_ff = 1.0;

figure('Position', [150, 150, 900, 500]);
hold on;
for i = 1:length(eta_set)
    duty = (target ./ (input_range * eta_set(i))) * full_duty * k_ff;
    plot(input_range, duty, 'LineWidth', 2, 'Color', colors2(i,:), ...
        'DisplayName', ['\eta=', num2str(eta_set(i))]);
end
grid on;
xlabel('输入电压 Vin (V)', 'FontSize', 12);
ylabel('前馈占空比输出 (counts)', 'FontSize', 12);
title(['效率\eta对前馈输出的影响: Target=', num2str(target), 'V, k\_ff=', num2str(k_ff)], 'FontSize', 13);
plot([target, target], get(gca, 'YLim'), 'r--', 'LineWidth', 1);
legend('Location', 'northeast');
hold off;

%% ======================== Part 3: 动态响应仿真 ========================
%  模拟输入电压阶跃变化, 验证前馈对输入扰动的即时响应能力
%  闭环反馈使用简单 PI 控制, 与前馈叠加, 展示前馈加快瞬态响应的作用

Ts   = 1e-4;                    % 仿真步长 [s]
tEnd = 0.5;                     % 仿真时长 [s] = 500ms, 延长以观察纯I收敛
t    = (0:Ts:tEnd)';
N    = length(t);

% 输入电压波形: 不同区间内做阶跃变化
Vin = zeros(N, 1);
Vin(t < 0.05)                  = 18.0;   % 0~50ms  : 18V
Vin(t >= 0.05 & t < 0.15)      = 12.0;   % 50~150ms: 12V (跌落)
Vin(t >= 0.15 & t < 0.30)      = 30.0;   % 150~300ms: 30V (跳升)
Vin(t >= 0.30)                 = 24.0;   % 300ms~  : 24V (= target)

% ---------- 仅前馈 (开环) ----------
k_ff  = 1.0;
eta_m = 0.98;
D_ff  = (target ./ (Vin * eta_m)) * 1.0 * k_ff;   % 归一化占空比 0~1
D_ff  = max(min(D_ff, 1.0), 0.0);                  % 限幅

% ---------- 控制器参数 ----------
Kp = 0.05;  Ki = 20.0;          % 比例/积分系数 (针对归一化占空比)

% ---------- 各算法输出缓冲 ----------
Vout_ff    = zeros(N, 1);       % 仅前馈(开环)
Vout_i     = zeros(N, 1);       % 仅 I 闭环
Vout_pi    = zeros(N, 1);       % 仅 PI 闭环
Vout_ff_i  = zeros(N, 1);       % 前馈 + I
Vout_ff_pi = zeros(N, 1);       % 前馈 + PI

int_i      = 0.0;   % I 闭环积分量
int_pi     = 0.0;   % PI 闭环积分量
int_ff_i   = 0.0;   % 前馈+I 积分量
int_ff_pi  = 0.0;   % 前馈+PI 积分量

% 简化被控对象模型: Vout = Vin * eta * D (Buck 区近似模型)
for n = 2:N
    % 前馈占空比 (开环, 即时跟随输入)
    D_open = (target / (Vin(n) * eta_m)) * k_ff;
    D_open = max(min(D_open, 1.0), 0.0);

    % 误差
    err_i      = target - Vout_i(n-1);
    err_pi     = target - Vout_pi(n-1);
    err_ff_i   = target - Vout_ff_i(n-1);
    err_ff_pi  = target - Vout_ff_pi(n-1);

    % 积分累积
    int_i     = int_i     + err_i     * Ts;
    int_pi    = int_pi    + err_pi    * Ts;
    int_ff_i  = int_ff_i  + err_ff_i  * Ts;
    int_ff_pi = int_ff_pi + err_ff_pi * Ts;

    % 占空比计算
    D_i      = Ki * int_i;
    D_pi     = Kp * err_pi  + Ki * int_pi;
    D_ff_i   = D_open + Ki * int_ff_i;
    D_ff_pi  = D_open + Kp * err_ff_pi + Ki * int_ff_pi;

    % 限幅 0~1
    D_i      = max(min(D_i,      1.0), 0.0);
    D_pi     = max(min(D_pi,     1.0), 0.0);
    D_ff_i   = max(min(D_ff_i,   1.0), 0.0);
    D_ff_pi  = max(min(D_ff_pi,  1.0), 0.0);

    % 被控对象输出
    Vout_ff(n)    = Vin(n) * eta_m * D_open;
    Vout_i(n)     = Vin(n) * eta_m * D_i;
    Vout_pi(n)    = Vin(n) * eta_m * D_pi;
    Vout_ff_i(n)  = Vin(n) * eta_m * D_ff_i;
    Vout_ff_pi(n) = Vin(n) * eta_m * D_ff_pi;
end

% ---------- 绘图 ----------
figure('Position', [200, 100, 1000, 700]);

subplot(2,1,1);
plot(t*1000, Vin, 'k-', 'LineWidth', 1.5); hold on;
yline(target, 'r--', 'Target', 'LineWidth', 1.5);
grid on;
xlabel('时间 (ms)', 'FontSize', 12);
ylabel('输入电压 (V)', 'FontSize', 12);
title('输入电压阶跃波形', 'FontSize', 13);
legend('Vin', 'Target', 'Location', 'best');
hold off;

subplot(2,1,2);
plot(t*1000, Vout_ff,    'b-',  'LineWidth', 1.5); hold on;
plot(t*1000, Vout_i,     'g-',  'LineWidth', 1.5);
plot(t*1000, Vout_pi,    'c-',  'LineWidth', 1.5);
plot(t*1000, Vout_ff_i,  'm-',  'LineWidth', 1.5);
plot(t*1000, Vout_ff_pi, 'r-',  'LineWidth', 2);
yline(target, 'k--', 'LineWidth', 1);
grid on;
xlabel('时间 (ms)', 'FontSize', 12);
ylabel('输出电压 (V)', 'FontSize', 12);
title('BuckBoost MPC前馈动态响应对比', 'FontSize', 13);
legend('仅前馈(开环)', '仅I闭环', '仅PI闭环', '前馈+I', '前馈+PI', 'Target', 'Location', 'best');
hold off;
