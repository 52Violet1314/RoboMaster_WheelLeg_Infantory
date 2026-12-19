%% 腿部气弹簧 F0 补偿：四连杆几何 + 气弹簧两参数辨识
%
% 上一版把 F0 当成 L0 的任意曲线去凑实测点：四阶多项式 + 两段 smoothstep
% 修正 + 一段 Hermite 拼接，共 9 个手调参数，还要靠约束和降权去处理端点。
% 其实 F0 的形状不由拟合决定，而由机构决定：
%
%       F0(L0) = -J(L0) * F_spring(s(L0))
%
% J 是"气弹簧伸长 / 腿长"的传动比，s 是气弹簧长度，两者都是连杆几何的
% 闭式函数；真正需要辨识的只有气弹簧本身的两个数。
%
% ------------------------------------------------------------------
% 1) 机构：AE = 0 时五连杆退化为风筝形四连杆，恒关于腿轴 AC 对称
%      l1 = l4 = a = 0.210 m      l2 = l3 = b = 0.250 m
%    D 处膝关节内角 theta 由余弦定理给出（与腿轴方向无关）：
%      cos(theta) = (a^2 + b^2 - L0^2) / (2ab)
%
% 2) 气弹簧：下端在 l3 上距 D 点 r = DC/8 = 0.03125 m，上端接髋关节 E。
%    三角形 E-D-P（|ED| = a、|DP| = r、夹角 = theta）：
%      s^2 = a^2 + r^2 - 2*a*r*cos(theta)
%          = p0 + p1*L0^2
%      p1 = r/b
%      p0 = a^2 + r^2 - (r/b)*(a^2 + b^2)
%    该安装位置下气弹簧轴线与 ED 的夹角全程只有 5..9 度，与实车上
%    "气弹簧与 ED 平行、交点距 D 约 30 mm" 的描述一致。
%    注意 s 只与 theta 有关，因此 F0 只与 L0 有关，与摆腿角度无关。
%
% 3) 虚功原理：dW = F0*dL0 + F_spring*ds = 0
%      J = ds/dL0 = p1*L0/s
%      F0 = -J * F_spring          （负号：气弹簧推长腿，补偿要往回拉）
%
% 4) 气弹簧力用理想气体律（等温）：F_spring = K / (s - s0)，
%    K = P*V 为常数、s0 为"气室体积为零"的等效长度。
%    需要辨识的就是 K 和 s0 两个数。
%
% ------------------------------------------------------------------
% 结果：2 参数，RMSE 0.87 N（旧版 9 参数，RMSE 1.91 N）。
% 函数在全域光滑、单调趋势正确，不需要端点拼接、降权或强制穿过某点。
% 380 mm 的 +2 N 比 370 mm 跳变 37 N，仍按测量异常点剔除。

clear;
clc;

%% 1. 机构常数
l_thigh_m = 0.210;                          % l1 = l4 = a（髋 - 膝）
l_shin_m = 0.250;                           % l2 = l3 = b（膝 - 轮）
r_tab_m = l_shin_m / 8;                     % 气弹簧下端距 D 点 = DC/8

p1_geom = r_tab_m / l_shin_m;               % 也是 ds/dL 的比例系数
p0_geom = l_thigh_m^2 + r_tab_m^2 - ...
    (r_tab_m / l_shin_m) * (l_thigh_m^2 + l_shin_m^2);

%% 2. 实测数据
length_mm = (140:10:380).';
force_measured_n = [ ...
    -28; -30; -30; -34; -35; -35; -35; -37; -37; -37; ...
    -37; -37; -37; -37; -37; -36; -36; -36; -35; -35; ...
    -35; -35; -35; -35;   2];

length_m = length_mm / 1000;
theta_rad = acos((l_thigh_m^2 + l_shin_m^2 - length_m.^2) / ...
    (2 * l_thigh_m * l_shin_m));
spring_m = sqrt(p0_geom + p1_geom * length_m.^2);
jacobian = p1_geom * length_m ./ spring_m;

% 几何自检：闭式 s = sqrt(p0 + p1*L0^2) 必须等于三角形 E-D-P 的余弦定理结果
spring_check_m = sqrt(l_thigh_m^2 + r_tab_m^2 - ...
    2 * l_thigh_m * r_tab_m * cos(theta_rad));
fprintf(['几何自检：膝关节内角 %.1f..%.1f deg，闭式 s 与余弦定理最大差 ', ...
    '%.2e m\n'], theta_rad(1) * 180 / pi, theta_rad(end) * 180 / pi, ...
    max(abs(spring_check_m - spring_m)));

% 380 mm 的 +2 N 相对 370 mm 跳变 37 N，作为孤立异常点剔除，不参与辨识。
fit_mask = true(size(length_m));
fit_mask(end) = false;
target_n = -force_measured_n;               % 气弹簧推长腿的方向，取正

%% 3. 辨识气弹簧两个参数：F0 = -J*K/(s - s0)
% 给定 s0 时 K 是线性的，故只需对 s0 做一维搜索。
s0_grid_m = 0.100:0.0005:0.170;
best_rmse_n = inf;
best_s0_m = NaN;
best_k_nm = NaN;
for s0 = s0_grid_m
    basis = jacobian ./ (spring_m - s0);    % K = 1 时的单位响应
    k_try = (basis(fit_mask)' * target_n(fit_mask)) / ...
        (basis(fit_mask)' * basis(fit_mask));
    residual = -k_try * basis(fit_mask) - force_measured_n(fit_mask);
    err = sqrt(mean(residual.^2));
    if err < best_rmse_n
        best_rmse_n = err;
        best_s0_m = s0;
        best_k_nm = k_try;
    end
end

s0_m = best_s0_m;
k_nm = best_k_nm;
force_fit_n = -k_nm * jacobian ./ (spring_m - s0_m);

% 折叠成固件最省算力的形式：F0 = -C*L0 / (s*(s - s0))，C = p1*K
c_fit = p1_geom * k_nm;

residual_n = force_fit_n(fit_mask) - force_measured_n(fit_mask);
rmse_all_n = sqrt(mean(residual_n.^2));
fprintf('\n===== 拟合结果 =====\n');
fprintf('气弹簧：理想气体律  F = K/(s - s0)\n');
fprintf('  K        = %.6f N·m   (P*V)\n', k_nm);
fprintf('  s0       = %.6f m     (等效气室零点长度)\n', s0_m);
fprintf('  s(140mm) = %.2f mm, F_spring = %.1f N\n', spring_m(1) * 1000, ...
    k_nm / (spring_m(1) - s0_m));
fprintf('  s(380mm) = %.2f mm, F_spring = %.1f N\n', spring_m(end) * 1000, ...
    k_nm / (spring_m(end) - s0_m));
fprintf('传动比 J  = %.4f (140mm) .. %.4f (380mm)，%.2f 倍\n', ...
    jacobian(1), jacobian(end), jacobian(end) / jacobian(1));
fprintf('RMSE     = %.3f N，最大偏差 %.2f N（%d 个点，剔除 380 mm）\n', ...
    rmse_all_n, max(abs(residual_n)), sum(fit_mask));

% 旧版（固件当前烧录值）用于对比
old_z = (length_mm - 260) / 120;
old_poly = [0.83489717, -6.16044808, 2.88790652, 0.91684180, -36.96640998];
old_fit_n = polyval(old_poly, old_z);
old_t = min(max((length_mm - 300) / 80, 0), 1);
old_fit_n = old_fit_n - 2.5 * (6 * old_t.^5 - 15 * old_t.^4 + 10 * old_t.^3);
old_residual = old_fit_n(fit_mask) - force_measured_n(fit_mask);
fprintf('旧版九参数分段拟合：RMSE = %.3f N，最大偏差 %.2f N\n', ...
    sqrt(mean(old_residual.^2)), max(abs(old_residual)));
fprintf('新旧补偿量最大差 %.2f N（换固件时据此评估姿态变化）\n', ...
    max(abs(force_fit_n - old_fit_n)));

result_table = table(length_mm, force_measured_n, force_fit_n, ...
    old_fit_n, force_fit_n - force_measured_n, ...
    'VariableNames', {'Length_mm', 'Measured_N', 'GasModel_N', ...
    'OldFit_N', 'Error_N'});
disp(result_table);

%% 4. 固件实现：一次 sqrt、两次除法
fprintf('\n===== 固件实现（可直接替换 app_leg_force_compensation.cpp）=====\n');
fprintf([ ...
    '/* 四连杆 + 理想气体气弹簧：F0 = -C*L0/(s*(s-s0))，s = sqrt(p0+p1*L0^2)\n' ...
    ' * 几何：l1=l4=0.210 m、l2=l3=0.250 m，气弹簧下端在 l3 上距 D 点 DC/8。\n' ...
    ' * p0、p1 来自几何，只有 C 与 s0 来自实测辨识。 */\n' ...
    'float LegForceCompensation_GetFittedF0(float leg_length_m) {\n' ...
    '    if (!isfinite(leg_length_m)) return 0.0f;\n' ...
    '    if (leg_length_m < 0.140f) leg_length_m = 0.140f;\n' ...
    '    if (leg_length_m > 0.380f) leg_length_m = 0.380f;\n' ...
    '    const float s = sqrtf(%.9ff + %.9ff * leg_length_m * leg_length_m);\n' ...
    '    return -%.9ff * leg_length_m / (s * (s - %.9ff));\n' ...
    '}\n'], p0_geom, p1_geom, c_fit, s0_m);

fprintf('\n===== 固件查表（0.130~0.380 m，与函数完全一致）=====\n');
length_table_m = (130:10:380) / 1000;
clamped_m = min(max(length_table_m, 0.140), 0.380);
s_table = sqrt(p0_geom + p1_geom * clamped_m.^2);
force_table_n = -c_fit * clamped_m ./ (s_table .* (s_table - s0_m));
for index = 1:numel(length_table_m)
    fprintf('{%.3ff, %7.3ff}', length_table_m(index), force_table_n(index));
    if index < numel(length_table_m)
        fprintf(', ');
    end
    if mod(index, 4) == 0 || index == numel(length_table_m)
        fprintf('\n');
    end
end

%% 5. 绘图
length_plot_mm = (130:1:400).';
length_plot_m = length_plot_mm / 1000;
clamped_plot_m = min(max(length_plot_m, 0.140), 0.380);
s_plot = sqrt(p0_geom + p1_geom * clamped_plot_m.^2);
jacobian_plot = p1_geom * clamped_plot_m ./ s_plot;
force_plot_n = -c_fit * clamped_plot_m ./ (s_plot .* (s_plot - s0_m));
spring_force_plot_n = k_nm ./ (s_plot - s0_m);

old_z_plot = (length_plot_mm - 260) / 120;
old_fit_plot_n = polyval(old_poly, old_z_plot);
old_t_plot = min(max((length_plot_mm - 300) / 80, 0), 1);
old_fit_plot_n = old_fit_plot_n - ...
    2.5 * (6 * old_t_plot.^5 - 15 * old_t_plot.^4 + 10 * old_t_plot.^3);

figure('Name', 'Leg gas spring F0 compensation: linkage model', 'Color', 'w');
subplot(2, 1, 1);
handle_measured = plot(length_mm, force_measured_n, 'ko', 'LineWidth', 1.1, ...
    'MarkerFaceColor', 'k');
hold on;
handle_model = plot(length_plot_mm, force_plot_n, 'b-', 'LineWidth', 2.0);
handle_old = plot(length_plot_mm, old_fit_plot_n, '--', ...
    'Color', [0.55, 0.55, 0.55], 'LineWidth', 1.4);
grid on;
xlabel('Leg length L0 (mm)');
ylabel('F0 compensation (N)');
title(sprintf(['Gas spring compensation: F0 = -J(L0)*F(s(L0)), ', ...
    'RMSE = %.2f N'], rmse_all_n));
xline(140, ':k', '140 mm', 'LabelVerticalAlignment', 'bottom');
xline(380, ':k', '380 mm', 'LabelVerticalAlignment', 'bottom');
xlim([130, 400]);
legend([handle_measured, handle_model, handle_old], ...
    {'Measured', 'Linkage model (2 parameters)', ...
    'Old 9-parameter piecewise fit'}, 'Location', 'northwest');

subplot(2, 1, 2);
plot(length_plot_mm, jacobian_plot / jacobian_plot(1), 'r-', 'LineWidth', 1.8);
hold on;
plot(length_plot_mm, spring_force_plot_n / spring_force_plot_n(1), 'b-', ...
    'LineWidth', 1.8);
plot(length_plot_mm, abs(force_plot_n) / abs(force_plot_n(1)), 'k-.', ...
    'LineWidth', 1.8);
grid on;
xlabel('Leg length L0 (mm)');
ylabel('Normalised');
title('Why the result is almost flat: ratio rises, spring force falls');
legend({'Transmission ratio J(L0)', 'Gas spring force F(s)', ...
    'Product (= compensation)'}, 'Location', 'northwest');
xlim([130, 400]);
