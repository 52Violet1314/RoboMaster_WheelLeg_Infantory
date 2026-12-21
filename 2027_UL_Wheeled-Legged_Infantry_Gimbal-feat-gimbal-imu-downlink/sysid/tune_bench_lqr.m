function result = tune_bench_lqr(weights)
% TUNE_BENCH_LQR 用独立遥控台架的辨识模型离线重算 1 ms 离散 LQR。
% 改下面的默认 Q/R 后运行 tune_bench_lqr，或用名称参数临时覆盖。
% tune_bench_lqr(YawQ=diag([1097.39368998628, 1.23456790123457]))
arguments
    % Q 的状态顺序为角度 [rad]、角速度 [rad/s]；R 对应转矩 [N*m]。
    weights.YawQ (2,2) double = diag([5486.97, 1.23456790123457])
    weights.YawR (1,1) double = 12.7551020408163
    weights.PitchQ (2,2) double = diag([1000, 3.30578512396694])
    weights.PitchR (1,1) double = 39.5061728395062
end

% 由 fit_bench_dynamics 保存的 yaw_lqr_soft_release.mat 与 pitch_edge_dynamics.mat 冻结。
% Pitch 宽区模型未通过独立速度预测验收，其增益仅复现现有台架候选。
yaw_Ad = [0.999999390542637, 0.000999132227499562; -0.00121856200219315, 0.998264754011352];
yaw_Bd = [3.33247431747525e-05; 0.0666301996487773];
pitch_Ad = [1.00002092038001, 0.00100000697344427; 0.041840905911161, 1.00002092036799];
pitch_Bd = [3.52131012001255e-05; 0.0704264479562353];

result.yaw = ComputeGain("yaw", yaw_Ad, yaw_Bd, weights.YawQ, weights.YawR);
result.pitch = ComputeGain("pitch", pitch_Ad, pitch_Bd, weights.PitchQ, weights.PitchR);
fprintf('仅离线计算，极点按名义离散模型计算。Pitch 宽区模型未通过独立速度预测验收。\n');
end

function axis = ComputeGain(name, Ad, Bd, Q, R)
assert(isreal(Q) && all(isfinite(Q(:))) && isequal(Q,Q.') && all(eig(Q) >= 0), ...
    '%s Q 须为有限的实对称半正定矩阵', name);
assert(isreal(R) && isfinite(R) && R > 0, '%s R 须为有限正数', name);
[K,~,poles] = dlqr(Ad,Bd,Q,R);
axis = struct('Q',Q,'R',R,'K',K,'nominal_poles',poles);
fprintf('%s Q=[%.12g %.12g; %.12g %.12g]，R=%.12g，名义最大极点模=%.6f\n', ...
    name, Q(1,1), Q(1,2), Q(2,1), Q(2,2), R, max(abs(poles)));
fprintf('config.%s.k_angle = %.10ef;\nconfig.%s.k_speed = %.10ef;\n', name, K(1), name, K(2));
end
