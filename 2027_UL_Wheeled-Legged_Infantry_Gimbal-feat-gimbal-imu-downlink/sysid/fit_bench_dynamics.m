function model = fit_bench_dynamics(training_csv, validation_csv, output_file, angle_window_deg)
%FIT_BENCH_DYNAMICS Identify one bench axis from independent RTT runs in SI.
% Torque is the drive's reported torque, expressed at the joint with the
% verified bench mapping (1:1 and positive). No external torque calibration
% is implied. The model is intended for the isolated bench controller.
arguments
    training_csv (1,1) string
    validation_csv (1,1) string
    output_file (1,1) string = ""
    angle_window_deg (1,2) double = [-inf, inf]
end

assert(angle_window_deg(1) < angle_window_deg(2), 'The angle window must be in increasing order.');
train = loadRun(training_csv, "i", angle_window_deg);
test = loadRun(validation_csv, "j", angle_window_deg);
assert(train.axis == test.axis, 'Training and validation must use the same axis.');
score = inf(1,7);
estimates = cell(1,7);
% Profile effective torque-to-IMU timing using only the training run.
for delay = 0:6
    [Afit, bfit] = windowEquations(train, delay);
    if size(Afit, 1) < 40 || rank(Afit) < size(Afit, 2), continue; end
    fit = solveTorque(Afit,bfit);
    if fit(1) <= 1e-5, continue; end
    stick = fitStiction(train,fit);
    [short,~] = replaySpeed(train, fit, delay, 6, stick);
    [long,~] = replaySpeed(train, fit, delay, 20, stick);
    score(delay+1) = short + 0.35*long + sqrt(mean((Afit*fit-bfit).^2));
    estimates{delay+1} = fit;
end
[best, index] = min(score);
assert(isfinite(best), 'Insufficient independent training windows for a physical fit.');
lag = index-1;
coef = estimates{index};
[X, y] = windowEquations(train, lag);
[V, v] = windowEquations(test, lag);
assert(size(V, 1) >= 20 && rank(V) == size(V, 2), 'Insufficient independent validation windows.');
validation_error = v - V*coef;
baseline = v - V(:,4:end)*coef(4:end);
rmse = @(x) sqrt(mean(x.^2));

model = struct;
model.axis = train.axis;
model.training_csv = training_csv;
model.validation_csv = validation_csv;
model.requested_angle_window_deg = angle_window_deg;
model.parameter_names = ["J_kg_m2", "B_Nm_s_rad", "Fc_Nm", "bias_Nm", "sin_Nm", "cos_Nm"];
if train.axis == "p", model.parameter_names(end) = []; end
model.coefficients = coef;
model.J = coef(1);
model.Bviscous = coef(2);
model.Fc = coef(3);
model.torque_feedback_source = "motor drive estimate (not externally calibrated)";
model.angle_reference = "sign-mapped external IMU";
if model.axis == "y", model.angle_reference = "external IMU angle, anchored by initial motor angle"; end
model.training = runStats(train);
model.validation = runStats(test);
model.train_window_rmse_Nm = rmse(y-X*coef);
model.validation_window_rmse_Nm = rmse(validation_error);
model.validation_gravity_only_rmse_Nm = rmse(baseline);
model.condition_scaled = cond(X ./ sqrt(mean(X.^2,1)));
model.training_windows = size(X, 1);
model.validation_windows = size(V, 1);
model.effective_torque_to_imu_delay_ms = 10*lag;
model.delay_training_scores = score;
model.static_holding_envelope = fitStiction(train,coef);
[model.validation_speed_rmse_60ms_rad_s, model.validation_constant_speed_rmse_60ms_rad_s] = ...
    replaySpeed(test, coef, lag, 6, model.static_holding_envelope);
[model.validation_speed_rmse_200ms_rad_s, ~] = replaySpeed(test, coef, lag, 20, model.static_holding_envelope);
model.independent_validation_coefficients = solveTorque(V, v);
model.breakaway = findBreakaway([train.data; test.data], [train.q; test.q], coef, train.axis);
model.friction_by_speed = frictionBySpeed([X;V], [y;v], coef);

% The existing feedforward is evaluated at the target, so physical gravity
% slope remains in the local error dynamics. Verify the unchanged continuous
% static assistance around rest and a range of effective timing delays.
model.Ts = 0.001;
operating_q = linspace(min([train.q;test.q]), max([train.q;test.q]), 5);
slope = coef(5)*cos(operating_q);
if train.axis == "y", slope = slope-coef(6)*sin(operating_q); end
model.A = [0 1; -median(slope)/model.J -model.Bviscous/model.J];
model.B = [0; 1/model.J];
D = c2d(ss(model.A, model.B, eye(2), zeros(2,1)), model.Ts, 'zoh');
model.Ad = D.A;
model.Bd = D.B;
budgets = [0.027,0.90];
if model.axis == "p", budgets = [0.12,0.55]; end
model.Q = diag(1./budgets.^2);
torque_budget = 0.28;
if model.axis == "p", torque_budget = 0.45; end
model.R = 1/torque_budget^2;
assistance_slope = 0;
if model.axis == "p", assistance_slope = 0.15/deg2rad(3); end
[model.Kd_candidate, model.Q, model.R, model.worst_case_delayed_pole] = ...
    delayedLqr(model, slope, assistance_slope);
model.closed_loop_poles = eig(model.Ad-model.Bd*model.Kd_candidate);
model.validated = model.J > 1e-5 && model.condition_scaled < 100 && ...
    model.validation_window_rmse_Nm < 0.9*model.validation_gravity_only_rmse_Nm && ...
    model.validation_speed_rmse_60ms_rad_s < 0.15 && ...
    model.validation_speed_rmse_60ms_rad_s < model.validation_constant_speed_rmse_60ms_rad_s && ...
    model.validation.legs >= 6 && model.worst_case_delayed_pole < 1;

% Preserve the production feedforward interfaces. The fitted gravity curve
% is also projected into the existing constant + motor-angle-slope form.
if train.axis == "p"
    motor = train.data.motor_angle_mrad * 0.001;
    gravity = gravityBasis(train.q, train.axis) * coef(4:end);
    projected = [ones(size(motor)), motor] \ gravity;
    model.fitted_linear_gravity_Nm = projected;
    model.existing_feedforward = struct('gravity_constant', 0.210217638139, ...
        'gravity_linear', -0.714052927197, 'moving_friction', 0.20, 'static_friction', 0.15);
else
    model.fitted_linear_gravity_Nm = [coef(4); 0];
    model.existing_feedforward = struct('gravity_constant', 0, 'gravity_linear', 0, ...
        'moving_friction', 0.14, 'static_friction', 0);
end
model.nominal_approximation = "2-state viscous local model with original feedforward path";
model.fit_domain = "one enabled axis, only sampled bench trajectories";
if strlength(output_file) > 0
    save(output_file, 'model');
end
end

function coef = solveTorque(X, y)
% Integrated torque balance avoids differentiating quantized gyro samples.
scale = sqrt(mean(X.^2, 1));
Z = X ./ scale;
p = size(X, 2);
lower = [1e-6 0 0 -inf(1, p-3)]' .* scale';
options = optimoptions('lsqlin','Display','off');
weights = ones(size(y));
for i = 1:8
    root = sqrt(weights);
    theta = lsqlin(Z.*root, y.*root, [], [], [], [], lower, [], [], options);
    residual = y - Z*theta;
    sigma = max(1e-6, 1.4826*median(abs(residual - median(residual))));
    weights = min(1, 1.5*sigma ./ max(abs(residual), 1e-7));
end
coef = theta ./ scale';
end

function [best, Q, R, worst] = delayedLqr(model, slope, assistance)
Q = model.Q;
R = model.R;
best = dlqr(model.Ad, model.Bd, Q, R);
worst = inf;
max_delay = model.effective_torque_to_imu_delay_ms + 10;
grid = cell(numel(unique(slope)),1);
index = 0;
for s = unique(slope)
    index = index+1;
    a = model.A;
    a(2,1) = -s/model.J;
    grid{index} = c2d(ss(a, model.B, eye(2), zeros(2,1)), model.Ts, 'zoh');
end
for factor = [1,2,4,8,16,32,64,128]
    weight = factor*model.R;
    for velocity_scale = [1,0.5,2,0.25,4,8,16]
        q = model.Q;
        q(2,2) = q(2,2)*velocity_scale;
        k = dlqr(model.Ad,model.Bd,q,weight);
        rho = 0;
        for index = 1:numel(grid)
            d = grid{index};
            for extra = unique([0,assistance])
                gains = k + [extra,0];
                for lag = unique([0,round(max_delay/2),max_delay])
                    if lag == 0
                        closed = d.A - d.B*gains;
                    else
                        closed = zeros(2+lag);
                        closed(1:2,1:2) = d.A;
                        closed(1:2,end) = d.B;
                        closed(3,1:2) = -gains;
                        closed(4:end,3:end-1) = eye(lag-1);
                    end
                    rho = max(rho,max(abs(eig(closed))));
                end
            end
        end
        if rho < worst, worst = rho; R = weight; Q = q; best = k; end
        if rho < 0.9999, return; end
    end
end
end

function profile = frictionBySpeed(X, y, b)
edges = [0.025,0.08,0.16,0.30,0.50,0.80,1.2];
speed = X(:,2);
drag = (y-X(:,[1,4:end])*b([1,4:end])).*sign(speed);
profile = struct('lo_rad_s',{},'hi_rad_s',{},'direction',{},'windows',{},'median_Nm',{},'iqr_Nm',{});
for direction = [-1,1]
    for i = 1:numel(edges)-1
        selected = sign(speed)==direction & abs(X(:,3))>0.8 & abs(speed)>=edges(i) & abs(speed)<edges(i+1);
        values = drag(selected);
        if numel(values) < 5, continue; end
        limits = prctile(values,[25,75]);
        profile(end+1) = struct('lo_rad_s',edges(i),'hi_rad_s',edges(i+1),'direction',direction, ...
            'windows',numel(values),'median_Nm',median(values),'iqr_Nm',diff(limits)); %#ok<AGROW>
    end
end
end

function r = loadRun(path, tag, angle_window_deg)
t = readtable(path, 'TextType','string');
p = t.run == tag & t.healthy == 1 & t.ready == 1 & t.actual_enabled == 1 & t.torque_submitted == 1;
t = t(p,:);
assert(height(t) > 100 && isscalar(unique(t.axis)), 'No valid samples for run %s.', tag);
[~, index] = unique(t.time_ms, 'stable');
t = t(index,:);
r.axis = t.axis(1);
q = unwrap(t.imu_angle_mrad*0.001);
if r.axis == "y"
    delta = t.motor_angle_mrad(1)*0.001-q(1);
    q = q+atan2(sin(delta),cos(delta));
end
in_range = q >= deg2rad(angle_window_deg(1)) & q <= deg2rad(angle_window_deg(2));
t = t(in_range,:);
assert(height(t)>100, 'Not enough samples within angle window for run %s.', tag);
r.data = t;
r.q = q(in_range);
r.w = t.imu_speed_mrad_s*0.001;
r.u = t.motor_torque_mNm*0.001;
r.t = (t.time_ms - t.time_ms(1))*0.001;
end

function g = gravityBasis(q, axis)
g = [ones(size(q)), sin(q)];
if axis == "y", g(:,3) = cos(q); end
end

function [X,y] = windowEquations(r, lag)
g = gravityBasis(r.q, r.axis);
Z = [r.w, tanh(r.w/0.018), g];
X = zeros(0, size(Z,2)+1);
y = zeros(0,1);
for first = 1+lag:5:numel(r.t)-12
    idx = first:first+12;
    t = r.t(idx);
    duration = t(end)-t(1);
    history = first-lag:idx(end);
    if any(diff(r.t(history)) > 0.021) || any(r.data.leg(history) ~= r.data.leg(first)) || ...
            sum(abs(r.w(idx)) > 0.025) < 5 || duration <= 0
        continue
    end
    X(end+1,:) = [(r.w(idx(end))-r.w(first))/duration, trapz(t,Z(idx,:),1)/duration]; %#ok<AGROW>
    y(end+1,1) = trapz(t,r.u(idx-lag))/duration; %#ok<AGROW>
end
end

function s = runStats(r)
s = struct('samples',numel(r.t), 'leg_ids',unique(r.data.leg)', ...
    'legs',numel(unique(r.data.leg)), 'angle_range_deg',rad2deg([min(r.q),max(r.q)]), ...
    'speed_range_rad_s',[min(r.w),max(r.w)], 'peak_feedback_torque_Nm',max(abs(r.u)), ...
    'gaps_over_20ms',sum(diff(r.t) > 0.021));
end

function stick = fitStiction(r, b)
% Quiet holding samples measure a supported residual torque. This envelope
% is separate from the moving friction law and the observed breakaway events.
stick = struct('angle_rad',[], 'positive_Nm',[], 'negative_Nm',[]);
if r.axis == "y", return; end
quiet = movmax(abs(r.w),[3,3]) < 0.025;
residual = r.u-gravityBasis(r.q,r.axis)*b(4:end);
centres = linspace(min(r.q),max(r.q),17)';
for center = centres'
    mask = quiet & abs(r.q-center) < 0.045;
    if nnz(mask) < 12, continue; end
    torque = residual(mask);
    stick.angle_rad(end+1,1) = center;
    stick.positive_Nm(end+1,1) = max(b(3),prctile(torque,94)+0.02);
    stick.negative_Nm(end+1,1) = max(b(3),prctile(-torque,94)+0.02);
end
end

function [rms_speed,rms_baseline] = replaySpeed(r, b, lag, horizon, stick)
% Reinitialize at measured state for non-overlapping rollouts.
error_list = [];
baseline = [];
step_limit = min(0.0005, 0.7*b(1)/max(1e-6, b(2)+b(3)/0.018));
stick_speed = 0.004;
if ~isempty(stick.angle_rad), stick_speed = 0.012; end
for first = 1+lag:horizon:numel(r.t)-horizon
    idx = first:first+horizon;
    history = first-lag:idx(end);
    if any(diff(r.t(history)) > 0.021) || any(r.data.leg(history) ~= r.data.leg(first))
        continue
    end
    q = r.q(first);
    w = r.w(first);
    for j = idx(1:end-1)
        delta = r.t(j+1)-r.t(j);
        n = max(1, ceil(delta/step_limit));
        dt = delta/n;
        upper = b(3);
        lower = -b(3);
        if numel(stick.angle_rad) > 1
            q_inside = min(stick.angle_rad(end),max(stick.angle_rad(1),q));
            upper = interp1(stick.angle_rad,stick.positive_Nm,q_inside);
            lower = -interp1(stick.angle_rad,stick.negative_Nm,q_inside);
        end
        for k = 1:n
            tau = r.u(j-lag)-gravityBasis(q,r.axis)*b(4:end)-b(2)*w;
            if abs(w) < stick_speed && tau > lower && tau < upper, w = 0;
            else, w = w + dt*(tau-b(3)*tanh(w/0.018))/b(1);
            end
            q = q + dt*w;
        end
        error_list(end+1) = w-r.w(j+1); %#ok<AGROW>
        baseline(end+1) = r.w(first)-r.w(j+1); %#ok<AGROW>
    end
end
rms_speed = sqrt(mean(error_list.^2));
rms_baseline = sqrt(mean(baseline.^2));
end

function result = findBreakaway(t, q, b, axis)
% Only count stationary-to-moving transitions with continuous samples and
% stable direction. This is an observed breakaway estimate, not a Stribeck fit.
w = t.imu_speed_mrad_s*0.001;
u = t.motor_torque_mNm*0.001-gravityBasis(q,axis)*b(4:end);
events = [];
for j = 10:numel(w)-3
    lo = j-8;
    hi = j+3;
    dt = diff(t.time_ms(lo:hi));
    direction = sign(w(j));
    if any(dt <= 0 | dt > 21) || max(abs(w(lo:j-3))) >= 0.018 || ...
            abs(w(j-1)) >= 0.04 || min(direction*w(j:hi)) < 0.04
        continue
    end
    estimate = max(direction*u(j-3:j));
    if estimate > 0, events(end+1,:) = [direction,estimate]; end %#ok<AGROW>
end
result = struct('positive_Nm',[],'negative_Nm',[],'positive_count',0,'negative_count',0);
if ~isempty(events)
    pos = events(events(:,1)==1,2);
    neg = events(events(:,1)==-1,2);
    result.positive_Nm = median(pos);
    result.negative_Nm = median(neg);
    result.positive_count = numel(pos);
    result.negative_count = numel(neg);
end
end
