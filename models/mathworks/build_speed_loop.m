function summary = build_speed_loop(outputDir)
% Speed loop of the N30 drive (ESP32 firmware, PurePursuit.ino) as a Simulink model.
% Discrete PI with feed-forward at sample time Ts, saturation, transport delay and a
% first-order motor. Simulates target steps at Ts = 40 ms and 8 ms, then validates the
% 40 ms model against real 40 ms encoder traces around ACK PWM steps (data/speed_steps.csv).
studyDir = fileparts(mfilename('fullpath'));
if nargin == 0
    outputDir = fullfile(studyDir, 'evidence');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end
[ok, info] = fileattrib(outputDir);
assert(ok, 'Could not resolve the output directory.');
outputDir = info.Name;

% Firmware constants (PurePursuit.ino, LAZO_* ~ lines 694-739) and N30 fit (n30_drive_summary.csv).
p.kFF = 6.51;                  % MOTOR_K_FWD: firmware feed-forward gain, mm/s per PWM
p.pwm0 = 22.9;                 % MOTOR_PWM0_FWD
p.gKP = 3.82 / 6.51 * 0.10;    % g * LAZO_KP, with g = LAZO_K_FWD / MOTOR_K_FWD
p.gKI = 3.82 / 6.51 * 0.60;    % g * LAZO_KI
p.iMax = 80;                   % LAZO_I_MAX, PWM
p.tauMeas = 0.05;              % LAZO_V_TAU_S, encoder speed filter
p.kPlant = 6.45;               % N30 plant: mm/s per PWM (step fit, ~11.9 V)
p.pwm0Plant = 22.9;
p.tauPlant = 0.255;            % N30 plant: first-order time constant
p.delayP = 0.050;              % N30 plant: transport delay

model = 'fox_speed_loop';
build_speed_model(model, p);
cleanup = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
save_system(model, fullfile(outputDir, [model '.slx']));

% Simulated sequence 600 -> 1000 -> 1400 -> 800 mm/s on a straight.
seq = base_case(p, 0.040);
seq.vBase = 600; seq.v0 = 600; seq.uInit = 600 / p.kPlant + p.pwm0Plant;
seq.t1 = 0.5; seq.d1 = 400; seq.t2 = 1.5; seq.d2 = 400; seq.t3 = 2.5; seq.d3 = -600;
seq.tEnd = 4;
seq40 = run_speed_sim(model, seq);
seq.Ts = 0.008;
seq8 = run_speed_sim(model, seq);
target = seq.vBase + seq.d1 * (seq40.t >= seq.t1) + seq.d2 * (seq40.t >= seq.t2) ...
    + seq.d3 * (seq40.t >= seq.t3);
stepRows = sequence_metrics({seq40, seq8}, [40 8], seq);

% Validation: real 40 ms encoder speed around each ACK PWM step on straights.
data = readtable(fullfile(studyDir, 'data', 'speed_steps.csv'), 'TextType', 'string');
segs = unique(data.seg, 'stable');
tauGrid = (0:0.02:0.8)';
tauFine = (0:0.002:0.8)';
recs = {};
realNorm = nan(numel(segs), numel(tauGrid));
sim40Norm = realNorm;
sim8Norm = realNorm;
for k = 1:numel(segs)
    idx = data.seg == segs(k);
    t = data.t_s(idx);
    v = data.v_mm_s(idx);
    first = find(idx, 1);
    tb = data.target_before_mm_s(first);
    delta = data.target_after_mm_s(first) - tb;
    pre = t >= -0.12 & t <= 0;
    settled = t >= 0.9 & t <= 1.2;
    if nnz(pre) < 2 || nnz(settled) < 4 || abs(delta) < 200
        continue
    end
    vPre = mean(v(pre));
    vFin = mean(v(settled));       % real plateau after the step (the inferred target is biased by battery)
    if abs(vFin - vPre) < 200
        continue
    end
    post = t >= 0;
    onReal = first_crossing(t(post), v(post), vPre, 0.1 * abs(vFin - vPre), sign(vFin - vPre));
    if isnan(onReal)
        continue
    end
    s = base_case(p, 0.040);
    s.vBase = tb; s.v0 = vPre; s.uInit = vPre / p.kPlant + p.pwm0Plant;
    s.t1 = 0.001; s.d1 = delta; s.t2 = 1e3; s.d2 = 0; s.t3 = 1e3; s.d3 = 0; s.tEnd = 1.3;
    sim40 = run_speed_sim(model, s);
    s.Ts = 0.008;
    sim8 = run_speed_sim(model, s);
    rec = struct('seg', segs(k), 'run', data.run(first), 'target_before_mm_s', tb, ...
        'target_after_mm_s', tb + delta, 'v_pre_mm_s', vPre, 'v_final_real_mm_s', vFin);
    [rec.rms40_mm_s, realNorm(k, :), sim40Norm(k, :), rec.rise_real_s, o40, rec.rise40_s, rec.nrms40] = ...
        compare_one(t, v, vPre, vFin, onReal, sim40, tauGrid, tauFine);
    rec.overshoot_real_pct = o40.real;
    rec.overshoot40_pct = o40.sim;
    rec.v_final_sim40_mm_s = o40.final;
    [rec.rms8_mm_s, ~, sim8Norm(k, :), ~, o8, rec.rise8_s, rec.nrms8] = ...
        compare_one(t, v, vPre, vFin, onReal, sim8, tauGrid, tauFine);
    rec.overshoot8_pct = o8.sim;
    rec.v_final_sim8_mm_s = o8.final;
    recs{end + 1} = struct2table(rec); %#ok<AGROW>
end
rows = vertcat(recs{:});
assert(height(rows) >= 20, 'Too few usable speed steps.');
writetable(rows, fullfile(outputDir, 'speed_loop_validation.csv'));

summary = [metric_row('validation_40ms', 'segments', height(rows), '');
    metric_row('validation_40ms', 'rms_error_median', median(rows.rms40_mm_s, 'omitnan'), 'mm/s');
    metric_row('validation_8ms', 'rms_error_median', median(rows.rms8_mm_s, 'omitnan'), 'mm/s');
    metric_row('validation_40ms', 'normalized_rms_median', median(rows.nrms40, 'omitnan'), '');
    metric_row('validation_8ms', 'normalized_rms_median', median(rows.nrms8, 'omitnan'), '');
    metric_row('validation_40ms', 'final_speed_error_median', median(rows.v_final_sim40_mm_s - rows.v_final_real_mm_s, 'omitnan'), 'mm/s');
    metric_row('validation_40ms', 'rise_real_median', median(rows.rise_real_s, 'omitnan'), 's');
    metric_row('validation_40ms', 'rise_sim_median', median(rows.rise40_s, 'omitnan'), 's');
    metric_row('validation_8ms', 'rise_sim_median', median(rows.rise8_s, 'omitnan'), 's');
    metric_row('validation_40ms', 'overshoot_real_median', median(rows.overshoot_real_pct, 'omitnan'), '%');
    metric_row('validation_40ms', 'overshoot_sim_median', median(rows.overshoot40_pct, 'omitnan'), '%');
    metric_row('validation_8ms', 'overshoot_sim_median', median(rows.overshoot8_pct, 'omitnan'), '%');
    stepRows];
writetable(summary, fullfile(outputDir, 'speed_loop_summary.csv'));
disp(summary);

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 900 700]);
figCleanup = onCleanup(@() close(fig)); %#ok<NASGU>
subplot(2, 1, 1); hold on;
plot(seq40.t, target, 'k--', 'DisplayName', 'target');
plot(seq40.t, seq40.v, 'LineWidth', 1.5, 'DisplayName', 'model Ts = 40 ms');
plot(seq8.t, seq8.v, 'LineWidth', 1.5, 'DisplayName', 'model Ts = 8 ms');
xlabel('Time (s)'); ylabel('Speed (mm/s)'); legend('Location', 'southeast');
title('Simulated target steps 600 -> 1000 -> 1400 -> 800 mm/s'); grid on;
subplot(2, 1, 2); hold on;
plot(tauGrid, mean(realNorm, 1, 'omitnan'), 'ko', 'DisplayName', 'real (ACK PWM steps)');
plot(tauGrid, mean(sim40Norm, 1, 'omitnan'), 'LineWidth', 1.5, 'DisplayName', 'model Ts = 40 ms');
plot(tauGrid, mean(sim8Norm, 1, 'omitnan'), 'LineWidth', 1.5, 'DisplayName', 'model Ts = 8 ms');
xlabel('Time after the step (s)'); ylabel('Normalized response'); legend('Location', 'southeast');
title(sprintf('Mean step response, %d real events', height(rows))); grid on;
exportgraphics(fig, fullfile(outputDir, 'speed_loop_40_vs_8ms.png'), 'Resolution', 150);
end

function s = base_case(p, Ts)
% Default case: Ts, and an integrator state that starts the controller at the steady PWM.
s = struct('Ts', Ts, 'vBase', 0, 'v0', 0, 'uInit', 0, 'I0', 0, ...
    't1', 1e3, 'd1', 0, 't2', 1e3, 'd2', 0, 't3', 1e3, 'd3', 0, 'tEnd', 1.3);
end

function out = run_speed_sim(model, s)
% One closed-loop run; s fields are model workspace variables, except tEnd.
s.I0 = min(max(s.uInit - (s.vBase / 6.51 + 22.9), -80), 80);
input = Simulink.SimulationInput(model);
names = fieldnames(s);
for k = 1:numel(names)
    if ~strcmp(names{k}, 'tEnd')
        input = input.setVariable(names{k}, s.(names{k}), 'Workspace', model);
    end
end
input = input.setModelParameter('StopTime', num2str(s.tEnd, 17));
result = sim(input);
out.t = result.vMeasLog.Time;
out.v = squeeze(result.vMeasLog.Data);
end

function t = first_crossing(time, y, base, thr, sgn)
% First time sgn*(y-base) reaches thr (linear interpolation); NaN if it never does.
hit = find(sgn * (y - base) >= thr, 1);
if isempty(hit)
    t = NaN;
elseif hit == 1
    t = time(1);
else
    a = sgn * (y(hit - 1) - base);
    b = sgn * (y(hit) - base);
    t = time(hit - 1) + (thr - a) / (b - a) * (time(hit) - time(hit - 1));
end
end

function [rms, realN, simN, riseReal, os, riseSim, nrms] = compare_one(t, v, vPre, vFin, onReal, sim, tauGrid, tauFine)
% Align real and simulated steps on their onsets. Absolute RMS uses the raw speeds;
% the normalized curves divide by each curve's own plateau, so target bias cancels out.
dReal = vFin - vPre;
simFinal = mean(sim.v(sim.t >= 0.9 & sim.t <= 1.2));
dSim = simFinal - vPre;
onSim = first_crossing(sim.t, sim.v, vPre, 0.1 * abs(dSim), sign(dSim));
realY = interp1(t, v, tauGrid + onReal, 'linear', NaN);
simY = interp1(sim.t, sim.v, tauGrid + onSim, 'linear', NaN);
ok = isfinite(realY) & isfinite(simY);
rms = sqrt(mean((realY(ok) - simY(ok)).^2));
realN = (realY - vPre) / dReal;
simN = (simY - vPre) / dSim;
okN = isfinite(realN) & isfinite(simN);
nrms = sqrt(mean((realN(okN) - simN(okN)).^2));
simFine = (interp1(sim.t, sim.v, tauFine + onSim, 'linear', NaN) - vPre) / dSim;
riseReal = rise_time(tauGrid, (interp1(t, v, tauGrid + onReal, 'linear', NaN) - vPre) / dReal);
riseSim = rise_time(tauFine, simFine);
os = struct('real', 100 * max(max(realN(isfinite(realN))) - 1, 0), ...
    'sim', 100 * max(max(simFine(isfinite(simFine))) - 1, 0), 'final', simFinal);
end

function r = rise_time(tau, yn)
% 10 % to 90 % time of a normalized step response.
i1 = find(yn >= 0.1, 1);
i9 = find(yn >= 0.9, 1);
if isempty(i1) || isempty(i9)
    r = NaN;
else
    r = tau(i9) - tau(i1);
end
end

function rows = sequence_metrics(sims, tsMs, s)
% Rise, overshoot and 5 % settling of each target step in the simulated sequence.
steps = [s.t1 s.d1; s.t2 s.d2; s.t3 s.d3];
out = {};
for k = 1:size(steps, 1)
    t0 = steps(k, 1);
    after = steps(k, 2);
    finalV = s.vBase + sum(steps(1:k, 2));
    initV = finalV - after;
    for j = 1:numel(sims)
        cur = sims{j};
        w = cur.t >= t0 & cur.t <= t0 + 1.0;
        yn = (cur.v(w) - initV) / after;
        tt = cur.t(w) - t0;
        outside = abs(cur.v(w) - finalV) > 0.05 * abs(after);
        label = sprintf('sequence_step%d', k);
        suffix = sprintf('_%dms', tsMs(j));
        out{end + 1} = metric_row(label, ['rise_ms' suffix], 1000 * rise_time(tt, yn), 'ms'); %#ok<AGROW>
        out{end + 1} = metric_row(label, ['overshoot_pct' suffix], 100 * max(max(yn) - 1, 0), '%'); %#ok<AGROW>
        out{end + 1} = metric_row(label, ['settle5_ms' suffix], 1000 * max([0; tt(outside)]), 'ms'); %#ok<AGROW>
    end
end
rows = vertcat(out{:});
end

function row = metric_row(study, name, value, unit)
row = table(string(study), string(name), value, string(unit), ...
    'VariableNames', {'study', 'metric', 'value', 'unit'});
end

function build_speed_model(model, p)
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
set_param(model, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.0005', ...
    'StopTime', '4', 'ReturnWorkspaceOutputs', 'on');
mws = get_param(model, 'ModelWorkspace');
fields = fieldnames(p);
for k = 1:numel(fields)
    assignin(mws, fields{k}, p.(fields{k}));
end
defaults = base_case(p, 0.040);
names = fieldnames(defaults);
for k = 1:numel(names)
    assignin(mws, names{k}, defaults.(names{k}));
end

% Target: base speed plus three steps.
add_block('simulink/Sources/Constant', [model '/Base speed'], 'Value', 'vBase', 'Position', [30 190 60 210]);
add_block('simulink/Sources/Step', [model '/Step 1'], 'Time', 't1', 'Before', '0', 'After', 'd1', 'Position', [30 40 60 60]);
add_block('simulink/Sources/Step', [model '/Step 2'], 'Time', 't2', 'Before', '0', 'After', 'd2', 'Position', [30 90 60 110]);
add_block('simulink/Sources/Step', [model '/Step 3'], 'Time', 't3', 'Before', '0', 'After', 'd3', 'Position', [30 140 60 160]);
add_block('simulink/Math Operations/Sum', [model '/Target sum'], 'Inputs', '++++', 'Position', [110 90 130 150]);
add_line(model, 'Base speed/1', 'Target sum/1');
add_line(model, 'Step 1/1', 'Target sum/2');
add_line(model, 'Step 2/1', 'Target sum/3');
add_line(model, 'Step 3/1', 'Target sum/4');

% Firmware PI at sample time Ts: P on the sampled error, integrator with clamp, feed-forward.
add_block('simulink/Discrete/Zero-Order Hold', [model '/Sample speed'], 'SampleTime', 'Ts', 'Position', [270 140 300 170]);
add_block('simulink/Math Operations/Sum', [model '/Speed error'], 'Inputs', '+-', 'Position', [200 110 220 140]);
add_block('simulink/Math Operations/Gain', [model '/Proportional gain'], 'Gain', 'gKP', 'Position', [250 60 290 90]);
add_block('simulink/Math Operations/Gain', [model '/Integral gain'], 'Gain', 'gKI', 'Position', [250 180 290 210]);
add_block('simulink/Discrete/Discrete-Time Integrator', [model '/Integral'], 'IntegratorMethod', 'Forward Euler', ...
    'SampleTime', 'Ts', 'InitialCondition', 'I0', 'LimitOutput', 'on', 'UpperSaturationLimit', 'iMax', ...
    'LowerSaturationLimit', '-iMax', 'Position', [330 180 370 210]);
add_block('simulink/Math Operations/Gain', [model '/Feed-forward gain'], 'Gain', '1/kFF', 'Position', [110 230 150 260]);
add_block('simulink/Math Operations/Bias', [model '/Feed-forward PWM'], 'Bias', 'pwm0', 'Position', [180 230 220 260]);
add_block('simulink/Math Operations/Sum', [model '/PWM sum'], 'Inputs', '+++', 'Position', [400 90 420 150]);
add_block('simulink/Discontinuities/Saturation', [model '/PWM limit'], 'UpperLimit', '255', 'LowerLimit', '0', ...
    'Position', [450 100 480 140]);
add_block('simulink/Discrete/Zero-Order Hold', [model '/Command hold'], 'SampleTime', 'Ts', 'Position', [510 100 540 140]);
add_line(model, 'Target sum/1', 'Speed error/1');
add_line(model, 'Sample speed/1', 'Speed error/2');
add_line(model, 'Speed error/1', 'Proportional gain/1');
add_line(model, 'Speed error/1', 'Integral gain/1');
add_line(model, 'Integral gain/1', 'Integral/1');
add_line(model, 'Target sum/1', 'Feed-forward gain/1');
add_line(model, 'Feed-forward gain/1', 'Feed-forward PWM/1');
add_line(model, 'Feed-forward PWM/1', 'PWM sum/1');
add_line(model, 'Proportional gain/1', 'PWM sum/2');
add_line(model, 'Integral/1', 'PWM sum/3');
add_line(model, 'PWM sum/1', 'PWM limit/1');
add_line(model, 'PWM limit/1', 'Command hold/1');

% Transport delay, first-order N30 plant (Euler state from the wheel speed integrator).
add_block('simulink/Continuous/Transport Delay', [model '/Motor delay'], 'DelayTime', 'delayP', ...
    'InitialOutput', 'uInit', 'Position', [570 100 620 140]);
add_block('simulink/Math Operations/Bias', [model '/Motor PWM offset'], 'Bias', '-pwm0Plant', 'Position', [650 100 700 130]);
add_block('simulink/Math Operations/Gain', [model '/Motor gain'], 'Gain', 'kPlant', 'Position', [720 100 760 130]);
add_block('simulink/Math Operations/Sum', [model '/Motor balance'], 'Inputs', '+-', 'Position', [790 110 810 160]);
add_block('simulink/Math Operations/Gain', [model '/Inertia'], 'Gain', '1/tauPlant', 'Position', [830 115 870 145]);
add_block('simulink/Continuous/Integrator', [model '/Wheel speed'], 'InitialCondition', 'v0', 'Position', [900 110 940 140]);
add_block('simulink/Continuous/Transfer Fcn', [model '/Encoder filter'], 'Numerator', '1', ...
    'Denominator', '[tauMeas 1]', 'Position', [980 110 1030 140]);
add_block('simulink/Sinks/To Workspace', [model '/Log speed'], 'VariableName', 'vMeasLog', ...
    'SaveFormat', 'Timeseries', 'SampleTime', '0.001', 'Position', [1070 110 1140 140]);
add_line(model, 'Command hold/1', 'Motor delay/1');
add_line(model, 'Motor delay/1', 'Motor PWM offset/1');
add_line(model, 'Motor PWM offset/1', 'Motor gain/1');
add_line(model, 'Motor gain/1', 'Motor balance/1');
add_line(model, 'Wheel speed/1', 'Motor balance/2');
add_line(model, 'Motor balance/1', 'Inertia/1');
add_line(model, 'Inertia/1', 'Wheel speed/1');
add_line(model, 'Wheel speed/1', 'Encoder filter/1');
add_line(model, 'Encoder filter/1', 'Sample speed/1');
add_line(model, 'Encoder filter/1', 'Log speed/1');
end
