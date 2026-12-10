function summary = build_lateral_loop(outputDir)
% Steering loop of the car as a Simulink model: kinematic bicycle, pure pursuit with
% look-ahead L (delta = atan(2*Lwb*sin(alpha)/L)), servo backlash, servo lag and the
% measured servo-to-wheel table. Sweeps speed and look-ahead, then compares the
% steady oscillation with real straights (data/straight_steering.csv).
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

% Parameters. Table and wheelbase from the twin (TWIN_REAL_1209 left table, params.py Chassis 113 mm).
p.Lwb = 113;                                   % mm, wheelbase
p.BL = 15;                                     % servo units, total backlash (measured 14-16)
p.kBL = 500;                                   % 1/s, stiffness of the backlash gap (k*h = 0.5 for ode4 at 1 ms)
p.tauS = 0.08;                                 % s, servo lag (measured 0.06-0.10)
p.bpServo = [-90 -60 -35 -15 0 15 35 60 90];   % servo units from center
p.tblWheel = [-53 -29.54 -17.94 -8.44 0 8.44 17.94 29.54 53];  % wheel degrees, symmetric
p.y0 = 50;                                     % mm, initial lateral offset
p.tEnd = 8;
p.winStart = 4;                                % steady window for the oscillation measure, s

model = 'fox_lateral_loop';
build_lateral_model(model, p);
cleanup = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
save_system(model, fullfile(outputDir, [model '.slx']));

% Sweep: speed x look-ahead, with the measured backlash and with zero backlash.
vList = [500 800 1000 1300];
LList = [150 200 250 300 350 450];
[vv, LL, BB] = ndgrid(vList, LList, [0 p.BL]);
sweep = table(vv(:), LL(:), BB(:), 'VariableNames', {'v_mm_s', 'L_mm', 'backlash_units'});
sweep.y_amp_mm = zeros(height(sweep), 1);
sweep.y_freq_hz = zeros(height(sweep), 1);
sweep.servo_amp_units = zeros(height(sweep), 1);
sweep.servo_freq_hz = zeros(height(sweep), 1);
sweep.y_final_mm = zeros(height(sweep), 1);
for k = 1:height(sweep)
    run = simulate_lateral(model, sweep.v_mm_s(k), sweep.L_mm(k), sweep.backlash_units(k), p);
    [sweep.y_amp_mm(k), sweep.y_freq_hz(k)] = oscillation(run.t, run.y, p.winStart);
    sweep.y_final_mm(k) = mean(run.y(run.t >= p.winStart));  % a stall inside the gap keeps the offset
    [sweep.servo_amp_units(k), sweep.servo_freq_hz(k)] = oscillation(run.t, run.cmd, p.winStart);
end
sweep.stable = sweep.y_amp_mm < 1 & abs(sweep.y_final_mm) < 2;   % converged: no oscillation, no residual offset
writetable(sweep, fullfile(outputDir, 'lateral_sweep.csv'));

% Real straights: measured servo oscillation at the logged speed and lap.
data = readtable(fullfile(studyDir, 'data', 'straight_steering.csv'), 'TextType', 'string');
segs = unique(data.seg, 'stable');
recs = {};
for k = 1:numel(segs)
    idx = data.seg == segs(k);
    servo = data.servo(idx);
    tt = data.t_s(idx);
    if numel(servo) < 20
        continue
    end
    tc = median(data.tc(idx));
    vMean = mean(data.v_mm_s(idx));
    L = 200 * (tc < 4) + 400 * (tc >= 4);      % lap 1: 200 mm; laps 2-3: 340-450 mm (use 400)
    [realAmp, realFreq] = oscillation(tt, servo, -inf);
    [~, iv] = min(abs(vList - vMean));
    [~, iL] = min(abs(LList - L));
    row = sweep(sweep.v_mm_s == vList(iv) & sweep.L_mm == LList(iL) & sweep.backlash_units == p.BL, :);
    rec = struct('seg', segs(k), 'run', data.run(find(idx, 1)), 'tc', tc, ...
        'v_mm_s', vMean, 'L_mm', LList(iL), 'real_servo_amp_units', realAmp, 'real_servo_freq_hz', realFreq, ...
        'model_v_mm_s', row.v_mm_s, 'model_servo_amp_units', row.servo_amp_units, ...
        'model_servo_freq_hz', row.servo_freq_hz, 'model_y_amp_mm', row.y_amp_mm);
    recs{end + 1} = struct2table(rec); %#ok<AGROW>
end
validation = vertcat(recs{:});
writetable(validation, fullfile(outputDir, 'lateral_validation.csv'));

summary = table(height(validation), median(validation.real_servo_amp_units), ...
    median(validation.model_servo_amp_units), median(validation.real_servo_freq_hz), ...
    median(validation.model_servo_freq_hz), ...
    'VariableNames', {'segments', 'real_servo_amp_median', 'model_servo_amp_median', ...
    'real_freq_median_hz', 'model_freq_median_hz'});
writetable(summary, fullfile(outputDir, 'lateral_summary.csv'));
disp(summary);

% Heatmap of the measured-backlash sweep, with the L = 0.64 s x v line and the current settings.
withBL = sweep(sweep.backlash_units == p.BL, :);
amp = reshape(withBL.y_amp_mm, numel(vList), numel(LList));  % v varies fastest: rows = speed, columns = L
stalled = reshape(withBL.y_amp_mm < 1 & abs(withBL.y_final_mm) >= 2, numel(vList), numel(LList));
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 760 520]);
figCleanup = onCleanup(@() close(fig)); %#ok<NASGU>
ax = axes(fig);
imagesc(ax, LList, vList, amp);
set(ax, 'YDir', 'normal');
hold(ax, 'on');
plot(ax, 0.64 * vList, vList, 'w--', 'LineWidth', 2, 'DisplayName', 'L = 0.64 s x v');
[sv, sL] = find(stalled);
plot(ax, LList(sL), vList(sv), 'rx', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'stall: offset kept in the gap');
plot(ax, 200, 1000, 'wo', 'MarkerFaceColor', 'w', 'DisplayName', 'lap 1: L 200 at 1000 mm/s');
plot(ax, [340 450], [1000 1000], 'w-', 'LineWidth', 3, 'DisplayName', 'laps 2-3: L 340-450');
xlabel(ax, 'Look-ahead L (mm)'); ylabel(ax, 'Speed v (mm/s)');
title(ax, 'Steady lateral oscillation after 50 mm offset (mm), measured backlash');
colorbar(ax); colormap(ax, parula);
legend(ax, 'Location', 'southoutside', 'Orientation', 'horizontal');
exportgraphics(ax, fullfile(outputDir, 'lateral_lookahead_map.png'), 'Resolution', 150);
end

function build_lateral_model(model, p)
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
set_param(model, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.001', ...
    'StopTime', '8', 'ReturnWorkspaceOutputs', 'on');
mws = get_param(model, 'ModelWorkspace');
fields = fieldnames(p);
for k = 1:numel(fields)
    assignin(mws, fields{k}, p.(fields{k}));
end
assignin(mws, 'v', 1000);
assignin(mws, 'L', 200);
assignin(mws, 'Lsq', 200 ^ 2);
assignin(mws, 'y0', p.y0);
assignin(mws, 'BL', p.BL);

% Lateral state: y (mm) and heading psi (rad).
add_block('simulink/Continuous/Integrator', [model '/Lateral offset'], 'InitialCondition', 'y0', 'Position', [880 40 920 80]);
add_block('simulink/Continuous/Integrator', [model '/Heading'], 'Position', [880 200 920 240]);
add_block('simulink/Math Operations/Trigonometric Function', [model '/Sin heading'], 'Operator', 'sin', 'Position', [760 200 800 230]);
add_block('simulink/Math Operations/Gain', [model '/Speed for offset'], 'Gain', 'v', 'Position', [800 50 840 80]);
add_block('simulink/Math Operations/Gain', [model '/Yaw rate'], 'Gain', 'v/Lwb', 'Position', [720 360 770 390]);
add_line(model, 'Sin heading/1', 'Speed for offset/1');
add_line(model, 'Speed for offset/1', 'Lateral offset/1');
add_line(model, 'Heading/1', 'Sin heading/1');
add_line(model, 'Yaw rate/1', 'Heading/1');

% Pure pursuit on the x-axis line: alpha = atan2(-y, sqrt(L^2 - y^2)) - psi.
add_block('simulink/Math Operations/Product', [model '/Offset squared'], 'Position', [700 40 730 70]);
add_block('simulink/Sources/Constant', [model '/Look-ahead squared'], 'Value', 'Lsq', 'Position', [600 100 640 120]);
add_block('simulink/Math Operations/Sum', [model '/Along track'], 'Inputs', '+-', 'Position', [640 60 660 90]);
add_block('simulink/Math Operations/Math Function', [model '/Along track root'], 'Operator', 'sqrt', 'Position', [560 60 600 90]);
add_block('simulink/Math Operations/Gain', [model '/Negate offset'], 'Gain', '-1', 'Position', [560 20 600 50]);
add_block('simulink/Math Operations/Trigonometric Function', [model '/Look angle'], 'Operator', 'atan2', 'Position', [500 40 540 80]);
add_block('simulink/Math Operations/Sum', [model '/Alpha'], 'Inputs', '+-', 'Position', [460 40 480 80]);
add_block('simulink/Math Operations/Trigonometric Function', [model '/Sin alpha'], 'Operator', 'sin', 'Position', [420 40 460 80]);
add_block('simulink/Math Operations/Gain', [model '/Curvature gain'], 'Gain', '2*Lwb/L', 'Position', [370 40 410 80]);
add_block('simulink/Math Operations/Trigonometric Function', [model '/Arc tangent'], 'Operator', 'atan', 'Position', [320 40 360 80]);
add_block('simulink/Math Operations/Gain', [model '/Command deg'], 'Gain', '180/pi', 'Position', [270 40 310 80]);
add_line(model, 'Lateral offset/1', 'Offset squared/1');
add_line(model, 'Lateral offset/1', 'Offset squared/2');
add_line(model, 'Look-ahead squared/1', 'Along track/1');
add_line(model, 'Offset squared/1', 'Along track/2');
add_line(model, 'Along track/1', 'Along track root/1');
add_line(model, 'Lateral offset/1', 'Negate offset/1');
add_line(model, 'Negate offset/1', 'Look angle/1');
add_line(model, 'Along track root/1', 'Look angle/2');
add_line(model, 'Look angle/1', 'Alpha/1');
add_line(model, 'Heading/1', 'Alpha/2');
add_line(model, 'Alpha/1', 'Sin alpha/1');
add_line(model, 'Sin alpha/1', 'Curvature gain/1');
add_line(model, 'Curvature gain/1', 'Arc tangent/1');
add_line(model, 'Arc tangent/1', 'Command deg/1');

% Steering chain: command -> inverse table -> backlash -> lag -> measured table -> wheel.
add_block('simulink/Lookup Tables/n-D Lookup Table', [model '/Wheel to servo'], 'NumberOfTableDimensions', '1', ...
    'BreakpointsForDimension1', 'tblWheel', 'Table', 'bpServo', 'ExtrapMethod', 'Clip', 'Position', [200 40 240 80]);
% Backlash as a stiff integrator: y' = kBL * DeadZone(u - y), DeadZone = e - sat(e, +-BL/2).
% Inside the gap the output holds; outside it follows the command with the gap offset.
add_block('simulink/Math Operations/Sum', [model '/Gap error'], 'Inputs', '+-', 'Position', [100 300 120 330]);
add_block('simulink/Discontinuities/Saturation', [model '/Gap clamp'], 'UpperLimit', 'BL/2', 'LowerLimit', '-BL/2', ...
    'Position', [140 360 170 390]);
add_block('simulink/Math Operations/Sum', [model '/Gap dead zone'], 'Inputs', '+-', 'Position', [200 300 220 330]);
add_block('simulink/Math Operations/Gain', [model '/Gap stiffness'], 'Gain', 'kBL', 'Position', [240 300 280 330]);
add_block('simulink/Continuous/Integrator', [model '/Servo backlash'], 'InitialCondition', '0', 'Position', [300 300 340 330]);
add_line(model, 'Gap error/1', 'Gap clamp/1');
add_line(model, 'Gap error/1', 'Gap dead zone/1');
add_line(model, 'Gap clamp/1', 'Gap dead zone/2');
add_line(model, 'Gap dead zone/1', 'Gap stiffness/1');
add_line(model, 'Gap stiffness/1', 'Servo backlash/1');
add_line(model, 'Servo backlash/1', 'Gap error/2');
add_block('simulink/Continuous/Transfer Fcn', [model '/Servo lag'], 'Numerator', '1', 'Denominator', '[tauS 1]', ...
    'Position', [80 40 120 80]);
add_block('simulink/Lookup Tables/n-D Lookup Table', [model '/Servo to wheel'], 'NumberOfTableDimensions', '1', ...
    'BreakpointsForDimension1', 'bpServo', 'Table', 'tblWheel', 'ExtrapMethod', 'Clip', 'Position', [20 40 60 80]);
add_block('simulink/Math Operations/Gain', [model '/Wheel rad'], 'Gain', 'pi/180', 'Position', [20 140 60 170]);
add_block('simulink/Math Operations/Trigonometric Function', [model '/Tan wheel'], 'Operator', 'tan', 'Position', [100 140 140 170]);
add_line(model, 'Command deg/1', 'Wheel to servo/1');
add_line(model, 'Wheel to servo/1', 'Gap error/1');
add_line(model, 'Servo backlash/1', 'Servo lag/1');
add_line(model, 'Servo lag/1', 'Servo to wheel/1');
add_line(model, 'Servo to wheel/1', 'Wheel rad/1');
add_line(model, 'Wheel rad/1', 'Tan wheel/1');
add_line(model, 'Tan wheel/1', 'Yaw rate/1');

% Logs: lateral offset (mm) and servo command (units) at 5 ms.
add_block('simulink/Sinks/To Workspace', [model '/Log offset'], 'VariableName', 'yLog', 'SaveFormat', 'Timeseries', ...
    'SampleTime', '0.005', 'Position', [920 40 990 80]);
add_block('simulink/Sinks/To Workspace', [model '/Log command'], 'VariableName', 'cmdLog', 'SaveFormat', 'Timeseries', ...
    'SampleTime', '0.005', 'Position', [240 100 310 130]);
add_line(model, 'Lateral offset/1', 'Log offset/1');
add_line(model, 'Wheel to servo/1', 'Log command/1');
end

function run = simulate_lateral(model, v, L, backlash, p)
% One simulation with speed v (mm/s), look-ahead L (mm) and backlash width (servo units).
input = Simulink.SimulationInput(model);
input = input.setVariable('v', v, 'Workspace', model);
input = input.setVariable('L', L, 'Workspace', model);
input = input.setVariable('Lsq', L ^ 2, 'Workspace', model);
input = input.setVariable('BL', backlash, 'Workspace', model);
input = input.setVariable('y0', p.y0, 'Workspace', model);
input = input.setModelParameter('StopTime', num2str(p.tEnd, 17));
result = sim(input);
run.t = result.yLog.Time;
run.y = squeeze(result.yLog.Data);
run.cmd = interp1(result.cmdLog.Time, squeeze(result.cmdLog.Data), run.t, 'linear', 'extrap');
end

function [amp, freq] = oscillation(t, x, tStart)
% Half peak-to-peak amplitude and zero-crossing frequency of x after tStart.
w = t >= tStart;
if nnz(w) < 4
    amp = NaN; freq = NaN;
    return
end
xs = x(w);
amp = (max(xs) - min(xs)) / 2;
centered = xs - mean(xs);
crossings = nnz(diff(sign(centered)) ~= 0);
span = t(find(w, 1, 'last')) - t(find(w, 1));
freq = crossings / (2 * max(span, eps));
end
