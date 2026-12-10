function run_stateflow_replay(slxPath, evidenceDir)
% Replay the logged race inputs through fox_race_states.slx and compare the chart
% state with the state the car logged (est) at every logged sample.
studyDir = fileparts(mfilename('fullpath'));
if nargin < 1
    slxPath = fullfile(studyDir, 'evidence', 'fox_race_states.slx');
end
if nargin < 2
    evidenceDir = fullfile(studyDir, 'evidence');
end
assert(isfile(slxPath), 'Build the chart first: %s not found.', slxPath);
if ~isfolder(evidenceDir)
    mkdir(evidenceDir);
end

codes = ["I", "S", "C", "G", "E"]; % INICIO, SIGUIENDO, CRUCERO, GIRANDO, ESTACIONANDO
T = readtable(fullfile(studyDir, 'data', 'state_logs.csv'), 'TextType', 'string');
T.state_id = zeros(height(T), 1);
for k = 1:numel(codes)
    T.state_id(T.est == codes(k)) = k;
end
assert(all(T.state_id > 0), 'Unknown est code in state_logs.csv.');

[~, model] = fileparts(slxPath);
load_system(slxPath);
cleanup = onCleanup(@() close_system(model, 0)); %#ok<NASGU>

runs = unique(T.run, 'stable');
summary = table('Size', [numel(runs) + 1, 3], ...
    'VariableTypes', {'string', 'double', 'double'}, ...
    'VariableNames', {'run', 'samples', 'agreement_pct'});
allMatch = false(height(T), 1);
repPred = [];
repRows = [];
repRun = "orillas1040";
for k = 1:numel(runs)
    rows = T.run == runs(k);
    R = T(rows, :);
    pred = chart_states(model, R);
    match = pred == R.state_id;
    allMatch(rows) = match;
    summary.run(k) = runs(k);
    summary.samples(k) = height(R);
    summary.agreement_pct(k) = 100 * mean(match);
    if runs(k) == repRun
        repPred = pred;
        repRows = R;
    end
end
overall = 100 * mean(allMatch);
summary.run(end) = "ALL";
summary.samples(end) = height(T);
summary.agreement_pct(end) = overall;
writetable(summary, fullfile(evidenceDir, 'stateflow_agreement.csv'));
fprintf('Stateflow agreement: %.2f %% over %d samples in %d runs\n', ...
    overall, height(T), numel(runs));
assert(overall >= 95, 'Stateflow agreement %.2f %% is below 95 %%.', overall);

assert(~isempty(repRows), 'Representative run %s is missing.', repRun);
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 360]);
stairs(repRows.t_s, repRows.state_id, 'LineWidth', 1.6);
hold on
stairs(repRows.t_s, repPred, '--', 'LineWidth', 1.2);
hold off
yticks(1:numel(codes));
yticklabels(codes);
xlabel('time (s)');
ylabel('state');
legend('logged est', 'Stateflow chart', 'Location', 'best');
title(sprintf('%s: logged vs chart, %.1f %% agreement', repRun, ...
    100 * mean(repPred == repRows.state_id)));
exportgraphics(fig, fullfile(evidenceDir, 'stateflow_timeline.png'), 'Resolution', 150);
close(fig);
end

function pred = chart_states(model, R)
% Feed one run as a zero-order-hold staircase and read the chart state at each logged time.
t = R.t_s;
n = numel(t);
u = [R.tc R.tpr R.fase R.pkf R.dF];
tS = zeros(2 * n - 1, 1);
uS = zeros(2 * n - 1, size(u, 2));
tS(1) = t(1);
uS(1, :) = u(1, :);
for j = 2:n
    tS(2 * j - 2) = t(j) - 1e-6;  % previous value holds until the next logged sample
    uS(2 * j - 2, :) = u(j - 1, :);
    tS(2 * j - 1) = t(j);
    uS(2 * j - 1, :) = u(j, :);
end

simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter('StopTime', sprintf('%.6f', t(end)), ...
    'SaveOutput', 'on', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'LoadExternalInput', 'on');
simIn = simIn.setExternalInput([tS uS]);
simOut = sim(simIn);
pred = interp1(simOut.tout, double(simOut.yout), t, 'next');
end
