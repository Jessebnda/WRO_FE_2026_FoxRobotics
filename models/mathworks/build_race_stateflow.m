function build_race_stateflow(outputDir)
% Build fox_race_states.slx: a Stateflow chart of the race states the car reports.
% The ESP reports a 5-letter state code in every ACK (est=I,S,C,G,E). The chart
% has one state per code; GIRANDO covers GIRANDO, MANIOBRA and GIRO_RAPIDO, and
% ESTACIONANDO covers ESTACIONANDO and ESTACIONANDO_PUNTA (see STATEFLOW.md).
studyDir = fileparts(mfilename('fullpath'));
if nargin == 0
    outputDir = fullfile(studyDir, 'evidence');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

model = 'fox_race_states';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
set_param(model, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.02', 'StopTime', '10');

chartPath = [model '/RaceStates'];
add_block('sflib/Chart', chartPath);
chart = sfroot().find('-isa', 'Stateflow.Chart', 'Path', chartPath);

% Inputs keep this order: they become Inport 1..5 of the chart block.
inputs = {'tc', 'tpr', 'fase', 'pkf', 'dF'};
for k = 1:numel(inputs)
    d = Stateflow.Data(chart);
    d.Name = inputs{k};
    d.Scope = 'Input';
    d.Props.Array.Size = '1';
end
out = Stateflow.Data(chart);
out.Name = 'state_id';
out.Scope = 'Output';

names = {'INICIO', 'SIGUIENDO', 'CRUCERO', 'GIRANDO', 'ESTACIONANDO'};
st = cell(1, numel(names));
for k = 1:numel(names)
    st{k} = Stateflow.State(chart);
    st{k}.Name = names{k};
    st{k}.LabelString = sprintf('%s\nentry: state_id = %d;', names{k}, k);
    st{k}.Position = [60 + 230 * mod(k - 1, 3), 80 + 150 * floor((k - 1) / 3), 170, 70];
end

% Default transition into INICIO (the car arms in INICIO after power-up).
dflt = Stateflow.Transition(chart);
dflt.Destination = st{1};
dflt.DestinationOClock = 0;

% Guards copy the top-level firmware conditions that the ACK exposes:
%   pkf >= 0  -> parking started (parkFase), entered from any state
%   fase >= 0 -> maneuver phase running (maniobraFase), GIRANDO
%   INICIO lasts 2 s in the logs (typical exit; see STATEFLOW.md for the spread)
%   C entry: last turn with the front wall closer than 12 cm
%   C exit : front wall farther than 52 cm
%   GIRANDO returns to SIGUIENDO when fase < 0
addTransition(chart, st{1}, st{5}, '[pkf >= 0]', 1);
addTransition(chart, st{1}, st{4}, '[fase >= 0]', 2);
addTransition(chart, st{1}, st{2}, 'after(2,sec)', 3);
addTransition(chart, st{2}, st{5}, '[pkf >= 0]', 1);
addTransition(chart, st{2}, st{4}, '[fase >= 0]', 2);
addTransition(chart, st{2}, st{3}, '[tc == tpr && dF < 12]', 3);
addTransition(chart, st{3}, st{5}, '[pkf >= 0]', 1);
addTransition(chart, st{3}, st{4}, '[fase >= 0]', 2);
addTransition(chart, st{3}, st{2}, '[dF >= 52]', 3);
addTransition(chart, st{4}, st{5}, '[pkf >= 0]', 1);
addTransition(chart, st{4}, st{2}, '[fase < 0]', 2);

% Wire the Simulink inputs and the state output to the chart block.
for k = 1:numel(inputs)
    add_block('simulink/Sources/In1', [model '/' inputs{k}]);
    set_param([model '/' inputs{k}], 'Port', num2str(k), 'PortDimensions', '1', ...
        'OutDataTypeStr', 'double');
    add_line(model, [inputs{k} '/1'], ['RaceStates/' num2str(k)]);
end
add_block('simulink/Sinks/Out1', [model '/state_id']);
add_line(model, 'RaceStates/1', 'state_id/1');

outFile = fullfile(outputDir, [model '.slx']);
save_system(model, outFile);
close_system(model, 0);
fprintf('Wrote %s\n', outFile);
end

function t = addTransition(chart, src, dst, label, order)
t = Stateflow.Transition(chart);
t.Source = src;
t.Destination = dst;
t.LabelString = label;
t.ExecutionOrder = order;
end
