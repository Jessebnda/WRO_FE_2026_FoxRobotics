function run_control_studies(outputDir)
% Build and validate both control-loop studies (speed loop and steering loop).
% Outputs go to outputDir (default: evidence/). See CONTROL_LOOPS.md.
studyDir = fileparts(mfilename('fullpath'));
if nargin == 0
    outputDir = fullfile(studyDir, 'evidence');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end
speedSummary = build_speed_loop(outputDir);
lateralSummary = build_lateral_loop(outputDir);
disp(speedSummary);
disp(lateralSummary);
end
