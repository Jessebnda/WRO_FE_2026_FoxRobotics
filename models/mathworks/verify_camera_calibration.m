function res = verify_camera_calibration(dataDir, outDir)
%VERIFY_CAMERA_CALIBRATION Check the bird's-eye-view camera calibration with a checkerboard.
%   Check 1: camera height, tilt and roll implied by the stored homography H.
%   Check 2: BEV scale. Checkerboard corners that MATLAB detects are mapped to
%            floor mm through H. The median nearest-neighbour spacing must match
%            the 23.0 mm square size.
%
%   piso2.jpg: board on the floor. piso1.jpg: same board on a 10 mm screen.
%   newK and H use 0-based pixel centers (OpenCV); MATLAB points are 1-based.
%   The photos are already undistorted with newK, so no lens correction is applied.

if nargin < 1
    dataDir = fullfile(fileparts(mfilename('fullpath')), 'data', 'camera');
end
if nargin < 2
    outDir = fullfile(pwd, 'mathworks-camera-output');
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

calib = jsondecode(fileread(fullfile(dataDir, 'camera_calib.json')));
K0 = calib.newK;
s = calib.MM_PER_PX;
% BEV px -> floor mm: x right of the front axle, y forward
A = [s, 0, -calib.ROBOT_BEV_X * s; 0, -s, calib.ROBOT_BEV_Y * s; 0, 0, 1];
G = A * calib.H;                 % image px (0-based) -> floor mm
squareMM = 23.0;
bandMM = 600;                    % corners with y below this (forward) are "cerca"

% Check 1: pose from the stored homography (floor -> image is inv(G))
res.H = poseFromHomography(inv(G), K0);

% Check 2: BEV scale from the detected corners
names = {'piso2', 'piso1'};
corners = table();
summ = struct('image', {}, 'height_mm', {}, 'tilt_deg', {}, 'roll_deg', {}, 'n_corners', {}, ...
    'median_nn_mm', {}, 'scale_err_pct', {}, 'n_cerca', {}, 'median_cerca_mm', {}, ...
    'n_lejos', {}, 'median_lejos_mm', {});
summ(end+1) = struct('image', 'H_homography', 'height_mm', res.H.height, 'tilt_deg', res.H.tilt, ...
    'roll_deg', res.H.roll, 'n_corners', NaN, 'median_nn_mm', NaN, 'scale_err_pct', NaN, ...
    'n_cerca', NaN, 'median_cerca_mm', NaN, 'n_lejos', NaN, 'median_lejos_mm', NaN);
for k = 1:numel(names)
    r = analyzeBoard(fullfile(dataDir, [names{k} '.jpg']), G, squareMM, bandMM);
    res.(names{k}) = r;
    summ(end+1) = struct('image', names{k}, 'height_mm', NaN, 'tilt_deg', NaN, 'roll_deg', NaN, ...
        'n_corners', r.n, 'median_nn_mm', r.medNN, 'scale_err_pct', r.scalePct, ...
        'n_cerca', r.nCerca, 'median_cerca_mm', r.medCerca, 'n_lejos', r.nLejos, ...
        'median_lejos_mm', r.medLejos);
    if r.n >= 20
        corners = [corners; table(repmat(string(names{k}), r.n, 1), r.pts(:,1), r.pts(:,2), ...
            r.floor(:,1), r.floor(:,2), r.nn, r.cerca, ...
            'VariableNames', {'image', 'u_px', 'v_px', 'x_mm', 'y_mm', 'nn_mm', 'cerca'})];
    end
end

writetable(struct2table(summ), fullfile(outDir, 'camera_check.csv'));
writetable(corners, fullfile(outDir, 'camera_check_corners.csv'));

% Overlay: detected corners on the photo, and their floor positions coloured by NN spacing
p2 = res.piso2;
fig = figure('Visible', 'off', 'Position', [100 100 1200 560]);
subplot(1, 2, 1);
imshow(imread(fullfile(dataDir, 'piso2.jpg'))); hold on;
plot(p2.pts(:,1) + 1, p2.pts(:,2) + 1, 'ro', 'MarkerSize', 6);
title(sprintf('piso2: %d corners detected by MATLAB', p2.n));
hold off;
subplot(1, 2, 2);
scatter(p2.floor(:,1), p2.floor(:,2), 30, p2.nn, 'filled');
colorbar;
yline(bandMM, '--');
axis equal; grid on;
xlabel('x right (mm)'); ylabel('y forward (mm)');
title(sprintf('BEV: median NN %.2f mm (square %.1f mm)', p2.medNN, squareMM));
exportgraphics(fig, fullfile(outDir, 'camera_check.png'), 'Resolution', 110);
close(fig);

% Summary to the log
fprintf('Pose from H: height %.2f mm, tilt %.2f deg, roll %.2f deg\n', res.H.height, res.H.tilt, res.H.roll);
for k = 1:numel(names)
    r = res.(names{k});
    fprintf('%s: %d corners, median NN %.2f mm (%+.2f %%), cerca %.2f mm (n=%d), lejos %.2f mm (n=%d)\n', ...
        names{k}, r.n, r.medNN, r.scalePct, r.medCerca, r.nCerca, r.medLejos, r.nLejos);
end

% Acceptance checks
assert(abs(res.H.height - 75) < 5, 'Pose from H: height %.2f mm, expected 75 +- 5 mm', res.H.height);
assert(abs(res.H.tilt - 25.5) < 2, 'Pose from H: tilt %.2f deg, expected 25.5 +- 2 deg', res.H.tilt);
assert(abs(res.H.roll) < 2, 'Pose from H: roll %.2f deg, expected |roll| < 2 deg', res.H.roll);
assert(p2.n >= 20, 'Only %d corners detected on piso2', p2.n);
assert(abs(p2.medNN - squareMM) / squareMM < 0.05, ...
    'BEV median NN spacing %.2f mm, expected %.1f mm +- 5 %%', p2.medNN, squareMM);
end


function p = poseFromHomography(Hf, K0)
% Camera pose from floor-to-image homography Hf = K0 * [r1 r2 t] (column convention)
M = K0 \ Hf;
n = (norm(M(:,1)) + norm(M(:,2))) / 2;
r1 = M(:,1) / n;
r2 = M(:,2) / n;
tv = M(:,3) / n;
Rc = [r1 r2 cross(r1, r2)];
[U, ~, V] = svd(Rc);
Rc = U * V';                     % closest rotation
C = -Rc' * tv;                   % camera centre in floor frame
if C(3) < 0                      % the camera must be above the floor: flip the scale sign
    tv = -tv;
    C = -C;
end
p.height = C(3);
p.tilt = asind(-Rc(3,3));        % optical axis below horizontal
p.roll = asind(Rc(1,3));         % camera x axis out of horizontal
end


function r = analyzeBoard(imgFile, G, squareMM, bandMM)
% Corners MATLAB detects, mapped to floor mm, and their nearest-neighbour spacing
I = imread(imgFile);
corners = detectBoard(I, imgFile);            % 1-based, NaN where not seen
ok = all(isfinite(corners), 2);
r.pts = corners(ok, :) - 1;                   % 0-based, same frame as G
r.n = size(r.pts, 1);
fprintf('%s: %d corners with finite positions\n', imgFile, r.n);
r.floor = zeros(0, 2); r.nn = zeros(0, 1); r.cerca = false(0, 1);
r.medNN = NaN; r.scalePct = NaN; r.nCerca = 0; r.medCerca = NaN; r.nLejos = 0; r.medLejos = NaN;
if r.n < 20
    return
end
F = [r.pts, ones(r.n, 1)] * G.';
r.floor = F(:, 1:2) ./ F(:, 3);
x = r.floor(:, 1);
y = r.floor(:, 2);
D = sqrt((x.' - x).^2 + (y.' - y).^2);        % D(i,j) = distance from corner i to j
D(1:r.n+1:end) = inf;                         % ignore self
r.nn = min(D, [], 2);
r.medNN = median(r.nn);
r.scalePct = (r.medNN / squareMM - 1) * 100;
r.cerca = y < bandMM;
r.nCerca = sum(r.cerca);
r.nLejos = sum(~r.cerca);
if r.nCerca > 0
    r.medCerca = median(r.nn(r.cerca));
end
if r.nLejos > 0
    r.medLejos = median(r.nn(~r.cerca));
end
end


function corners = detectBoard(I, imgFile)
% Partial detection: corners the detector cannot see come back as NaN.
% The dim photo is also tried with its luminance stretched to [0 1]; keep the
% detection with the most finite corners.
g = double(mean(I, 3));
g = (g - min(g(:))) / (max(g(:)) - min(g(:)));
inputs = {I, g};
best = -1;
corners = zeros(0, 2);
for j = 1:numel(inputs)
    pts = detectCheckerboardPoints(inputs{j}, 'PartialDetections', true);
    n = sum(all(isfinite(pts), 2));
    fprintf('%s: input %d -> %d rows, %d finite\n', imgFile, j, size(pts, 1), n);
    if n > best
        best = n;
        corners = pts;
    end
    if n >= 20
        break;
    end
end
end
