function res = verify_camera_calibration(dataDir, outDir)
%VERIFY_CAMERA_CALIBRATION Check the bird's-eye-view camera calibration with a checkerboard.
%   res = verify_camera_calibration(dataDir, outDir)
%
%   The board has 9x6 internal corners (10x7 squares) of 23.0 mm each and lies
%   flat on the floor in front of the car (piso2.jpg). piso1.jpg is the same
%   board on a 10 mm screen, so its camera height must come out ~10 mm lower.
%
%   Pixel convention: newK and H use 0-based pixel centers (OpenCV). MATLAB
%   points are 1-based, so they are shifted by -1 before they go through H.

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
imageSize = [480 640];
squareMM = 23.0;
intr = cameraIntrinsics([K0(1,1) K0(2,2)], [K0(1,3) K0(2,3)] + 1, imageSize);

% Pose implied by the stored homography: inv(G) = K * [r1 r2 t] (floor plane z = 0)
res.H = poseFromHomography(inv(G), K0);

names = {'piso2', 'piso1'};
rows = struct('image', {}, 'height_mm', {}, 'tilt_deg', {}, 'roll_deg', {}, ...
    'scale_err_pct', {}, 'fit_resid_mm', {}, 'reproj_px', {}, 'err_1m_max_mm', {}, 'err_1m_mean_mm', {});
rows(end+1) = struct('image', 'H_homography', 'height_mm', res.H.height, 'tilt_deg', res.H.tilt, ...
    'roll_deg', res.H.roll, 'scale_err_pct', NaN, 'fit_resid_mm', NaN, 'reproj_px', NaN, ...
    'err_1m_max_mm', NaN, 'err_1m_mean_mm', NaN);

for k = 1:numel(names)
    r = analyzeBoard(fullfile(dataDir, [names{k} '.jpg']), intr, G, squareMM);
    res.(names{k}) = r;
    rows(end+1) = struct('image', names{k}, 'height_mm', r.height, 'tilt_deg', r.tilt, ...
        'roll_deg', r.roll, 'scale_err_pct', r.scalePct, 'fit_resid_mm', r.residMM, ...
        'reproj_px', r.reprojPx, 'err_1m_max_mm', NaN, 'err_1m_mean_mm', NaN);
end

% Position error of the homography at floor points ahead of the car (piso2 board pose as truth)
p2 = res.piso2;
[X, Y] = meshgrid([-250 0 250], [300 500 800 1000 1500]);
P = [X(:) Y(:)];
Pb = (P - p2.tv) * p2.Rm.' / p2.s;                          % floor mm -> board mm
pix = worldToImage(intr, p2.R, p2.t, [Pb zeros(size(Pb, 1), 1)]) - 1;   % 0-based
Fh = [pix ones(size(pix, 1), 1)] * G.';
Fh = Fh(:, 1:2) ./ Fh(:, 3);                                % floor mm via H
err = sqrt(sum((Fh - P).^2, 2));
inImg = pix(:,1) >= 0 & pix(:,1) <= imageSize(2) - 1 & pix(:,2) >= 0 & pix(:,2) <= imageSize(1) - 1;
err(~inImg) = NaN;
dist = table(P(:,1), P(:,2), pix(:,1), pix(:,2), Fh(:,1), Fh(:,2), err, ...
    'VariableNames', {'x_mm', 'y_mm', 'u_px', 'v_px', 'bev_x_mm', 'bev_y_mm', 'err_mm'});
near = P(:,2) <= 1000;
rows(2).err_1m_max_mm = max(err(near), [], 'omitnan');
rows(2).err_1m_mean_mm = mean(err(near), 'omitnan');
res.dist = dist;

writetable(struct2table(rows), fullfile(outDir, 'camera_check.csv'));
writetable(dist, fullfile(outDir, 'camera_check_distance.csv'));

% Overlay: detected corners and board pose on the photo, fitted BEV grid vs detected
fig = figure('Visible', 'off', 'Position', [100 100 1200 560]);
subplot(1, 2, 1);
imshow(imread(fullfile(dataDir, 'piso2.jpg'))); hold on;
plot(p2.imgPts(:,1), p2.imgPts(:,2), 'ro', 'MarkerSize', 6);
plot(p2.reproj(:,1), p2.reproj(:,2), 'g+', 'MarkerSize', 6);
title(sprintf('piso2: detected (red), board pose (green), %.2f px', p2.reprojPx));
hold off;
subplot(1, 2, 2);
plot(p2.fitted(:,1), p2.fitted(:,2), 'g+'); hold on;
plot(p2.floorDet(:,1), p2.floorDet(:,2), 'ro');
axis equal; grid on;
xlabel('x right (mm)'); ylabel('y forward (mm)');
title(sprintf('BEV: scale %+.2f %%, residual %.2f mm', p2.scalePct, p2.residMM));
legend('true grid (fitted)', 'detected via H', 'Location', 'best');
hold off;
exportgraphics(fig, fullfile(outDir, 'camera_check.png'), 'Resolution', 110);
close(fig);

% Summary to the log
fprintf('H homography: height %.2f mm, tilt %.2f deg, roll %.2f deg\n', res.H.height, res.H.tilt, res.H.roll);
for k = 1:numel(names)
    r = res.(names{k});
    fprintf('%s: height %.2f mm, tilt %.2f deg, roll %.2f deg, BEV scale %+.2f %%, residual %.2f mm, reproj %.3f px\n', ...
        names{k}, r.height, r.tilt, r.roll, r.scalePct, r.residMM, r.reprojPx);
end
fprintf('piso1 - piso2 height: %+.2f mm (expected about -10)\n', res.piso1.height - res.piso2.height);
disp(dist);

% Acceptance checks (piso2 only)
assert(abs(p2.height - 75) < 5, 'Board height %.2f mm, expected 75 +- 5 mm', p2.height);
assert(abs(p2.tilt - 25.5) < 2, 'Tilt %.2f deg, expected 25.5 +- 2 deg', p2.tilt);
assert(abs(p2.scalePct) < 5, 'BEV scale error %+.2f %%, limit 5 %%', p2.scalePct);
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


function r = analyzeBoard(imgFile, intr, G, squareMM)
% Board pose from the photo (MATLAB extrinsics) and BEV fit of the detected corners
I = imread(imgFile);
[imgPts, boardSize] = detectBoard(I, imgFile);   % 1-based pixel centres, NaN if not seen
[imgPts, worldPts] = alignCorners(imgPts, boardSize, squareMM, intr, imgFile);
assert(size(imgPts, 1) >= 20, 'Only %d usable corners in %s', size(imgPts, 1), imgFile);
fprintf('%s: %d corners used for pose and BEV fit\n', imgFile, size(imgPts, 1));

[R, t] = extrinsics(imgPts, worldPts, intr);     % row convention: Xcam = Xboard * R + t
reproj = worldToImage(intr, R, t, [worldPts zeros(size(worldPts, 1), 1)]);
C = -t * R';                                     % camera centre in board frame
r.height = C(3);
r.tilt = asind(-R(3,3));
r.roll = asind(R(3,1));
r.reprojPx = sqrt(mean(sum((reproj - imgPts).^2, 2)));
r.R = R; r.t = t; r.imgPts = imgPts; r.reproj = reproj; r.boardSize = boardSize;

% Detected corners through H into floor mm, then fit the true grid to them
F = [imgPts - 1, ones(size(imgPts, 1), 1)] * G.';
floorDet = F(:, 1:2) ./ F(:, 3);
[r.s, r.Rm, r.tv] = fitSimilarity(worldPts, floorDet);
r.fitted = r.s * worldPts * r.Rm + r.tv;
r.scalePct = (r.s - 1) * 100;
r.residMM = sqrt(mean(sum((r.fitted - floorDet).^2, 2)));
r.floorDet = floorDet;
end


function [imgPts, worldPts] = alignCorners(imgPts, boardSize, squareMM, intr, imgFile)
% The partial detection is a window of the full 9x6-corner board, and its offset
% and order are not reported. Try each window offset and order, keep the one
% that reprojects best, and return only the finite corners.
fullPts = generateCheckerboardPoints([7 10], squareMM);   % 6x9 corners, x fastest
idx = reshape(1:size(fullPts, 1), 9, 6).';                % row-major index grid
nr = boardSize(1) - 1;
nc = boardSize(2) - 1;
ok = all(isfinite(imgPts), 2);
best = inf;
for ro = 0:size(idx, 1) - nr
    for co = 0:size(idx, 2) - nc
        win = idx(ro+1:ro+nr, co+1:co+nc);
        for order = 1:2
            if order == 1
                ids0 = win.';
            else
                ids0 = win;                               % column-major list of the window
            end
            ids0 = ids0(:);
        for rev = [false true]
            ids = ids0;
            if rev
                ids = flipud(ids);
            end
            try
                [R, t] = extrinsics(imgPts(ok, :), fullPts(ids(ok), :), intr);
                W = fullPts(ids(ok), :);
                rp = worldToImage(intr, R, t, [W zeros(size(W, 1), 1)]);
                rms = sqrt(mean(sum((rp - imgPts(ok, :)).^2, 2)));
            catch
                rms = inf;
            end
            fprintf('%s: offset (%d,%d) order %d reversed %d -> reproj %.3f px\n', imgFile, ro, co, order, rev, rms);
            if rms < best
                best = rms;
                bestIds = ids;
            end
        end
        end
    end
end
assert(isfinite(best), 'No alignment of the detected corners in %s', imgFile);
imgPts = imgPts(ok, :);
worldPts = fullPts(bestIds(ok), :);
end


function [imgPts, boardSize] = detectBoard(I, imgFile)
% Partial detection: corners the detector cannot see come back as NaN.
% The dim photo is also tried with its luminance stretched to [0 1].
g = double(mean(I, 3));
g = (g - min(g(:))) / (max(g(:)) - min(g(:)));
inputs = {I, g};
for j = 1:numel(inputs)
    [imgPts, boardSize] = detectCheckerboardPoints(inputs{j}, 'PartialDetections', true);
    n = sum(all(isfinite(imgPts), 2));
    fprintf('%s: input %d -> %d rows, %d finite, boardSize [%s]\n', ...
        imgFile, j, size(imgPts, 1), n, num2str(boardSize));
    if n >= 20
        return;
    end
end
error('Fewer than 20 corners detected in %s', imgFile);
end


function [s, Rm, tv] = fitSimilarity(src, dst)
% Least-squares similarity dst ~= s * src * Rm + tv (row vectors, Umeyama 1991)
n = size(src, 1);
ms = mean(src, 1);
md = mean(dst, 1);
X = src - ms;
Y = dst - md;
[U, D, V] = svd(Y' * X / n);
S = eye(2);
if det(U) * det(V) < 0
    S(2,2) = -1;
end
Rm = (U * S * V')';              % row form of the column rotation U*S*V'
s = trace(D * S) / (sum(X(:).^2) / n);
tv = md - s * ms * Rm;
end
