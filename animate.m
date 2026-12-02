%ANIMATE Animation of the drive: truth, dead reckoning and Kalman filter.
%   Replays the run of main.m (same parameters and random seed) one
%   odometer sample at a time and writes
%     results/animation/rover_drive.mp4   every sample, 20 frames/s
%     results/animation/rover_drive.gif   every third sample, for the README
%
%   Left: the whole map, with the dead reckoning drifting away and its 95%
%   ellipse growing to tens of kilometres, while the filter stays on the
%   true path. The yellow line is the lidar seeing a landmark.
%   Top right: a 1.2 km window that follows the rover, where the filter
%   ellipse is visible: it grows on the stretches without landmarks and
%   collapses at the next lidar measurement.
%   Bottom right: position errors and filter 1 sigma; grey bands are the
%   stretches with no landmark within lidar range.
%
%   Needs base MATLAB only. Takes a few minutes.

clear; close all; clc
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src'));

p = rover_parameters();
rng(p.seed, 'twister');

%% Same run as main.m
truth = simulate_drive(p);
odo   = simulate_odometry(truth, p);
dr    = dead_reckoning(odo, truth, p);
ekf   = ekf_localisation(odo, truth, p);

t = truth.t;
N = numel(t);

% Landmark seen by the lidar at each sample (0 = none), as in lidar_measurement
seen = zeros(N, 1);
for k = 1:N
    [r, i] = min(hypot(p.landmarks(1,:) - truth.x(k), p.landmarks(2,:) - truth.y(k)));
    if r <= p.lidar_range
        seen(k) = i;
    end
end

%% Output
out_dir = fullfile(root, 'results', 'animation');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
mp4_file = fullfile(out_dir, 'rover_drive.mp4');
gif_file = fullfile(out_dir, 'rover_drive.gif');

%% Colours
c_true = [0.95 0.25 0.20];
c_dr   = [1.00 0.60 0.10];
c_ekf  = [1 1 1];
c_ell  = [0.30 0.85 1.00];
c_lid  = [1.00 0.90 0.20];
c_bg   = [0.10 0.10 0.12];
c_ax   = [0.80 0.80 0.80];

%% Figure
f = figure('Color', c_bg, 'Position', [50 50 1200 675], 'Visible', 'off', ...
    'InvertHardcopy', 'off');
if isprop(f, 'Theme')
    f.Theme = 'light';
end
style = {'Color', c_bg, 'XColor', c_ax, 'YColor', c_ax, 'FontSize', 10};

% Whole map
ax_map = axes(f, 'Units', 'pixels', 'Position', [55 45 545 590], style{:});
imshow(imread(p.map_file), 'XData', p.map_x, 'YData', p.map_y, 'Parent', ax_map);
hold(ax_map, 'on'); axis(ax_map, 'on');
set(ax_map, style{:}, 'Units', 'pixels', 'Position', [55 45 545 590]);
axis(ax_map, [-27 30 -37 26]);
xlabel(ax_map, 'X [km]'); ylabel(ax_map, 'Y [km]');
for i = 1:size(p.ridges, 1)
    plot(ax_map, p.ridges(i,1:2), p.ridges(i,[3 3]), 'k-', 'LineWidth', 4);
end
plot(ax_map, p.landmarks(1,:), p.landmarks(2,:), 'o', 'Color', c_lid, 'MarkerSize', 7, 'LineWidth', 1.2);
plot(ax_map, p.start(1), p.start(2), '*', 'Color', c_true, 'MarkerSize', 9, 'LineWidth', 1.5);
plot(ax_map, p.target1(1), p.target1(2), '*', 'Color', c_ell, 'MarkerSize', 9, 'LineWidth', 1.5);
plot(ax_map, p.target2(1), p.target2(2), 'g*', 'MarkerSize', 9, 'LineWidth', 1.5);
h_dr_ell  = patch(ax_map, NaN, NaN, c_dr, 'FaceAlpha', 0.12, 'EdgeColor', c_dr, 'LineWidth', 1);
h_lid_map = plot(ax_map, NaN, NaN, '-', 'Color', c_lid, 'LineWidth', 1.5);
h_true    = plot(ax_map, NaN, NaN, '-', 'Color', c_true, 'LineWidth', 2);
h_dr      = plot(ax_map, NaN, NaN, '-', 'Color', c_dr, 'LineWidth', 1.5);
h_ekf     = plot(ax_map, NaN, NaN, '--', 'Color', c_ekf, 'LineWidth', 1.2);
h_dr_now  = plot(ax_map, NaN, NaN, 'o', 'Color', c_dr, 'MarkerFaceColor', c_dr, 'MarkerSize', 6);
h_box     = plot(ax_map, NaN, NaN, '-', 'Color', c_ell, 'LineWidth', 1);
h_rov_map = rover_icon(ax_map, c_true);
legend(ax_map, [h_true, h_ekf, h_dr, h_dr_ell, h_lid_map], ...
    {'True path', 'Kalman filter', 'Dead reckoning', 'Dead reckoning 95%', 'Lidar'}, ...
    'Location', 'southwest', 'TextColor', 'w', 'Color', [0.15 0.15 0.15], ...
    'EdgeColor', [0.3 0.3 0.3], 'FontSize', 9, 'AutoUpdate', 'off');

% Window that follows the rover
w = 0.6;                              % half width [km]
ax_zoom = axes(f, 'Units', 'pixels', 'Position', [700 320 300 300], style{:}, ...
    'YDir', 'reverse', 'XTick', [], 'YTick', [], 'Box', 'on');
hold(ax_zoom, 'on'); axis(ax_zoom, 'equal');
% Background: the same lunar map. At about 150 m per pixel the window spans
% only a few pixels, so they are smoothed rather than shown as blocks, and
% darkened so that the lines on top stand out.
map_img = imread(p.map_file);
if size(map_img, 3) == 1
    map_img = repmat(map_img, 1, 1, 3);
end
h_z_map = image(ax_zoom, 'XData', p.map_x, 'YData', p.map_y, 'CData', uint8(0.7*double(map_img)));
if isprop(h_z_map, 'Interpolation')
    h_z_map.Interpolation = 'bilinear';
end
title(ax_zoom, 'Kalman filter and its 95% ellipse, 1.2 km window', 'Color', 'w', 'FontWeight', 'normal');
h_z_lid  = plot(ax_zoom, NaN, NaN, '-', 'Color', c_lid, 'LineWidth', 1.5);
h_z_ell  = patch(ax_zoom, NaN, NaN, c_ell, 'FaceAlpha', 0.25, 'EdgeColor', c_ell, 'LineWidth', 1.2);
h_z_true = plot(ax_zoom, NaN, NaN, '-', 'Color', c_true, 'LineWidth', 2);
h_z_ekf  = plot(ax_zoom, NaN, NaN, '--', 'Color', c_ekf, 'LineWidth', 1.2);
h_z_lm   = plot(ax_zoom, NaN, NaN, 'o', 'Color', c_lid, 'MarkerSize', 10, 'LineWidth', 1.5);
h_z_rov  = rover_icon(ax_zoom, c_true);
h_z_est  = plot(ax_zoom, NaN, NaN, '+', 'Color', c_ekf, 'MarkerSize', 12, 'LineWidth', 2);
% 200 m scale bar and numbers, in axes coordinates
ax_bar = axes(f, 'Units', 'pixels', 'Position', [700 320 300 300], 'Visible', 'off', ...
    'XLim', [0 2*w], 'YLim', [0 2*w]);
hold(ax_bar, 'on');
plot(ax_bar, [0.06 0.26], [0.06 0.06], 'w-', 'LineWidth', 3);
text(ax_bar, 0.16, 0.12, '200 m', 'Color', 'w', 'HorizontalAlignment', 'center', 'FontSize', 9);
h_z_txt = text(ax_bar, 2*w - 0.04, 2*w - 0.05, '', 'Color', 'w', 'FontSize', 9, ...
    'BackgroundColor', c_bg, 'Margin', 2, ...
    'HorizontalAlignment', 'right', 'VerticalAlignment', 'top');

% Errors
ax_err = axes(f, 'Units', 'pixels', 'Position', [700 55 470 200], style{:}, ...
    'YScale', 'log', 'XLim', [0 t(end)], 'YLim', [1 3e4], 'Box', 'on');
hold(ax_err, 'on'); grid(ax_err, 'on');
set(ax_err, 'GridColor', [0.5 0.5 0.5], 'MinorGridColor', [0.3 0.3 0.3]);
xlabel(ax_err, 'Time [h]'); ylabel(ax_err, 'Position');
set(ax_err, 'YTick', [1 10 100 1e3 1e4], 'YTickLabel', {'1 m', '10 m', '100 m', '1 km', '10 km'});
% Stretches with no landmark in range
gap  = seen == 0;
edges = diff([0; gap; 0]);
g0 = find(edges == 1); g1 = find(edges == -1) - 1;
for i = 1:numel(g0)
    patch(ax_err, t([g0(i) g1(i) g1(i) g0(i)]), [1 1 3e4 3e4], [0.35 0.35 0.38], ...
        'EdgeColor', 'none', 'FaceAlpha', 0.5);
end
h_e_dr   = plot(ax_err, NaN, NaN, '-', 'Color', c_dr, 'LineWidth', 1.5);
h_e_ekf  = plot(ax_err, NaN, NaN, '-', 'Color', c_ekf, 'LineWidth', 1.2);
h_e_sig  = plot(ax_err, NaN, NaN, '--', 'Color', c_ell, 'LineWidth', 1.2);
h_e_now  = plot(ax_err, [0 0], [1 3e4], '-', 'Color', [0.7 0.7 0.7]);
legend(ax_err, [h_e_dr, h_e_ekf, h_e_sig], {'Dead reckoning error', 'Filter error', 'Filter 1\sigma'}, ...
    'Location', 'northwest', 'TextColor', 'w', 'Color', [0.15 0.15 0.15], ...
    'EdgeColor', [0.3 0.3 0.3], 'FontSize', 8, 'NumColumns', 3, 'AutoUpdate', 'off');

% Header
h_title = annotation(f, 'textbox', [0.05 0.94 0.9 0.05], 'String', '', 'Color', 'w', ...
    'FontSize', 13, 'EdgeColor', 'none', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');

%% Frames
vw = VideoWriter(mp4_file, 'MPEG-4');
vw.FrameRate = 20;
vw.Quality   = 95;
open(vw);

gif_every  = 3;                        % keep the GIF small:
gif_scale  = 0.75;                     % every third sample, 900 px wide
gif_frames = {};

for k = 1:N
    q = [truth.x(k); truth.y(k); truth.theta(k)];

    % Whole map
    set(h_true, 'XData', truth.x(1:k), 'YData', truth.y(1:k));
    set(h_dr,   'XData', dr.q(1,1:k),  'YData', dr.q(2,1:k));
    set(h_ekf,  'XData', ekf.q(1,1:k), 'YData', ekf.q(2,1:k));
    set(h_dr_now, 'XData', dr.q(1,k), 'YData', dr.q(2,k));
    xy = error_ellipse(dr.q(1:2,k), dr.P(1:2,1:2,k), p.confidence);
    set(h_dr_ell, 'XData', xy(1,:), 'YData', xy(2,:));
    set(h_box, 'XData', q(1) + w*[-1 1 1 -1 -1], 'YData', q(2) + w*[-1 -1 1 1 -1]);

    if seen(k) > 0
        lm = p.landmarks(:, seen(k));
        set([h_lid_map, h_z_lid], 'XData', [q(1) lm(1)], 'YData', [q(2) lm(2)]);
        set(h_z_lm, 'XData', lm(1), 'YData', lm(2));
        lidar_txt = sprintf('lidar: landmark at %.2f km', hypot(lm(1) - q(1), lm(2) - q(2)));
    else
        set([h_lid_map, h_z_lid, h_z_lm], 'XData', NaN, 'YData', NaN);
        lidar_txt = 'lidar: no landmark within 3 km';
    end

    % Window
    set(ax_zoom, 'XLim', q(1) + [-w w], 'YLim', q(2) + [-w w]);
    k0 = max(1, k - 40);
    set(h_z_true, 'XData', truth.x(k0:k), 'YData', truth.y(k0:k));
    set(h_z_ekf,  'XData', ekf.q(1,k0:k), 'YData', ekf.q(2,k0:k));
    xy = error_ellipse(ekf.q(1:2,k), ekf.P(1:2,1:2,k), p.confidence);
    set(h_z_ell, 'XData', xy(1,:), 'YData', xy(2,:));
    move_rover(h_z_rov, q, 0.18);      % icon not to scale: 180 m long in the window
    move_rover(h_rov_map, q, 2.5);     % and 2.5 km on the map, to be visible
    set(h_z_est, 'XData', ekf.q(1,k), 'YData', ekf.q(2,k));
    set(h_z_txt, 'String', sprintf('error %.0f m\n95%% ellipse %.0f m', ...
        1e3*ekf.pos_error(k), 1e3*sqrt(-2*log(1 - p.confidence))*ekf.sigma_pos(k)));

    % Errors
    set(h_e_dr,  'XData', t(1:k), 'YData', max(1e3*dr.pos_error(1:k), 1));
    set(h_e_ekf, 'XData', t(1:k), 'YData', max(1e3*ekf.pos_error(1:k), 1));
    set(h_e_sig, 'XData', t(1:k), 'YData', max(1e3*ekf.sigma_pos(1:k), 1));
    set(h_e_now, 'XData', t([k k]));

    % Header
    if t(k) <= truth.t_arrival(1)
        phase = 'to target 1';
    elseif t(k) < truth.t_departure(2)
        phase = 'stopped at target 1';
    else
        phase = 'to target 2';
    end
    set(h_title, 'String', sprintf(['t = %5.1f h   |   %s   |   %s   |   ' ...
        'dead reckoning off by %.2f km'], t(k), phase, lidar_txt, dr.pos_error(k)));

    drawnow;
    frame = getframe(f);
    writeVideo(vw, frame);
    if mod(k - 1, gif_every) == 0 || k == N
        gif_frames{end+1} = shrink(frame.cdata, gif_scale); %#ok<SAGROW>
    end
end

% Hold the last frame for two seconds
for i = 1:2*vw.FrameRate
    writeVideo(vw, frame);
end
close(vw);
close(f);

%% GIF, with one palette for all frames so that colours do not flicker
sample = cat(1, gif_frames{round(linspace(1, numel(gif_frames), 12))});
[~, cmap] = rgb2ind(sample, 64, 'nodither');
delay = gif_every / vw.FrameRate;
for i = 1:numel(gif_frames)
    A = rgb2ind(gif_frames{i}, cmap, 'nodither');
    if i == 1
        imwrite(A, cmap, gif_file, 'gif', 'LoopCount', Inf, 'DelayTime', delay);
    elseif i < numel(gif_frames)
        imwrite(A, cmap, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', delay);
    else
        imwrite(A, cmap, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', 3);
    end
end

fprintf('Written %s\n        %s\n', mp4_file, gif_file);

function B = shrink(A, scale)
% Resize an RGB image by bilinear interpolation (base MATLAB, no toolbox)
[h, w, ~] = size(A);
[X, Y] = meshgrid(linspace(1, w, round(scale*w)), linspace(1, h, round(scale*h)));
B = zeros(size(X, 1), size(X, 2), 3, 'uint8');
for c = 1:3
    B(:,:,c) = uint8(interp2(double(A(:,:,c)), X, Y, 'linear'));
end
end

function h = rover_icon(ax, colour)
% Top view of a six wheeled rover, pointing along +x, 1 unit long.
% Returns the patches with their shape in unit coordinates.
box = @(x0, x1, y0, y1) [x0 x1 x1 x0; y0 y0 y1 y1];
shapes = {};
colours = {};
for x = [-0.32 0 0.32]                      % wheels
    for y = [-0.36 0.36]
        shapes{end+1}  = box(x - 0.11, x + 0.11, y - 0.08, y + 0.08); %#ok<AGROW>
        colours{end+1} = [0.60 0.60 0.60]; %#ok<AGROW>
    end
end
shapes{end+1}  = box(-0.50, 0.38, -0.27, 0.27);   colours{end+1} = colour;          % body
shapes{end+1}  = box(-0.42, 0.05, -0.20, 0.20);   colours{end+1} = [0.20 0.30 0.55]; % solar panel
a = linspace(0, 2*pi, 16);
shapes{end+1}  = [0.30 + 0.09*cos(a); 0.09*sin(a)]; colours{end+1} = [0.95 0.95 0.95]; % camera mast
h = gobjects(numel(shapes), 1);
for i = 1:numel(shapes)
    h(i) = patch(ax, NaN, NaN, colours{i}, 'EdgeColor', 'none');
    h(i).UserData = shapes{i};
end
end

function move_rover(h, q, len)
% Place the rover icon at pose q = [x; y; theta], scaled to length len
R = [cos(q(3)) -sin(q(3)); sin(q(3)) cos(q(3))];
for i = 1:numel(h)
    xy = q(1:2) + len*R*h(i).UserData;
    set(h(i), 'XData', xy(1,:), 'YData', xy(2,:));
end
end
