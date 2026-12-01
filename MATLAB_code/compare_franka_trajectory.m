function result = compare_franka_trajectory(referenceFile, measuredFile, saveDir)
%COMPARE_FRANKA_TRAJECTORY 对比 Franka 七轴参考轨迹和实测轨迹。
%   compare_franka_trajectory() 使用项目中当前的参考轨迹和实测轨迹。
%   compare_franka_trajectory(referenceFile, measuredFile) 对比指定文件。
%   第三个参数可指定图和 CSV 的保存目录。

projectDir = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1
    referenceFile = fullfile(projectDir, 'Traj_in', 'circle_R200.txt');
end
if nargin < 2
    measuredFile = fullfile(projectDir, 'Traj_out', '2_101_normal_xeu.txt');
end
[~, runName] = fileparts(measuredFile);
if nargin < 3
    tag = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
    saveDir = fullfile(projectDir, 'Traj_out', 'comparison', char(runName) + "_" + tag);
end

joints = 1:7;
columns = ["time_s", compose("q%d_rad", joints), compose("dq%d_rad_s", joints)];
reference = readTrajectory(referenceFile, columns);
measured = readTrajectory(measuredFile, columns);

% C++ 从零开始使用参考时间，实测 time_s 已是开始跟踪后的时间。
referenceTime = reference(:, 1) - reference(1, 1);
measuredTime = measured(:, 1);
overlap = measuredTime >= referenceTime(1) & measuredTime <= referenceTime(end);
assert(nnz(overlap) >= 2, '参考轨迹和实测轨迹的公共时间段至少需要两个实测点。');

time = measuredTime(overlap);
desired = interp1(referenceTime, reference(:, 2:end), time, 'linear');
actual = measured(overlap, 2:end);
trackingError = actual - desired;
q = 1:7;
dq = 8:14;

% 按时间积分计算 RMSE，避免采样间隔不均匀时某些时间段权重过大。
duration = time(end) - time(1);
rmse = sqrt(trapz(time, trackingError.^2, 1) / duration);
maxAbs = max(abs(trackingError), [], 1);
summary = table(joints', rmse(q)', maxAbs(q)', rmse(dq)', maxAbs(dq)', ...
    'VariableNames', {'Joint', 'PositionRMSE_rad', 'PositionMaxAbs_rad', ...
                      'VelocityRMSE_rad_s', 'VelocityMaxAbs_rad_s'});
aligned = array2table([time, desired, actual, trackingError], ...
    'VariableNames', ["time_s", columns(2:end) + "_ref", ...
                      columns(2:end) + "_actual", columns(2:end) + "_error"]);

figures = [
    plotJoints(time, actual(:, q), 'Joint position tracking', 'Position (rad)', runName, desired(:, q))
    plotJoints(time, actual(:, dq), 'Joint velocity tracking', 'Velocity (rad/s)', runName, desired(:, dq))
    plotJoints(time, trackingError(:, q), 'Joint position error', 'Position error (rad)', runName)
    plotJoints(time, trackingError(:, dq), 'Joint velocity error', 'Velocity error (rad/s)', runName)
];

[created, message] = mkdir(saveDir);
assert(created, '无法创建结果目录 %s (%s)', saveDir, message);
figureNames = {'position_tracking', 'velocity_tracking', 'position_error', 'velocity_error'};
for k = 1:numel(figures)
    exportgraphics(figures(k), fullfile(saveDir, [figureNames{k}, '.png']), 'Resolution', 180);
end
writetable(summary, fullfile(saveDir, 'tracking_summary.csv'));
writetable(aligned, fullfile(saveDir, 'aligned_tracking.csv'));

fprintf('对比时间 %.3f 至 %.3f s，共 %d 个实测点。\n', time(1), time(end), numel(time));
disp(summary);
fprintf('结果已保存到 %s\n', saveDir);
result = struct('summary', summary, 'aligned', aligned, 'figures', figures, 'saveDir', saveDir);
end

function values = readTrajectory(path, columns)
assert(isfile(path), '找不到轨迹文件 %s', path);
options = detectImportOptions(path, 'FileType', 'text', 'Delimiter', '\t');
assert(all(ismember(columns, options.VariableNames)), ...
    '%s 缺少 time_s、q1_rad 至 q7_rad 或 dq1_rad_s 至 dq7_rad_s。', path);
options.SelectedVariableNames = cellstr(columns);
options = setvartype(options, options.SelectedVariableNames, 'double');
data = readtable(path, options);
values = data{:, cellstr(columns)};
assert(size(values, 1) >= 2 && all(isfinite(values(:))), ...
    '%s 至少需要两行有限的轨迹数据。', path);
assert(all(diff(values(:, 1)) > 0), '%s 的时间戳必须严格递增。', path);
end

function fig = plotJoints(time, values, heading, yLabel, runName, reference)
fig = figure('Name', heading, 'Color', 'white', 'Position', [100, 100, 1100, 780]);
layout = tiledlayout(fig, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, string(heading) + " | " + runName, 'Interpreter', 'none');
for joint = 1:7
    ax = nexttile(layout);
    if nargin == 6
        plot(ax, time, reference(:, joint), 'k--', 'LineWidth', 1.2, 'DisplayName', 'Reference');
        hold(ax, 'on');
    end
    plot(ax, time, values(:, joint), 'b-', 'DisplayName', 'Measured');
    if nargin == 5
        yline(ax, 0, 'k:');
    elseif joint == 1
        legend(ax, 'Location', 'best');
    end
    title(ax, sprintf('Joint %d', joint));
    xlabel(ax, 'Time (s)');
    ylabel(ax, yLabel);
    xlim(ax, [time(1), time(end)]);
    grid(ax, 'on');
end
end
