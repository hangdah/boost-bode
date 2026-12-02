function results = BoostBodeMonitor(source, csvFile, minInput, showPlot)
% 读取 SCI 扫频数据或回放已有串口记录，计算幅相并保存 CSV。
%   BoostBodeMonitor("COM10", "boost_bode.csv")
%   BoostBodeMonitor("captured_sci.txt", "boost_bode.csv", [], false)
%   minInput 是分母信号的幅值门限。留空时按模式使用 0.001 占空比或 0.01 A。

arguments
    source (1,1) string
    csvFile (1,1) string = "boost_bode.csv"
    minInput double {mustBeNonnegative, mustBeFinite} = []
    showPlot (1,1) logical = true
end

if ~isempty(minInput) && ~isscalar(minInput)
    error("BoostBodeMonitor:NoiseFloor", "minInput must be a scalar or empty.");
end

% source 是串口原始记录路径或 COM 端口，两者用同一套帧解析逻辑。
fromFile = isfile(source);
if fromFile
    frames = readlines(source);
    frameIndex = 0;
else
    port = serialport(source, 115200, "Timeout", 60);
    configureTerminator(port, "CR/LF");
    fprintf('Listening on %s. Start the sweep in CCS.\n', source);
end

header = [];
endStatus = -1;
endCount = NaN;
while true
    if fromFile
        frameIndex = frameIndex + 1;
        if frameIndex > numel(frames)
            break;
        end
        line = frames(frameIndex);
    else
        line = readline(port);
        if isempty(line) || (isnumeric(line) && isnan(line))
            break;
        end
    end
    fields = split(strtrim(line), ",");
    values = str2double(fields(2:end)).';
    if ~all(isfinite(values))
        continue;
    end
    switch fields(1)
        case "BODE_BEGIN"
            if numel(values) ~= 11 || ~ismember(values(1), 1:3) || ...
                    ~ismember(values(11), 1:64) || any(values(2:3) <= 0)
                continue;
            end
            header = values;
            % 按预期频点数预留行，未收到的频点保留 NaN。
            points = NaN(header(11), 8);
        case "BODE"
            if isempty(header) || numel(values) ~= 9 || ...
                    ~ismember(values(1), 1:header(11)) || values(2) <= 0 || ...
                    ~ismember(values(3), 0:7)
                continue;
            end
            % 固件帧按频点编号定位，后面是频率、标志和三对 I/Q。
            points(values(1), :) = values(2:end);
        case "BODE_END"
            if ~isempty(header) && numel(values) == 2 && ...
                    ismember(values(1), 6:10) && ismember(values(2), 0:header(11))
                endStatus = values(1);
                endCount = values(2);
                break;
            end
    end
end

if isempty(header)
    error("BoostBodeMonitor:NoSweep", "No valid BODE_BEGIN frame was received.");
end

mode = header(1);
modeNames = ["Plant", "Current loop", "Voltage loop"];
if isempty(minInput)
    floors = [0.001, 0.001, 0.01];
    minInput = floors(mode);
end
frequency = points(:,1);
flags = points(:,2);
received = isfinite(frequency);
% I/Q 是同一频率的实部/虚部。x 为分母，y1/y2 为各响应的分子。
x = complex(points(:,3), points(:,4));
y1 = complex(points(:,5), points(:,6));
y2 = complex(points(:,7), points(:,8));
% 跳过丢帧、固件标记无效和分母信号过弱的点，以免放大噪声。
usableInput = received & flags == 0 & abs(x) > 0 & abs(x) >= minInput;
% 负反馈回路中，注入前的交流分量 = -环路增益 × 注入后的交流分量。
if mode ~= 1
    y1 = -y1;
end
[mag1, phase1, valid1] = bodeRatio(y1, x, usableInput);
if mode == 1
    [mag2, phase2, valid2] = bodeRatio(y2, x, usableInput);
else
    mag2 = NaN(size(mag1));
    phase2 = NaN(size(phase1));
    valid2 = false(size(valid1));
end

% 整轮是否收齐与单点幅相是否有效分别记录，提前停止也可导出。
complete = endStatus == 6 && endCount == size(points,1) && all(received);
if ~complete
    warning("BoostBodeMonitor:Incomplete", ...
        "Sweep ended with status %d. Received %d of %d points.", ...
        endStatus, nnz(received), header(11));
end

rows = size(points,1);
metadata = repmat(header(2:10), rows, 1);
results = table((1:rows)', frequency, flags, received, ...
    repmat(modeNames(mode), rows, 1), repmat(endStatus, rows, 1), ...
    repmat(complete, rows, 1), points(:,3), points(:,4), ...
    points(:,5), points(:,6), points(:,7), points(:,8), ...
    valid1, mag1, phase1, valid2, mag2, phase2, ...
    'VariableNames', {'Index','FrequencyHz','Flags','Received','Mode', ...
    'EndStatus','SweepComplete','InputI','InputQ','Output1I','Output1Q', ...
    'Output2I','Output2Q','Valid1','Magnitude1dB','Phase1deg', ...
    'Valid2','Magnitude2dB','Phase2deg'});
results = [results, array2table(metadata, 'VariableNames', ...
    {'SampleRateHz','Amplitude','Duty','CurrentRefA','VoltageRefV', ...
    'VinV','VoutV','ILA','IoutA'})];
writetable(results, csvFile);

if showPlot
    figure('Name', 'Boost Bode Sweep');
    layout = tiledlayout(2,1);
    magAxes = nexttile(layout);
    phaseAxes = nexttile(layout);
    if mode == 1
        semilogx(magAxes, frequency, mag1, 'o-', frequency, mag2, 's-');
        semilogx(phaseAxes, frequency, phase1, 'o-', frequency, phase2, 's-');
        legend(magAxes, {'Vout / duty (V)', 'IL / duty (A)'}, 'Location', 'best');
    else
        semilogx(magAxes, frequency, mag1, 'o-');
        semilogx(phaseAxes, frequency, phase1, 'o-');
    end
    title(magAxes, modeNames(mode));
    ylabel(magAxes, 'Magnitude (dB)');
    ylabel(phaseAxes, 'Phase (deg)');
    xlabel(phaseAxes, 'Frequency (Hz)');
    grid(magAxes, 'on');
    grid(phaseAxes, 'on');
    linkaxes([magAxes, phaseAxes], 'x');
end
end

% 求每个有效点的复数比值，将模转成 dB，并把相角转成度。
function [magnitude, phase, valid] = bodeRatio(y, x, usableInput)
response = NaN(size(x));
valid = usableInput & isfinite(y) & abs(y) > 0;
response(valid) = y(valid) ./ x(valid);
magnitude = 20 * log10(abs(response));
phase = NaN(size(x));
% 按连续有效点分段展开相位，避免跨过缺失或无效的频点。
starts = find(diff([false; valid]) == 1);
stops = find(diff([valid; false]) == -1);
for index = 1:numel(starts)
    run = starts(index):stops(index);
    phase(run) = rad2deg(unwrap(angle(response(run))));
end
end
