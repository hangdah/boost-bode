function results = BoostBodeMonitor(portName, options)
% MATLAB 主导扫频。先在 CCS 许可，再由本函数配置、启动、逐点采集。
%   T = BoostBodeMonitor("COM10", cfg)     % 使用实际串口和实验参数
%   T = BoostBodeMonitor("demo")           % 用模拟原始样本练习，不连接 DSP
% 写入 OutputBase.csv（计算结果）和 OutputBase.mat（配置及各点原始码）。

arguments
    portName (1,1) string
    options (1,1) struct = struct()
end

demo = portName == "demo";
cfg = sweepConfig(options, demo);
channels = 2 + (cfg.Mode == 1);

% 对数频率表由 MATLAB 生成。周期取整后相同的点只测一次。
count = floor(cfg.PointsPerDecade * log10(cfg.StopHz / cfg.StartHz));
requested = min(cfg.StopHz, [cfg.StartHz * 10.^((0:count) / cfg.PointsPerDecade), cfg.StopHz]);
[~, keep] = unique(round(cfg.SampleRateHz * 1e3 ./ round(requested * 1e3)), 'stable');
requested = requested(keep);
captures = cell(numel(requested), 1);

% HELLO 到 PING 的命令类型与 bode_sweep.h 一致。
hello = 1; config = 2; start = 3; setFreq = 4; capture = 5; stop = 6;
dataType = 144; doneType = 145;
limit = 511;
rx = uint8([]);
if demo
    cal = struct('TBPRD', 468, 'VoutGain', 40, 'VoutOffset', 0, 'ILGain', 10, 'ILOffset', 0);
else
    port = serialport(portName, 115200, "Timeout", 1);
    cleanup = onCleanup(@() bestEffortStop(port));
    pingTime = tic;
    sendCommand(hello, 0, 0, 0, 0, uint8([]));
    reply = expectFrame(128 + hello, 0, 2);
    limit = min(limit, reply.Count);
    if limit < 160
        error("BoostBodeMonitor:Protocol", "Unsupported capture capacity.");
    end
    payload = [le32(round(cfg.Amplitude * 1e6)), le32(round(cfg.Duty * 1e6)), ...
        le16(round(cfg.CurrentRef * 1e3)), le32(round(cfg.VoutLimit * 1e3)), ...
        le16(round(cfg.ILimit * 1e3))];
    sendCommand(config, 0, 0, round(cfg.SampleRateHz * 1e3), 0, payload);
    reply = expectFrame(128 + config, 0, 2);
    if numel(reply.Payload) ~= 18 || reply.Mode ~= cfg.Mode || ...
            reply.Fs ~= round(cfg.SampleRateHz * 1e3)
        error("BoostBodeMonitor:Config", "Unexpected configuration reply.");
    end
    cal = struct('TBPRD', readLE(reply.Payload(17:18)), ...
        'VoutGain', signed32(reply.Payload(1:4)) / 1e6, ...
        'VoutOffset', signed32(reply.Payload(5:8)) / 1e6, ...
        'ILGain', signed32(reply.Payload(9:12)) / 1e6, ...
        'ILOffset', signed32(reply.Payload(13:16)) / 1e6);
    if cal.TBPRD < 1
        error("BoostBodeMonitor:Config", "Invalid PWM period in the configuration reply.");
    end
    sendCommand(start, 0, 0, 0, 0, uint8([]));
    expectFrame(128 + start, 0, cfg.ReadyTimeout);
end

failure = [];
for point = 1:numel(requested)
    item = struct('Point', point, 'RequestedHz', requested(point), ...
        'FrequencyHz', NaN, 'SampleRateHz', NaN, 'Stride', NaN, ...
        'ExpectedSamples', 0, 'Flags', 0, 'Samples', zeros(0, channels, 'uint16'), ...
        'Error', "");
    try
        % 先询问实际周期。频率和采样时间轴都使用 DSP 按实测 Fs 算出的值。
        target = round(requested(point) * 1e3);
        period = round(cfg.SampleRateHz * 1e3 / target);
        actual = cfg.SampleRateHz / period;
        if ~demo
            sendCommand(setFreq, point, 0, 0, target, le32(round(cfg.Amplitude * 1e6)));
            reply = expectFrame(128 + setFreq, point, 2);
            if reply.Mode ~= cfg.Mode || reply.Count ~= period || ...
                    reply.Fs ~= round(cfg.SampleRateHz * 1e3) || abs(reply.Freq / 1e3 - actual) > 0.001
                error("BoostBodeMonitor:Frequency", "Unexpected frequency at point %d.", point);
            end
        end

        % 每点短时采完再上传。低频点按固定间隔取样，使整批能放进 DSP 缓冲。
        nAdc = cfg.CaptureCycles * period;
        stride = ceil(nAdc / limit);
        nSamples = ceil(nAdc / stride);
        if stride > floor(period / 20)
            error("BoostBodeMonitor:Capture", "Requested cycles cannot fit with 20 samples/period.");
        end
        item.FrequencyHz = actual;
        item.SampleRateHz = cfg.SampleRateHz / stride;
        item.Stride = stride;
        item.ExpectedSamples = nSamples;

        if demo
            item.Samples = demoSamples(item, cfg, cal);
        else
            % 等待期间也发保活。频率越低，至少等待的周期对应的时间越长。
            settle = tic;
            while toc(settle) < max(cfg.MinSettleSeconds, cfg.SettleCycles / actual)
                keepAlive();
                pause(0.005);
            end
            sendCommand(capture, point, nSamples, 0, 0, le16(stride));
            expectedSeq = 0;
            deadline = tic;
            maxSeconds = 2 + nSamples / item.SampleRateHz + ...
                (2 * channels * nSamples + 25 * (ceil(nSamples / 16) + 1)) * 10 / 115200;
            while true
                frame = nextFrame(maxSeconds - toc(deadline));
                if frame.Mode ~= cfg.Mode || frame.Point ~= point || frame.Sequence ~= expectedSeq || ...
                        abs(frame.Fs / 1e3 - item.SampleRateHz) > 0.001 || ...
                        abs(frame.Freq / 1e3 - actual) > 0.001
                    error("BoostBodeMonitor:Sequence", "Unexpected data or missing block at point %d.", point);
                end
                item.Flags = bitor(item.Flags, frame.Flags);
                if frame.Type == doneType
                    if frame.Count ~= size(item.Samples, 1) || frame.Count ~= nSamples || ~isempty(frame.Payload)
                        item.Error = "Incomplete sample count";
                    end
                    break;
                end
                if frame.Type ~= dataType || frame.Count < 1 || frame.Count > 16 || ...
                        size(item.Samples, 1) + frame.Count > nSamples || ...
                        numel(frame.Payload) ~= 2 * channels * frame.Count
                    error("BoostBodeMonitor:Data", "Invalid payload at point %d.", point);
                end
                values = uint16(double(frame.Payload(1:2:end)) + 256 * double(frame.Payload(2:2:end)));
                item.Samples = [item.Samples; reshape(values, channels, []).'];
                expectedSeq = expectedSeq + 1;
            end
        end
    catch failure
        item.Error = string(failure.message);
    end
    captures{point} = item;
    if ~isempty(failure)
        break;
    end
end

if ~demo
    if isempty(failure)
        try
            sendCommand(stop, 0, 0, 0, 0, uint8([]));
            expectFrame(128 + stop, 0, 2);
        catch failure
            % 清理函数会再发一次 STOP。当前已采数据仍保存。
        end
    end
    clear cleanup
end

captures = captures(~cellfun(@isempty, captures));
results = analyzeCaptures(captures, cfg, cal);
save(cfg.OutputBase + ".mat", "captures", "cfg", "cal", "results");
writetable(results, cfg.OutputBase + ".csv");
if cfg.ShowPlot
    plotResults(results, cfg.Mode);
end
if ~isempty(failure)
    rethrow(failure);
end

    function sendCommand(kind, pointId, samples, fs, freq, body)
        write(port, makeFrame(kind, cfg.Mode, pointId, 0, samples, fs, freq, 0, body), "uint8");
        pingTime = tic;
    end

    function keepAlive()
        % PING 无回复，避免保活帧混在 DATA 序列中。
        if toc(pingTime) >= 0.25
            sendCommand(7, 0, 0, 0, 0, uint8([]));
        end
    end

    function frame = nextFrame(timeout)
        wait = tic;
        while toc(wait) < timeout
            keepAlive();
            available = port.NumBytesAvailable;
            if available > 0
                rx = [rx, reshape(read(port, available, "uint8"), 1, [])]; %#ok<AGROW>
            end
            [frame, rx] = takeFrame(rx);
            if ~isempty(frame)
                if frame.Type == 255
                    causes = ["Config or arm rejected", "Invalid command", "DSP busy", ...
                        "Link lost or receive error", "Trip-Zone", "Voltage/current limit", "Disarmed"];
                    code = frame.Flags;
                    if code < 1 || code > numel(causes)
                        error("BoostBodeMonitor:Device", "Unknown device error %d.", code);
                    end
                    error("BoostBodeMonitor:Device", "DSP error %d: %s.", code, causes(code));
                end
                return;
            end
            pause(0.002);
        end
        error("BoostBodeMonitor:Timeout", "Timed out waiting for DSP.");
    end

    function frame = expectFrame(kind, pointId, timeout)
        frame = nextFrame(timeout);
        if frame.Type ~= kind || frame.Point ~= pointId
            error("BoostBodeMonitor:Reply", "Unexpected reply to command %d.", kind - 128);
        end
    end
end

function cfg = sweepConfig(options, demo)
cfg = struct('Mode', 1, 'SampleRateHz', NaN, 'Amplitude', NaN, 'Duty', 0, ...
    'CurrentRef', 0, 'VoutLimit', NaN, 'ILimit', NaN, 'StartHz', 10, 'StopHz', 2000, ...
    'PointsPerDecade', 10, 'MinSettleSeconds', 0.2, 'SettleCycles', 8, ...
    'CaptureCycles', 8, 'ReadyTimeout', 20, 'MinInput', NaN, ...
    'OutputBase', "boost_bode", 'ShowPlot', true);
if demo
    cfg.SampleRateHz = 80000;
    cfg.Amplitude = 0.01;
    cfg.Duty = 0.20;
    cfg.CurrentRef = 2;
    cfg.VoutLimit = 90;
    cfg.ILimit = 8;
    cfg.StartHz = 100;
    cfg.StopHz = 200;
    cfg.OutputBase = string(tempname);
end
names = fieldnames(options);
for k = 1:numel(names)
    field = names{k};
    if ~isfield(cfg, field)
        error("BoostBodeMonitor:Options", "Unknown configuration field: %s.", field);
    end
    cfg.(field) = options.(field);
end
if demo && cfg.Mode == 3 && ~isfield(options, 'Amplitude')
    cfg.Amplitude = 0.1;
end
validateattributes(cfg.Mode, {'numeric'}, {'scalar','integer','>=',1,'<=',3});
validateattributes(cfg.SampleRateHz, {'numeric'}, {'scalar','finite','>=',70000,'<=',90000});
cfg.SampleRateHz = round(cfg.SampleRateHz * 1e3) / 1e3;
validateattributes(cfg.StartHz, {'numeric'}, {'scalar','finite','>=',2});
validateattributes(cfg.StopHz, {'numeric'}, {'scalar','finite','>=',cfg.StartHz,'<=',cfg.SampleRateHz/20});
validateattributes(cfg.Amplitude, {'numeric'}, {'scalar','finite','>=',1e-6});
validateattributes(cfg.Duty, {'numeric'}, {'scalar','finite','>=',0,'<=',1});
validateattributes(cfg.CurrentRef, {'numeric'}, {'scalar','finite','>=',0,'<=',15});
validateattributes(cfg.VoutLimit, {'numeric'}, {'scalar','finite','>=',0.001,'<=',150});
validateattributes(cfg.ILimit, {'numeric'}, {'scalar','finite','>=',0.001,'<=',15});
validateattributes(cfg.PointsPerDecade, {'numeric'}, {'scalar','integer','>=',1,'<=',20});
validateattributes(cfg.MinSettleSeconds, {'numeric'}, {'scalar','finite','nonnegative'});
validateattributes(cfg.SettleCycles, {'numeric'}, {'scalar','finite','nonnegative'});
validateattributes(cfg.CaptureCycles, {'numeric'}, {'scalar','integer','>=',1,'<=',16});
validateattributes(cfg.ReadyTimeout, {'numeric'}, {'scalar','finite','positive'});
if isscalar(cfg.MinInput) && isnan(cfg.MinInput)
    if cfg.Mode == 3, cfg.MinInput = 0.01;
    else, cfg.MinInput = 0.001;
    end
else
    validateattributes(cfg.MinInput, {'numeric'}, {'scalar','finite','positive'});
end
cfg.OutputBase = string(cfg.OutputBase);
if ~isscalar(cfg.OutputBase) || strlength(cfg.OutputBase) == 0
    error("BoostBodeMonitor:Options", "OutputBase must be a file stem.");
end
end

% 拟合 DC + a*cos + b*sin，复数相量为 a-j*b，三路共用同一时间轴。
function results = analyzeCaptures(captures, cfg, cal)
n = numel(captures);
frequency = NaN(n, 1);
requested = NaN(n, 1);
sampleRate = NaN(n, 1);
samples = zeros(n, 1);
flags = zeros(n, 1);
quality = strings(n, 2);
response = complex(NaN(n, 2));
for k = 1:n
    point = captures{k};
    frequency(k) = point.FrequencyHz;
    requested(k) = point.RequestedHz;
    sampleRate(k) = point.SampleRateHz;
    flags(k) = point.Flags;
    samples(k) = size(point.Samples, 1);
    quality(k, :) = "Unused";
    outputs = 1 + (cfg.Mode == 1);
    if strlength(point.Error) > 0
        quality(k, 1:outputs) = point.Error;
        continue;
    end
    if flags(k) ~= 0 || samples(k) ~= point.ExpectedSamples
        quality(k, 1:outputs) = "Invalid flags or sample count";
        continue;
    end

    x = double(point.Samples);
    switch cfg.Mode
        case 1
            x(:, 1) = x(:, 1) / cal.TBPRD;
            x(:, 2) = x(:, 2) * (3/4095) * cal.VoutGain + cal.VoutOffset;
            x(:, 3) = x(:, 3) * (3/4095) * cal.ILGain + cal.ILOffset;
        case 2
            x(:, 1) = x(:, 1) / cal.TBPRD;
            x(:, 2) = x(:, 2) / 65535;
        case 3
            x = x / 1000;
    end
    theta = (2*pi*frequency(k)/sampleRate(k)) * (0:samples(k)-1)';
    basis = [ones(samples(k), 1), cos(theta), sin(theta)];
    coeff = basis \ x;
    phasor = complex(coeff(2, :), -coeff(3, :));
    % 用拟合残差估计同频幅值的噪声，过弱的响应不参与相位展开。
    noise = sqrt(2/samples(k)) * std(x - basis * coeff, 0, 1);
    if abs(phasor(1)) < max(cfg.MinInput, 3 * noise(1))
        quality(k, 1:outputs) = "Weak denominator";
        continue;
    end
    for j = 1:outputs
        if abs(phasor(j + 1)) <= 3 * noise(j + 1)
            quality(k, j) = "Weak response";
        else
            response(k, j) = phasor(j + 1) / phasor(1);
            if cfg.Mode ~= 1
                % 负反馈返回量为 -L*注入后量，测环路增益时取负号。
                response(k, j) = -response(k, j);
            end
            quality(k, j) = "OK";
        end
    end
end
phase = NaN(n, 2);
for j = 1:2
    valid = isfinite(response(:, j));
    first = find(diff([false; valid]) == 1);
    last = find(diff([valid; false]) == -1);
    for k = 1:numel(first)
        span = first(k):last(k);
        phase(span, j) = rad2deg(unwrap(angle(response(span, j))));
    end
end
magnitude = 20 * log10(abs(response));
results = table((1:n)', requested, frequency, sampleRate, samples, flags, ...
    quality(:,1) == "OK", magnitude(:,1), phase(:,1), quality(:,1), ...
    quality(:,2) == "OK", magnitude(:,2), phase(:,2), quality(:,2), ...
    'VariableNames', {'Point','RequestedHz','FrequencyHz','SampleRateHz','Samples','Flags', ...
    'Valid1','Magnitude1dB','Phase1deg','Quality1','Valid2','Magnitude2dB','Phase2deg','Quality2'});
invalid = ~results.Valid1 | ((cfg.Mode == 1) & ~results.Valid2);
if any(invalid)
    warning("BoostBodeMonitor:InvalidPoints", "%d point(s) contain invalid results. See Flags and Quality.", nnz(invalid));
end
end

function plotResults(t, mode)
figure('Name', 'Boost Bode Sweep');
layout = tiledlayout(2, 1);
mag = nexttile(layout);
ph = nexttile(layout);
if mode == 1
    semilogx(mag, t.FrequencyHz, t.Magnitude1dB, 'o-', t.FrequencyHz, t.Magnitude2dB, 's-');
    semilogx(ph, t.FrequencyHz, t.Phase1deg, 'o-', t.FrequencyHz, t.Phase2deg, 's-');
    legend(mag, {'Vout / duty (V)', 'IL / duty (A)'}, 'Location', 'best');
else
    semilogx(mag, t.FrequencyHz, t.Magnitude1dB, 'o-');
    semilogx(ph, t.FrequencyHz, t.Phase1deg, 'o-');
end
names = ["Plant", "Current Loop", "Voltage Loop"];
title(mag, names(mode));
ylabel(mag, 'Magnitude (dB)');
ylabel(ph, 'Phase (deg)');
xlabel(ph, 'Frequency (Hz)');
grid(mag, 'on');
grid(ph, 'on');
linkaxes([mag, ph], 'x');
end

function samples = demoSamples(point, cfg, cal)
% 和实际帧一样返回交错的整数采样列，便于离线验证拟合和负反馈符号。
theta = (2*pi*point.FrequencyHz/point.SampleRateHz) * (0:point.ExpectedSamples-1)';
u = cfg.Amplitude;
if cfg.Mode == 1
    duty = 0.2 + u * sin(theta);
    vout = 60 + 20*u * sin(theta - pi/6);
    il = 2 + 6*u * sin(theta + pi/6);
    samples = uint16(round([duty*cal.TBPRD, vout/(3*cal.VoutGain)*4095, il/(3*cal.ILGain)*4095]));
else
    before = -u * 0.51763809 * sin(theta - pi/12);
    after = before + u * sin(theta);
    if cfg.Mode == 2
        samples = uint16(round([(0.2+after)*cal.TBPRD, (0.2+before)*65535]));
    else
        samples = uint16(round(1000 * [2+after, 2+before]));
    end
end
end

function frame = makeFrame(kind, mode, point, seq, count, fs, freq, flags, payload)
% 帧头 23 字节；CRC 不包括开头的 A5 5A。字段单位见 bode_sweep.h。
frame = [uint8([165,90,1,kind,mode]), le16(point), le16(seq), le16(count), ...
    le32(fs), le32(freq), le16(numel(payload)), le16(flags), reshape(payload, 1, [])];
frame = [frame, le16(crc16(frame(3:end)))];
end

function [frame, buffer] = takeFrame(buffer)
frame = [];
offset = find(buffer(1:end-1) == 165 & buffer(2:end) == 90, 1);
if isempty(offset)
    if ~isempty(buffer) && buffer(end) == 165, buffer = buffer(end);
    else, buffer = uint8([]);
    end
    return;
end
buffer = buffer(offset:end);
if numel(buffer) < 23
    return;
end
n = readLE(buffer(20:21));
if buffer(3) ~= 1 || n > 96
    error("BoostBodeMonitor:Protocol", "Invalid protocol version or frame length.");
end
if numel(buffer) < n + 25
    return;
end
endBody = n + 23;
if crc16(buffer(3:endBody)) ~= readLE(buffer(endBody+1:endBody+2))
    error("BoostBodeMonitor:CRC", "SCI frame CRC mismatch.");
end
frame = struct('Type', double(buffer(4)), 'Mode', double(buffer(5)), ...
    'Point', readLE(buffer(6:7)), 'Sequence', readLE(buffer(8:9)), ...
    'Count', readLE(buffer(10:11)), 'Fs', readLE(buffer(12:15)), ...
    'Freq', readLE(buffer(16:19)), 'Flags', readLE(buffer(22:23)), ...
    'Payload', buffer(24:endBody));
buffer = buffer(endBody + 3:end);
end

function value = readLE(bytes)
value = sum(double(bytes) .* (256.^(0:numel(bytes)-1)));
end

function value = signed32(bytes)
value = readLE(bytes);
if value >= 2^31
    value = value - 2^32;
end
end

function bytes = le16(value)
bytes = uint8(mod(floor(double(value) ./ [1, 256]), 256));
end

function bytes = le32(value)
bytes = uint8(mod(floor(double(value) ./ [1, 256, 65536, 16777216]), 256));
end

function crc = crc16(bytes)
crc = uint16(65535);
for byte = bytes
    crc = bitxor(crc, bitshift(uint16(byte), 8));
    for j = 1:8
        top = bitget(crc, 16);
        crc = bitshift(crc, 1);
        if top, crc = bitxor(crc, uint16(4129)); end
    end
end
end

function bestEffortStop(port)
try
    write(port, makeFrame(6, 0, 0, 0, 0, 0, 0, 0, uint8([])), "uint8");
catch
    % 物理串口断开时由 DSP 的保活超时撤销扰动。
end
end
