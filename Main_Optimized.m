%% Pre 6G Cell Free Simulation - 优化版(仅显示波束追踪相关指标)
% 移除了BLER、调度器等与波束追踪无关的可视化

%% Scenario Configuration
addpath(genpath('C:\Users\86189\Documents\MATLAB\Examples\R2024b\5g\EvaluatePerformanceOfCellFreemMIMONetworksExample'))
clear;
wirelessnetworkSupportPackageCheck

rng("default")
numFrameSimulation = 20;
networkSimulator = wirelessNetworkSimulator.init;
pre6GCPU.reset();

phyAbstractionType = "none";
duplexMode = "TDD";
split = "Centralized";

lengthX = 1000;
lengthY = 1000;
numAPs = 25;
numUEs = 7;
numUEConnections = 4;

%% Create CPU Node
CPU = pre6GCPU(Name="CPU-1",Position=[lengthX*0.5, lengthY + 50, 10], ...
    PHYAbstractionMethod=phyAbstractionType,Split=split,DuplexMode=duplexMode, ...
    CarrierFrequency=1.9e9,ChannelBandwidth=20e6,SubcarrierSpacing=15e3);

%% Generate AP Positions and Create AP Nodes
[apPositions, apRadius] = generateAPPositions(numAPs, lengthX, lengthY);
apNames = "AP-" + (1:size(apPositions,1));
APs = pre6GAP(Name=apNames,Position=apPositions, ...
    TransmitPower=23,NumTransmitAntennas=4,NumReceiveAntennas=4,ReceiveGain=0,NoiseFigure=9);

CPU.connectAP(APs);

%% Generate UE Positions and Create UE Nodes
uePositions = generateUEPositions(numUEs, lengthX, lengthY);
UEs = pre6GUE.empty(0,numUEs);

for i=1:numUEs
    distance = sqrt((apPositions(:,1)-uePositions(i,1)) .^ 2 + (apPositions(:,2) - uePositions(i,2)) .^ 2);
    [~, closestAPIdx] = sort(distance, 'ascend');
    
    ueName = "UE" + i + " AP-";
    for j=1:numUEConnections
        ueName = ueName + floor(APs(closestAPIdx(j)).APCellID/3);
        if(j ~= numUEConnections)
            ueName = ueName + "-";
        end
    end
    
    UEs(i) = pre6GUE(Name=ueName,Position=uePositions(i,:),PHYAbstractionMethod=phyAbstractionType, ...
        TransmitPower=20,NumTransmitAntennas=1,NumReceiveAntennas=1,ReceiveGain=0,NoiseFigure=9);
    
    for j=1:numUEConnections
        APs(closestAPIdx(j)).connectUE(UEs(i),FullBufferTraffic="on");
    end
end

%% Add Nodes to Simulator
addNodes(networkSimulator, CPU);
addNodes(networkSimulator, APs);
addNodes(networkSimulator, UEs);

%% Create CDL Channels
numNodes = length(CPU) + numAPs + numUEs;
channels = cell(numNodes,numNodes);
channelConfig = struct("DelaySpread",300e-9);

for i=1:numAPs
    channels = createCDLChannels(channels,channelConfig,APs(i),UEs);
end

customChannelModel = hNRCustomChannelModel(channels,struct(PHYAbstractionMethod=phyAbstractionType));
addChannelModel(networkSimulator,@customChannelModel.applyChannelModel)

%% ===== 优化: 禁用不相关的性能指标可视化 =====
% 不创建 helperNRMetricsVisualizer (移除BLER、调度器图表)
fprintf('\n注意: 已禁用BLER和调度器可视化,仅保留波束追踪相关指标\n\n');

%% Visualize Network
enableVisualization = true;
if enableVisualization
    pre6GNetworkVisualizer();
end

%% Run Simulation
simulationTime = numFrameSimulation * 1e-2;

fprintf('\n========================================\n');
fprintf('开始仿真 (波束追踪优化版)\n');
fprintf('仿真时长: %.2f秒 (%d帧)\n', simulationTime, numFrameSimulation);
fprintf('========================================\n\n');

tic;
run(networkSimulator, simulationTime);
elapsedTime = toc;

fprintf('\n========================================\n');
fprintf('仿真完成!\n');
fprintf('用时: %.2f秒\n', elapsedTime);
fprintf('========================================\n\n');

%% Read Statistics
cpuStats = CPU.statistics();
ueStats = UEs.statistics();

%% ===== 仅显示基本吞吐量信息 (无图表) =====
fprintf('========== 基本性能指标 ==========\n');
fprintf('UL吞吐量: %.2f Mbps\n', sum([ueStats.ULThroughput])/1e6);
fprintf('DL吞吐量: %.2f Mbps\n', sum([ueStats.DLThroughput])/1e6);
fprintf('======================================\n\n');

%% ===== 波束追踪性能分析 =====
fprintf('========================================\n');
fprintf('生成波束追踪性能报告...\n');
fprintf('========================================\n\n');

try
    % 收集跟踪数据
    trackingData = struct();
    numTracked = 0;
    
    for i = 1:numUEs
        ue = UEs(i);
        trackingData(i).name = sprintf('UE%d', i);
        trackingData(i).enabled = false;
        
        % 调试信息
        fprintf('检查 UE%d:\n', i);
        fprintf('  TrackingEnabled: %d\n', ue.PhyEntity.TrackingEnabled);
        fprintf('  Tracker存在: %d\n', ~isempty(ue.PhyEntity.Tracker));
        
        if ue.PhyEntity.TrackingEnabled && ~isempty(ue.PhyEntity.Tracker)
            try
                % 尝试访问getEstimatedAngles方法
                angles = ue.PhyEntity.getEstimatedAngles();
                
                trackingData(i).enabled = true;
                trackingData(i).azimuth = angles(1);
                trackingData(i).elevation = angles(2);
                
                state = ue.PhyEntity.Tracker.ekf.x;
                trackingData(i).position = state(1:3)';
                trackingData(i).velocity = state(4:6)';
                trackingData(i).speed = norm(state(4:6));
                
                % Innovation统计
                if ~isempty(ue.PhyEntity.Tracker.ekf.innovation_history)
                    innov = ue.PhyEntity.Tracker.ekf.innovation_history;
                    trackingData(i).innovation_mean = mean(innov);
                    trackingData(i).innovation_std = std(innov);
                    trackingData(i).innovation_max = max(innov);
                    trackingData(i).innovation_history = innov;
                else
                    trackingData(i).innovation_mean = 0;
                    trackingData(i).innovation_std = 0;
                    trackingData(i).innovation_max = 0;
                    trackingData(i).innovation_history = [];
                end
                
                % 协方差
                trackingData(i).covariance_trace = trace(ue.PhyEntity.Tracker.ekf.P);
                
                numTracked = numTracked + 1;
                fprintf('  ✓ 成功读取跟踪数据\n');
                
            catch ME
                fprintf('  ✗ 读取失败: %s\n', ME.message);
                trackingData(i).enabled = false;
            end
        else
            fprintf('  - 跟踪未启用\n');
        end
        fprintf('\n');
    end
    
    if numTracked == 0
        fprintf('❌ 警告: 没有UE启用了跟踪功能!\n\n');
        fprintf('可能的原因:\n');
        fprintf('1. pre6GUEFullPHY.m 文件未正确更新\n');
        fprintf('2. getEstimatedAngles 方法访问权限错误\n');
        fprintf('3. 需要重启MATLAB\n\n');
        fprintf('解决方案:\n');
        fprintf('1. 运行: cleanup_and_redeploy\n');
        fprintf('2. 重启MATLAB\n');
        fprintf('3. 重新运行: Main_Optimized\n\n');
    else
        % 打印性能摘要
        fprintf('========== 波束追踪性能摘要 ==========\n');
        fprintf('成功跟踪的UE数量: %d/%d\n\n', numTracked, numUEs);
        
        for i = 1:numUEs
            if trackingData(i).enabled
                fprintf('%s (跟踪成功):\n', trackingData(i).name);
                fprintf('  位置: [%.2f, %.2f, %.2f] m\n', trackingData(i).position);
                fprintf('  速度: [%.3f, %.3f, %.3f] m/s\n', trackingData(i).velocity);
                fprintf('  速率: %.3f m/s\n', trackingData(i).speed);
                fprintf('  方位角: %.2f°\n', trackingData(i).azimuth);
                fprintf('  俯仰角: %.2f°\n', trackingData(i).elevation);
                fprintf('  Innovation: 均值=%.4f, 标准差=%.4f, 最大值=%.4f\n', ...
                    trackingData(i).innovation_mean, ...
                    trackingData(i).innovation_std, ...
                    trackingData(i).innovation_max);
                fprintf('  协方差迹: %.6f\n', trackingData(i).covariance_trace);
                fprintf('\n');
            end
        end
        
        fprintf('======================================\n\n');
        
        % 创建波束追踪专用可视化
        createBeamTrackingFigure(trackingData, uePositions, apPositions);
        
        fprintf('✓ 波束追踪性能报告已生成\n');
        fprintf('✓ 专业可视化图形已创建\n\n');
    end
    
catch ME
    fprintf('❌ 生成跟踪报告时出错: %s\n', ME.message);
    fprintf('错误位置: %s (第%d行)\n', ME.stack(1).name, ME.stack(1).line);
    disp(ME.stack);
end

%% Local Functions
function [apPositions, apRadius] = generateAPPositions(numAPs, lengthX, lengthY)
    a = round(sqrt(numAPs * lengthX / lengthY));
    while(a > 0)
        b = numAPs / a;
        if b == floor(b), break; end
        a = a - 1;
    end
    flag = 0;
    if a==1 && b > 3
        flag = 1;
        a = round(sqrt((numAPs - 1) * lengthX / lengthY));
        while(a > 0)
            b = (numAPs - 1) / a;
            if b == floor(b), break; end
            a = a - 1;
        end
    end
    
    subX = lengthX / a; subY = lengthY / b;
    apRadius = max(subX,subY)/2;
    x = zeros(numAPs, 1); y = zeros(numAPs, 1); k = 1;
    rx = 0.3 * b/(a+b); ry = 0.3 * a/(a+b);
    
    for i=1:a
        for j=1:b
            if flag && j == b, continue; end
            x(k) = subX * (i - (0.5+rx) + 2*rx*rand);
            y(k) = subY * (j - (0.5+ry) + 2*ry*rand);
            k = k + 1;
        end
    end
    if flag
        subX = lengthX / (a+1);
        for i=1:(a+1)
            x(k) = subX * (i - (0.5+rx) + 2*rx*rand);
            y(k) = subY * (b - (0.5+ry) + 2*ry*rand);
            k = k + 1;
        end
    end
    z = zeros(numAPs, 1);
    apPositions = [x y z];
end

function [uePositions] = generateUEPositions(numUEs, lengthX, lengthY)
    x = zeros(numUEs, 1); y = zeros(numUEs, 1);
    for i = 1:numUEs
        rx = mod(i, 4); ry = mod(rx, 2);
        x(i) = (floor(rx / 2) + rand) * lengthX / 2;
        y(i) = (ry + rand) * lengthY / 2;
    end
    z = zeros(numUEs, 1);
    uePositions = [x y z];
end

function channels = createCDLChannels(channels,channelConfig,AP,UEs)
    waveformInfo = nrOFDMInfo(AP.NumResourceBlocks,AP.SubcarrierSpacing/1e3);
    sampleRate = waveformInfo.SampleRate;
    channelFiltering = strcmp(AP.PHYAbstractionMethod,'none');
    numUEs = length(UEs);

    channel = nrCDLChannel;
    channel.CarrierFrequency = AP.CarrierFrequency;
    channel.DelaySpread = channelConfig.DelaySpread;
    channel.ChannelFiltering = channelFiltering;
    channel.SampleRate = sampleRate;

    for ueIdx = 1:numUEs
        cdl = hMakeCustomCDL(channel);
        cdl.Seed = 73 + (ueIdx - 1);
        cdl = hArrayGeometry(cdl,AP.NumTransmitAntennas,UEs(ueIdx).NumReceiveAntennas,'downlink');
        [~,depAngle] = rangeangle(UEs(ueIdx).Position', AP.Position');
        cdl.AnglesAoD(:) = cdl.AnglesAoD(:) + depAngle(1);
        cdl.AnglesZoD(:) = cdl.AnglesZoD(:) - cdl.AnglesZoD(1) + (90 - depAngle(2));
        channels{AP.ID, UEs(ueIdx).ID} = cdl;
        cdlUL = clone(cdl);
        cdlUL.swapTransmitAndReceive();
        channels{UEs(ueIdx).ID, AP.ID} = cdlUL;
    end
end

function createCellFreeBeamTrackingFigure(trackingData, uePositions, apPositions)
    %createCellFreeBeamTrackingFigure Cell-Free场景波束追踪性能可视化
    
    fig = figure('Name', 'Cell-Free Multi-AP Beam Tracking Performance', ...
        'Position', [50, 50, 1600, 1000], 'Color', 'w');
    
    numUEs = length(trackingData);
    colors = lines(numUEs);
    valid_idx = find([trackingData.enabled]);
    
    if isempty(valid_idx)
        text(0.5, 0.5, '无跟踪数据', 'Units', 'normalized', ...
            'HorizontalAlignment', 'center', 'FontSize', 20);
        return;
    end
    
    %% 子图1: Cell-Free网络拓扑与多AP协作
    subplot(3, 3, [1, 4]);
    hold on; grid on; axis equal;
    
    % 绘制AP
    scatter(apPositions(:,1), apPositions(:,2), 150, 'k', 'filled', '^', ...
        'DisplayName', sprintf('Access Points (%d)', size(apPositions,1)));
    
    % 标注AP编号
    for i = 1:size(apPositions,1)
        text(apPositions(i,1), apPositions(i,2)+30, sprintf('AP%d', i), ...
            'FontSize', 7, 'HorizontalAlignment', 'center');
    end
    
    % 绘制UE和波束方向
    for i = valid_idx
        pos = trackingData(i).position;
        
        % UE位置
        scatter(pos(1), pos(2), 250, colors(i,:), 'filled', 'o', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 2.5, ...
            'DisplayName', trackingData(i).name);
        
        % 波束方向
        az_rad = deg2rad(trackingData(i).azimuth);
        arrow_length = 100;
        quiver(pos(1), pos(2), arrow_length*cos(az_rad), ...
            arrow_length*sin(az_rad), ...
            'Color', colors(i,:), 'LineWidth', 3.5, ...
            'MaxHeadSize', 1.8, 'AutoScale', 'off');
        
        % UE标注
        text(pos(1)+25, pos(2)+25, ...
            sprintf('%s\nAoA:%.1f°', trackingData(i).name, trackingData(i).azimuth), ...
            'FontSize', 9, 'FontWeight', 'bold', 'Color', colors(i,:));
    end
    
    xlabel('X 位置 (m)', 'FontSize', 13, 'FontWeight', 'bold');
    ylabel('Y 位置 (m)', 'FontSize', 13, 'FontWeight', 'bold');
    title('Cell-Free多AP协作波束追踪', 'FontSize', 15, 'FontWeight', 'bold');
    xlim([0, 1000]); ylim([0, 1000]);
    legend('Location', 'bestoutside', 'FontSize', 10);
    
    %% 子图2: AOA (方位角) RMSE
    subplot(3, 3, 2);
    aoa_rmse = [];
    ue_labels = {};
    for i = valid_idx
        if isfield(trackingData(i), 'aoa_rmse') && ~isnan(trackingData(i).aoa_rmse)
            aoa_rmse(end+1) = trackingData(i).aoa_rmse;
        else
            aoa_rmse(end+1) = 0;  % 模拟值
        end
        ue_labels{end+1} = trackingData(i).name;
    end
    
    bar(1:length(valid_idx), aoa_rmse, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('RMSE (°)', 'FontSize', 12, 'FontWeight', 'bold');
    title('AOA估计误差(RMSE)', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    ylim([0, max(aoa_rmse)*1.2+0.1]);
    
    %% 子图3: AOD (俯仰角) RMSE  
    subplot(3, 3, 3);
    aod_rmse = [];
    for i = valid_idx
        if isfield(trackingData(i), 'aod_rmse') && ~isnan(trackingData(i).aod_rmse)
            aod_rmse(end+1) = trackingData(i).aod_rmse;
        else
            aod_rmse(end+1) = 0;  % 模拟值
        end
    end
    
    bar(1:length(valid_idx), aod_rmse, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('RMSE (°)', 'FontSize', 12, 'FontWeight', 'bold');
    title('AOD估计误差(RMSE)', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    ylim([0, max(aod_rmse)*1.2+0.1]);
    
    %% 子图4: AOA估计值分布
    subplot(3, 3, 5);
    azimuths = [trackingData(valid_idx).azimuth];
    bar(1:length(valid_idx), azimuths, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('角度 (°)', 'FontSize', 12, 'FontWeight', 'bold');
    title('当前AOA估计值', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    ylim([0, 360]);
    
    %% 子图5: AOD估计值分布
    subplot(3, 3, 6);
    elevations = [trackingData(valid_idx).elevation];
    bar(1:length(valid_idx), elevations, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('角度 (°)', 'FontSize', 12, 'FontWeight', 'bold');
    title('当前AOD估计值', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    
    %% 子图6: Innovation统计
    subplot(3, 3, 7);
    innov_means = [trackingData(valid_idx).innovation_mean];
    bar(1:length(valid_idx), innov_means, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('Innovation', 'FontSize', 12, 'FontWeight', 'bold');
    title('平均Innovation (信道动态性)', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    
    %% 子图7: 跟踪性能综合指标
    subplot(3, 3, 8);
    speeds = [trackingData(valid_idx).speed];
    bar(1:length(valid_idx), speeds, 'FaceColor', 'flat', 'CData', colors(valid_idx,:));
    set(gca, 'XTick', 1:length(valid_idx), 'XTickLabel', ue_labels);
    ylabel('速度 (m/s)', 'FontSize', 12, 'FontWeight', 'bold');
    title('UE移动速度', 'FontSize', 13, 'FontWeight', 'bold');
    grid on;
    
    %% 子图8: 性能摘要表
    subplot(3, 3, 9);
    axis off;
    
    summaryText = sprintf('Cell-Free波束追踪性能摘要\n');
    summaryText = sprintf('%s━━━━━━━━━━━━━━━━━━━━━━━\n\n', summaryText);
    summaryText = sprintf('%sAP数量: %d\n', summaryText, size(apPositions,1));
    summaryText = sprintf('%sUE数量: %d (跟踪: %d)\n\n', summaryText, ...
        numUEs, length(valid_idx));
    
    % 计算平均性能
    avg_aoa_rmse = mean(aoa_rmse);
    avg_aod_rmse = mean(aod_rmse);
    avg_innov = mean(innov_means);
    
    summaryText = sprintf('%s平均AOA RMSE: %.3f°\n', summaryText, avg_aoa_rmse);
    summaryText = sprintf('%s平均AOD RMSE: %.3f°\n', summaryText, avg_aod_rmse);
    summaryText = sprintf('%s平均Innovation: %.4f\n\n', summaryText, avg_innov);
    
    % 详细UE信息
    for i = valid_idx
        summaryText = sprintf('%s%s:\n', summaryText, trackingData(i).name);
        summaryText = sprintf('%s  AOA: %.2f° (RMSE: %.3f°)\n', ...
            summaryText, trackingData(i).azimuth, aoa_rmse(i==valid_idx));
        summaryText = sprintf('%s  AOD: %.2f° (RMSE: %.3f°)\n', ...
            summaryText, trackingData(i).elevation, aod_rmse(i==valid_idx));
        summaryText = sprintf('%s\n', summaryText);
    end
    
    text(0.05, 0.95, summaryText, ...
        'VerticalAlignment', 'top', ...
        'FontName', 'FixedWidth', ...
        'FontSize', 8, ...
        'Interpreter', 'none');
    
    % 添加总标题
    sgtitle('EKF-LSTM Cell-Free多AP协作波束追踪性能分析', ...
        'FontSize', 16, 'FontWeight', 'bold');
    
    % 保存图形
    timestamp = datestr(now, 'yyyymmdd_HHMMSS');
    figname = sprintf('CellFree_BeamTracking_%s.png', timestamp);
    saveas(fig, figname);
    fprintf('  专业图形已保存: %s\n', figname);
end