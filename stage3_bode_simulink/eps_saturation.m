%% Voltage Saturation Comparison
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clc; close all;
end

%% 1. Load Model and Parameters

projectDir = fileparts(mfilename('fullpath'));
run(fullfile(fileparts(projectDir),'params_eps.m'));

modelName = 'eps_simulink';
modelFile = fullfile(projectDir,'eps_simulink.slx');

if ~exist(modelFile,'file')
    error('eps_simulink.slx 파일이 없습니다.');
end

load_system(modelFile);

satBlock = [modelName '/Voltage_Saturation'];
ref_values = [sim_cfg.theta_ref_step, sim_cfg.theta_ref_large];
V_limit = 12;

%% 2. Check Saturation Block

if getSimulinkBlockHandle(satBlock) == -1

    add_block('simulink/Discontinuities/Saturation', ...
        satBlock, ...
        'UpperLimit',num2str(V_limit), ...
        'LowerLimit',num2str(-V_limit), ...
        'Position',[520 185 585 225]);

    controllerPorts = get_param( ...
        [modelName '/PI_Lead_Controller'],'PortHandles');

    plantPorts = get_param( ...
        [modelName '/EPS_Plant'],'PortHandles');

    delete_line(modelName, ...
        controllerPorts.Outport(1),plantPorts.Inport(1));

    add_line(modelName, ...
        'PI_Lead_Controller/1','Voltage_Saturation/1', ...
        'autorouting','on');

    add_line(modelName, ...
        'Voltage_Saturation/1','EPS_Plant/1', ...
        'autorouting','on');
end

%% 3. Check Voltage Logging

saveVoltageBlock = [modelName '/Save_Applied_Voltage'];

if getSimulinkBlockHandle(saveVoltageBlock) == -1

    add_block('simulink/Sinks/To Workspace', ...
        saveVoltageBlock, ...
        'VariableName','applied_voltage_sim', ...
        'SaveFormat','Timeseries', ...
        'Position',[690 90 830 120]);

    add_line(modelName, ...
        'Voltage_Saturation/1','Save_Applied_Voltage/1', ...
        'autorouting','on');
end

%% 4. Simulate Before Saturation

set_param(satBlock, ...
    'UpperLimit','inf', ...
    'LowerLimit','-inf');

results = struct();

for k = 1:numel(ref_values)

    r = ref_values(k);

    set_param([modelName '/Theta_Ref'], ...
        'After',num2str(r,16));

    simOut = sim(modelName);

    theta_ts = simOut.get('theta_sim');
    voltage_ts = simOut.get('applied_voltage_sim');

    results(k).ref = r;
    results(k).t_before = theta_ts.Time;
    results(k).y_before = squeeze(theta_ts.Data);
    results(k).tv_before = voltage_ts.Time;
    results(k).u_before = squeeze(voltage_ts.Data);
end

%% 5. Simulate After Saturation

set_param(satBlock, ...
    'UpperLimit',num2str(V_limit), ...
    'LowerLimit',num2str(-V_limit));

for k = 1:numel(ref_values)

    r = ref_values(k);

    set_param([modelName '/Theta_Ref'], ...
        'After',num2str(r,16));

    simOut = sim(modelName);

    theta_ts = simOut.get('theta_sim');
    voltage_ts = simOut.get('applied_voltage_sim');

    results(k).t_after = theta_ts.Time;
    results(k).y_after = squeeze(theta_ts.Data);
    results(k).tv_after = voltage_ts.Time;
    results(k).u_after = squeeze(voltage_ts.Data);
end

%% 6. Plot Saturation Comparison

figure('Name','Voltage Saturation Comparison', ...
    'Color','w','Position',[100 100 1200 750]);

for k = 1:numel(ref_values)

    r = results(k).ref;

    % Steering angle
    subplot(2,2,2*k-1);

    plot(results(k).t_before,results(k).y_before, ...
        'b-','LineWidth',1.6);
    hold on;

    plot(results(k).t_after,results(k).y_after, ...
        'r--','LineWidth',1.6);

    yline(r,'k:','LineWidth',1.2);

    grid on;
    xlim([0 0.6]);
    xlabel('Time [s]');
    ylabel('Steering Angle [rad]');
    title(sprintf('Step Response (%.2f rad)',r));

    legend('Before Saturation','After Saturation', ...
        'Reference','Location','best');

    % Applied voltage
    subplot(2,2,2*k);

    plot(results(k).tv_before,results(k).u_before, ...
        'b-','LineWidth',1.6);
    hold on;

    plot(results(k).tv_after,results(k).u_after, ...
        'r--','LineWidth',1.6);

    yline(V_limit,'k:','+12 V');
    yline(-V_limit,'k:','-12 V');

    grid on;
    xlim([0 0.6]);
    xlabel('Time [s]');
    ylabel('Applied Voltage [V]');
    title(sprintf('Applied Voltage (%.2f rad)',r));

    legend('Before Saturation','After Saturation', ...
        'Location','best');
end

sgtitle('Voltage Saturation: Before vs After');

%% 7. Performance Comparison

fprintf('\n========== Voltage Saturation Comparison ==========\n');

metricNames = { ...
    'Rise Time [s]'
    'Settling Time [s]'
    'Overshoot [%]'
    'Steady-state Error [%]'
    'Max |Voltage| [V]'};

for k = 1:numel(ref_values)

    r = results(k).ref;

    infoBefore = stepinfo( ...
        results(k).y_before, ...
        results(k).t_before,r, ...
        'SettlingTimeThreshold',0.02);

    infoAfter = stepinfo( ...
        results(k).y_after, ...
        results(k).t_after,r, ...
        'SettlingTimeThreshold',0.02);

    essBefore = abs(r-results(k).y_before(end))/abs(r)*100;
    essAfter = abs(r-results(k).y_after(end))/abs(r)*100;

    vBefore = max(abs(results(k).u_before(:)));
    vAfter = max(abs(results(k).u_after(:)));

    before = [ ...
        infoBefore.RiseTime
        infoBefore.SettlingTime
        infoBefore.Overshoot
        essBefore
        vBefore];

    after = [ ...
        infoAfter.RiseTime
        infoAfter.SettlingTime
        infoAfter.Overshoot
        essAfter
        vAfter];

    fprintf('\nReference Step: %.2f rad\n',r);
    fprintf('%-27s %12s %12s\n', ...
        'Metric','Sat OFF','Sat ON');
    fprintf('%s\n',repmat('-',1,53));

    for j = 1:numel(metricNames)
        fprintf('%-27s %12.4f %12.4f\n', ...
            metricNames{j},before(j),after(j));
    end

    if vBefore > V_limit
        fprintf('Saturation Occurred: YES\n');
    else
        fprintf('Saturation Occurred: NO\n');
    end
end

%% 8. Restore Model

set_param([modelName '/Theta_Ref'], ...
    'After',num2str(sim_cfg.theta_ref_step,16));

set_param(satBlock, ...
    'UpperLimit',num2str(V_limit), ...
    'LowerLimit',num2str(-V_limit));

save_system(modelName);
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    open_system(modelName);
end