%% Road Load Disturbance Verification
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clc; close all;
end

folder = fileparts(mfilename('fullpath'));
run(fullfile(fileparts(folder),'params_eps.m'));

src = 'eps_simulink';
mdl = 'eps_simulink_disturbance';

%% Load Controller
load_system(fullfile(folder,[src '.slx']));

blk = [src '/PI_Lead_Controller'];
C = tf(eval(get_param(blk,'Numerator')), ...
       eval(get_param(blk,'Denominator')));

[num,den] = tfdata(C,'v');

ref = 0.2;
t_dist = 1.5;
Tload = 2;
T_end = 3;

tolPct = [2 5];
tol = ref*tolPct/100;

%% Create Simulink Model
if bdIsLoaded(mdl)
    close_system(mdl,0);
end

tmp = 'eps_disturbance_temp';

if bdIsLoaded(tmp)
    close_system(tmp,0);
end

new_system(tmp);

set_param(tmp,'StopTime',num2str(T_end), ...
    'Solver','ode45','MaxStep','1e-4', ...
    'RelTol','1e-6','AbsTol','1e-8');

add = @(lib,name,pos) add_block(lib,[tmp '/' name], ...
    'Position',pos);

add_block([src '/EPS_Plant'],[tmp '/EPS_Plant'], ...
    'Position',[650 160 770 260]);

add('simulink/Sources/Step','Ref',[30 130 70 160]);
set_param([tmp '/Ref'],'Time','0','Before','0', ...
    'After',num2str(ref));

add('simulink/Math Operations/Sum','Error',[180 130 210 170]);
set_param([tmp '/Error'],'Inputs','+-');

add('simulink/Continuous/Transfer Fcn','Controller', ...
    [300 130 450 180]);
set_param([tmp '/Controller'], ...
    'Numerator',mat2str(num,16), ...
    'Denominator',mat2str(den,16));

add('simulink/Discontinuities/Saturation','Sat', ...
    [520 135 570 175]);
set_param([tmp '/Sat'], ...
    'UpperLimit',num2str(Vmax), ...
    'LowerLimit',num2str(-Vmax));

add('simulink/Sources/Step','Tload',[430 280 480 310]);
set_param([tmp '/Tload'], ...
    'Time',num2str(t_dist), ...
    'Before','0','After','0');

add('simulink/Sinks/To Workspace','SaveTheta', ...
    [820 130 940 160]);
set_param([tmp '/SaveTheta'], ...
    'VariableName','theta_sim','SaveFormat','Timeseries');

add('simulink/Sinks/To Workspace','SaveVoltage', ...
    [820 200 940 230]);
set_param([tmp '/SaveVoltage'], ...
    'VariableName','voltage_sim','SaveFormat','Timeseries');

%% Connect Blocks
connections = {
    'Ref/1','Error/1'
    'Error/1','Controller/1'
    'Controller/1','Sat/1'
    'Sat/1','EPS_Plant/1'
    'Tload/1','EPS_Plant/2'
    'EPS_Plant/1','Error/2'
    'EPS_Plant/1','SaveTheta/1'
    'Sat/1','SaveVoltage/1'
};

for k = 1:size(connections,1)
    add_line(tmp,connections{k,1},connections{k,2}, ...
        'autorouting','on');
end

%% Run Simulations
torques = [0 Tload];
R = struct();

for k = 1:2
    set_param([tmp '/Tload'],'After',num2str(torques(k)));

    out = sim(tmp);
    th = out.get('theta_sim');
    va = out.get('voltage_sim');

    R(k).t = th.Time;
    R(k).y = squeeze(th.Data);
    R(k).tv = va.Time;
    R(k).u = squeeze(va.Data);
end

%% Steering Angle
figure('Name','Steering Angle - Road Load Disturbance', ...
    'Color','w');

plot(R(1).t,R(1).y,'b-', ...
     R(2).t,R(2).y,'r--','LineWidth',1.5);
hold on;

plot([0 T_end],[ref ref],'k--');
yl = ylim;
plot([t_dist t_dist],yl,'k:');
ylim(yl);

grid on;
xlabel('Time [s]');
ylabel('Steering Angle [rad]');
title('Steering Angle - Road Load Disturbance');

legend('Without Disturbance','With Disturbance', ...
    'Reference','Disturbance Time','Location','best');

%% Applied Voltage
figure('Name','Applied Voltage - Road Load Disturbance', ...
    'Color','w');

plot(R(1).tv,R(1).u,'b-', ...
     R(2).tv,R(2).u,'r--','LineWidth',1.5);
hold on;

plot([0 T_end],[Vmax Vmax],'k:');
plot([0 T_end],[-Vmax -Vmax],'k:');

yl = ylim;
plot([t_dist t_dist],yl,'k--');
ylim(yl);

grid on;
xlabel('Time [s]');
ylabel('Applied Voltage [V]');
title('Applied Voltage - Road Load Disturbance');

legend('Without Disturbance','With Disturbance', ...
    '+12 V','-12 V','Disturbance Time', ...
    'Location','best');

%% Calculate Recovery Time
t = R(2).t;
y = R(2).y;

% Deviation from response without disturbance
y0 = interp1(R(1).t,R(1).y,t,'linear');

idx = t >= t_dist;
td = t(idx);
dev = y(idx)-y0(idx);

maxDev = max(abs(dev));
finalErr = abs(ref-y(end));
maxVolt = max(abs(R(2).u));

recovery = NaN(size(tol));

for k = 1:numel(tol)
    lastOutside = find(abs(dev)>tol(k),1,'last');

    if isempty(lastOutside)
        recovery(k) = 0;
    elseif lastOutside < numel(td)
        recovery(k) = td(lastOutside+1)-t_dist;
    end
end

%% Results
fprintf('\n=== Road Load Disturbance Verification ===\n');
fprintf('Disturbance Torque   : %.2f N*m\n',Tload);
fprintf('Disturbance Time     : %.2f s\n',t_dist);
fprintf('Max Angle Deviation  : %.5f rad\n',maxDev);
fprintf('Final Tracking Error : %.5f rad\n',finalErr);
fprintf('Max Applied Voltage  : %.2f V\n',maxVolt);

fprintf('\nTolerance    Recovery Time    Target (<= 0.5 s)\n');

for k = 1:numel(tol)
    result = 'FAIL';

    if ~isnan(recovery(k)) && recovery(k) <= 0.5
        result = 'PASS';
    end

    fprintf('%2d%% (%.3f)   %8.4f s       %s\n', ...
        tolPct(k),tol(k),recovery(k),result);
end

%% Disturbance Recovery Plot
figure('Name','Disturbance Recovery - 2% and 5%', ...
    'Color','w');

plot(td,dev,'b','LineWidth',1.5);
hold on;

yline(tol(1),'r--','+2%');
yline(-tol(1),'r--','-2%');

yline(tol(2),'k:','+5%');
yline(-tol(2),'k:','-5%');

xline(t_dist,'k--','Disturbance');

grid on;
xlabel('Time [s]');
ylabel('Angle Deviation [rad]');
title('Disturbance Recovery - 2% and 5%');

%% Save Simulink Model
set_param([tmp '/Tload'],'After',num2str(Tload));
distFile = fullfile(folder,[mdl '.slx']);
if isfile(distFile)
    delete(distFile);
end
save_system(tmp,distFile);
close_system(tmp,0);

if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    open_system(distFile);
end
