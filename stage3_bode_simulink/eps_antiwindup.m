
%% Anti-windup Comparison
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clc; close all;
end

folder = fileparts(mfilename('fullpath'));
run(fullfile(fileparts(folder),'params_eps.m'));

src = 'eps_simulink';
mdl = 'eps_simulink_antiwindup';
load_system(fullfile(folder,[src '.slx']));

%% 1. Controller
blk = [src '/PI_Lead_Controller'];
C = tf(eval(get_param(blk,'Numerator')), ...
       eval(get_param(blk,'Denominator')));

z = zero(C);
assert(numel(z)==2 && all(abs(imag(z))<1e-6) ...
    && all(real(z)<0),'Check PI + Lead controller.');

wi = min(abs(real(z)));
Lead = minreal(C*tf([1 0],[1 wi]),1e-6);
[nL,dL] = tfdata(Lead,'v');

%% 2. Create Simulink Model
if bdIsLoaded(mdl)
    close_system(mdl,0);
end

new_system(mdl);

set_param(mdl,'StopTime',num2str(sim_cfg.T_end), ...
    'Solver','ode45','MaxStep','1e-4', ...
    'RelTol','1e-6','AbsTol','1e-8');

add = @(lib,name,pos) add_block(lib,[mdl '/' name], ...
    'Position',pos);

add_block([src '/EPS_Plant'],[mdl '/EPS_Plant'], ...
    'Position',[800 160 920 260]);

add('simulink/Sources/Step','Ref',[30 170 70 200]);
set_param([mdl '/Ref'],'Time','0','Before','0', ...
    'After',num2str(sim_cfg.theta_ref_step));

add('simulink/Math Operations/Sum','Error',[110 170 140 210]);
set_param([mdl '/Error'],'Inputs','+-');

add('simulink/Continuous/Transfer Fcn','Lead', ...
    [200 170 310 210]);
set_param([mdl '/Lead'],'Numerator',mat2str(nL,16), ...
    'Denominator',mat2str(dL,16));

add('simulink/Math Operations/Gain','Ki',[340 280 390 320]);
set_param([mdl '/Ki'],'Gain',num2str(wi,16));

add('simulink/Math Operations/Sum','IntSum',[450 280 480 330]);
set_param([mdl '/IntSum'],'Inputs','++');

add('simulink/Continuous/Integrator','Integrator', ...
    [520 285 550 325]);

add('simulink/Math Operations/Sum','PISum',[590 175 620 225]);
set_param([mdl '/PISum'],'Inputs','++');

add('simulink/Discontinuities/Saturation','Sat', ...
    [680 180 730 220]);
set_param([mdl '/Sat'],'UpperLimit',num2str(Vmax), ...
    'LowerLimit',num2str(-Vmax));

add('simulink/Math Operations/Sum','AWError', ...
    [690 385 720 435]);
set_param([mdl '/AWError'],'Inputs','+-');

add('simulink/Math Operations/Gain','Kaw',[560 390 620 430]);
set_param([mdl '/Kaw'],'Gain','0');

add('simulink/Sources/Constant','Tload',[690 285 730 315]);
set_param([mdl '/Tload'],'Value','0');

add('simulink/Sinks/To Workspace','SaveTheta', ...
    [970 160 1070 190]);
set_param([mdl '/SaveTheta'],'VariableName','theta_sim', ...
    'SaveFormat','Timeseries');

add('simulink/Sinks/To Workspace','SaveVoltage', ...
    [970 230 1070 260]);
set_param([mdl '/SaveVoltage'],'VariableName','voltage_sim', ...
    'SaveFormat','Timeseries');

%% 3. Connect Blocks
lines = {
    'Ref/1','Error/1'
    'Error/1','Lead/1'
    'Lead/1','PISum/1'
    'Lead/1','Ki/1'
    'Ki/1','IntSum/1'
    'IntSum/1','Integrator/1'
    'Integrator/1','PISum/2'
    'PISum/1','Sat/1'
    'Sat/1','EPS_Plant/1'
    'Tload/1','EPS_Plant/2'
    'EPS_Plant/1','Error/2'
    'EPS_Plant/1','SaveTheta/1'
    'Sat/1','SaveVoltage/1'
    'Sat/1','AWError/1'
    'PISum/1','AWError/2'
    'AWError/1','Kaw/1'
    'Kaw/1','IntSum/2'
};

for k = 1:size(lines,1)
    add_line(mdl,lines{k,1},lines{k,2},'autorouting','on');
end

%% 4. Simulation
refs = [sim_cfg.theta_ref_step,sim_cfg.theta_ref_large];
gains = [0 2];
R = struct();

for k = 1:numel(refs)
    for j = 1:2

        set_param([mdl '/Ref'],'After',num2str(refs(k),16));
        set_param([mdl '/Kaw'],'Gain',num2str(gains(j)));

        out = sim(mdl);
        th = out.get('theta_sim');
        va = out.get('voltage_sim');

        R(k,j).t = th.Time;
        R(k,j).y = squeeze(th.Data);
        R(k,j).tv = va.Time;
        R(k,j).u = squeeze(va.Data);

        info = stepinfo(R(k,j).y,R(k,j).t,refs(k), ...
            'SettlingTimeThreshold',0.02);

        R(k,j).m = [info.RiseTime,info.SettlingTime, ...
            info.Overshoot, ...
            abs(refs(k)-R(k,j).y(end))/abs(refs(k))*100, ...
            max(abs(R(k,j).u))];
    end
end

%% 5. Response Comparison
figure('Name','Anti-windup Comparison', ...
    'Color','w','Position',[100 100 1100 700]);

for k = 1:numel(refs)

    subplot(2,2,2*k-1);
    plot(R(k,1).t,R(k,1).y,'b-', ...
         R(k,2).t,R(k,2).y,'r--','LineWidth',1.5);
    hold on;
    yline(refs(k),'k:','Reference');
    grid on; xlim([0 0.8]);
    xlabel('Time [s]');
    ylabel('Steering Angle [rad]');
    title(sprintf('Steering Angle (%.2f rad)',refs(k)));
    legend('Without AW','With AW','Reference', ...
        'Location','best');

    subplot(2,2,2*k);
    plot(R(k,1).tv,R(k,1).u,'b-', ...
         R(k,2).tv,R(k,2).u,'r--','LineWidth',1.5);
    hold on;
    yline(Vmax,'k:','+12 V');
    yline(-Vmax,'k:','-12 V');
    grid on; xlim([0 0.8]);
    xlabel('Time [s]');
    ylabel('Applied Voltage [V]');
    title(sprintf('Applied Voltage (%.2f rad)',refs(k)));
    legend('Without AW','With AW','Location','best');
end

sgtitle('Anti-windup: Before vs After');

%% 6. Performance Results
names = {'Rise Time [s]','Settling Time [s]', ...
         'Overshoot [%]','Final Error [%]', ...
         'Max |Voltage| [V]'};

fprintf('\n========== Anti-windup Comparison ==========\n');

for k = 1:numel(refs)

    fprintf('\nReference Step: %.2f rad\n',refs(k));
    fprintf('%-25s %12s %12s\n', ...
        'Metric','AW OFF','AW ON');
    fprintf('%s\n',repmat('-',1,51));

    for m = 1:numel(names)
        fprintf('%-25s %12.4f %12.4f\n', ...
            names{m},R(k,1).m(m),R(k,2).m(m));
    end
end

%% 7. Save Model
set_param([mdl '/Ref'],'After',num2str(refs(1),16));
set_param([mdl '/Kaw'],'Gain','1');
awFile = fullfile(folder,[mdl '.slx']);
if isfile(awFile)
    delete(awFile);
end
save_system(mdl,awFile);
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    open_system(mdl);
end
