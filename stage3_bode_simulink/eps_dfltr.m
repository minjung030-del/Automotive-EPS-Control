%% Derivative Filter Verification
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clc; close all;
end
folder = fileparts(mfilename('fullpath'));
run(fullfile(fileparts(folder),'params_eps.m'));

src = 'eps_simulink';
mdl = 'eps_simulink_dfltr';
load_system(fullfile(folder,[src '.slx']));

%% 1. Controller
blk = [src '/PI_Lead_Controller'];
C = tf(eval(get_param(blk,'Numerator')), ...
       eval(get_param(blk,'Denominator')));

wp = max(abs(pole(C)));
Cf = C;
Cnf = minreal(C*tf([1/wp 1],[1/1e4 1]),1e-7);
Cs = {Cnf,Cf};

%% 2. Bode Plot
figure('Name','Derivative Filter - Bode','Color','w');
bodemag(Cnf,Cf,{1,1e5});
grid on;
legend('Without Filter','With Filter','Location','best');
title('Derivative Filter - Frequency Response');

%% 3. Stability Margins
L = {Cnf*Gp,Cf*Gp};
M = zeros(2,4);

names = {'Without Filter - PM / GM', ...
         'With Filter - PM / GM'};

for j = 1:2
    [gm,pm,wcg,wcp] = margin(L{j});
    M(j,:) = [pm,20*log10(gm),wcp,wcg];

    figure('Name',names{j},'Color','w');
    margin(L{j});
    grid on;
    title(names{j});
end

%% 4. Create Simulink Model
if bdIsLoaded(mdl)
    close_system(mdl,0);
end

modelFile = fullfile(folder,[mdl '.slx']);
if isfile(modelFile)
    delete(modelFile);
end

new_system(mdl);

set_param(mdl,'StopTime',num2str(sim_cfg.T_end), ...
    'Solver','ode45','MaxStep','1e-4', ...
    'RelTol','1e-6','AbsTol','1e-8');

add = @(lib,name,pos) add_block(lib,[mdl '/' name], ...
    'Position',pos);

add_block([src '/EPS_Plant'],[mdl '/EPS_Plant'], ...
    'Position',[650 160 770 260]);

% Reference
add('simulink/Sources/Step','Ref',[30 130 70 160]);
set_param([mdl '/Ref'],'Time','0','Before','0', ...
    'After',num2str(sim_cfg.theta_ref_step,16));

% Measurement noise
add('simulink/Sources/Sine Wave','Noise',[30 280 80 310]);
set_param([mdl '/Noise'],'Amplitude','0', ...
    'Frequency',num2str(2*pi*100,16));

% Feedback
add('simulink/Math Operations/Sum','MeasuredTheta', ...
    [150 250 180 300]);
set_param([mdl '/MeasuredTheta'],'Inputs','++');

add('simulink/Math Operations/Sum','Error', ...
    [220 130 250 180]);
set_param([mdl '/Error'],'Inputs','+-');

% Controller
add('simulink/Continuous/Transfer Fcn','Controller', ...
    [320 130 450 180]);

% Voltage saturation
add('simulink/Discontinuities/Saturation','Sat', ...
    [520 135 570 175]);
set_param([mdl '/Sat'],'UpperLimit',num2str(Vmax), ...
    'LowerLimit',num2str(-Vmax));

% Load torque
add('simulink/Sources/Constant','Tload', ...
    [520 260 570 290]);
set_param([mdl '/Tload'],'Value','0');

% Output logging
namesOut = {'SaveTheta','SaveVoltage'};
vars = {'theta_sim','voltage_sim'};

for k = 1:2
    add('simulink/Sinks/To Workspace',namesOut{k}, ...
        [820 130+70*(k-1) 940 160+70*(k-1)]);

    set_param([mdl '/' namesOut{k}], ...
        'VariableName',vars{k}, ...
        'SaveFormat','Timeseries');
end

%% 5. Connect Blocks
lines = {
    'Ref/1','Error/1'
    'Error/1','Controller/1'
    'Controller/1','Sat/1'
    'Sat/1','EPS_Plant/1'
    'Tload/1','EPS_Plant/2'
    'EPS_Plant/1','MeasuredTheta/1'
    'Noise/1','MeasuredTheta/2'
    'MeasuredTheta/1','Error/2'
    'EPS_Plant/1','SaveTheta/1'
    'Sat/1','SaveVoltage/1'
};

for k = 1:size(lines,1)
    add_line(mdl,lines{k,1},lines{k,2}, ...
        'autorouting','on');
end

%% 6. Simulation
noiseAmp = [0 0.001];
R = struct();

for n = 1:2
    set_param([mdl '/Noise'],'Amplitude', ...
        num2str(noiseAmp(n),16));

    for j = 1:2
        [num,den] = tfdata(Cs{j},'v');

        set_param([mdl '/Controller'], ...
            'Numerator',mat2str(num,16), ...
            'Denominator',mat2str(den,16));

        out = sim(mdl);
        th = out.get('theta_sim');
        va = out.get('voltage_sim');

        R(n,j).t = th.Time;
        R(n,j).y = squeeze(th.Data);
        R(n,j).tv = va.Time;
        R(n,j).u = squeeze(va.Data);
    end
end

%% 7. Response Comparison
figure('Name','Derivative Filter Comparison','Color','w');

for n = 1:2
    subplot(2,2,2*n-1);

    plot(R(n,1).t,R(n,1).y,'b-', ...
         R(n,2).t,R(n,2).y,'r--','LineWidth',1.3);

    hold on;
    yline(sim_cfg.theta_ref_step,'k:');
    grid on;
    xlim([0 0.8]);

    title(sprintf('Steering Angle (Noise %.3f rad)',noiseAmp(n)));
    xlabel('Time [s]');
    ylabel('Angle [rad]');
    legend('Without Filter','With Filter','Reference');

    subplot(2,2,2*n);

    plot(R(n,1).tv,R(n,1).u,'b-', ...
         R(n,2).tv,R(n,2).u,'r--','LineWidth',1.2);

    hold on;
    yline(Vmax,'k:');
    yline(-Vmax,'k:');
    grid on;
    xlim([0.5 0.6]);

    title(sprintf('Applied Voltage (Noise %.3f rad)',noiseAmp(n)));
    xlabel('Time [s]');
    ylabel('Voltage [V]');
    legend('Without Filter','With Filter');
end

sgtitle('Derivative Filter Comparison');

%% 8. Results
S = zeros(2,2);

for n = 1:2
    for j = 1:2
        idx = R(n,j).tv >= 0.5 & R(n,j).tv <= 0.8;
        S(n,j) = std(R(n,j).u(idx));
    end
end

fprintf('\n=== Derivative Filter Verification ===\n');
fprintf('                     Without     With\n');
fprintf('PM [deg]             %7.2f  %7.2f\n',M(1,1),M(2,1));
fprintf('GM [dB]              %7.2f  %7.2f\n',M(1,2),M(2,2));
fprintf('Crossover [rad/s]    %7.2f  %7.2f\n',M(1,3),M(2,3));
fprintf('Voltage STD [V]      %7.5f  %7.5f\n',S(2,1),S(2,2));
fprintf('STD Reduction        %.2f %%\n', ...
    100*(1-S(2,2)/S(2,1)));

if M(2,1)>=50 && M(2,2)>=10
    fprintf('PM/GM Target         PASS\n');
else
    fprintf('PM/GM Target         FAIL\n');
end

%% 9. Save Model
[num,den] = tfdata(Cf,'v');

set_param([mdl '/Controller'], ...
    'Numerator',mat2str(num,16), ...
    'Denominator',mat2str(den,16));

set_param([mdl '/Noise'],'Amplitude','0.001');

save_system(mdl,modelFile);
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    open_system(mdl);
end
