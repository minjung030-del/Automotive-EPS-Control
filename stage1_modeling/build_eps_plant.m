% build_eps_plant.m
% 파트 1: 제어기 제외한 기본 EPS 플랜트 Simulink 모델(eps_plant.slx) 생성 및 검증
%
% MATLAB 버전이 달라도 .slx 호환 문제가 없도록 스크립트로 모델 자동 생성
% 파트 3에서는 생성된 eps_plant.slx 내부의 EPS_Plant 서브시스템을 복사해 폐루프 구성
%   - 입력 포트: 1번 Va(전압), 2번 T_load(노면 외란 토크)
%   - 출력 포트: 1번 theta_out(조향각), 2번 omega_out(각속도), 3번 i_a(전기자 전류)

%% 0. 초기화 및 공통 파라미터 로드
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    close all; clc;
end
stageDir = fileparts(mfilename('fullpath'));
rootDir  = fileparts(stageDir);
addpath(rootDir);
params_eps;

fig_dir = fullfile(rootDir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

modelName = 'eps_plant';
modelFile = fullfile(stageDir, [modelName '.slx']);

% 기존에 동일 이름 모델이 열려 있거나 파일이 있으면 닫고 새로 생성
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist(modelFile, 'file')
    delete(modelFile);
end

fprintf('--- [build_eps_plant] 기본 EPS 플랜트 모델 생성 시작 ---\n');

%% 1. Simulink 모델 생성 및 Solver 설정
new_system(modelName);
open_system(modelName);

% 전기 극점(-214 rad/s)이 빨라 MaxStep을 1e-4로 제한해 적분 정밀도 확보
set_param(modelName, ...
    'SolverType', 'Variable-step', ...
    'Solver',     'ode45', ...
    'StartTime',  '0.0', ...
    'StopTime',   num2str(sim_cfg.T_end), ...
    'MaxStep',    '1e-4', ...
    'RelTol',     '1e-6', ...
    'AbsTol',     '1e-8');

%% 2. EPS_Plant 서브시스템 구성 (전기부 + 감속기 + 외란 합산 + 기계부)
subPath = [modelName '/EPS_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, ...
    'Position', [260, 120, 440, 260]);

% 기본 생성되는 In1->Out1 제거 후 물리 구조 배치
Simulink.SubSystem.deleteContents(subPath);

% 입력 포트 (전압, 노면 외란 토크)
add_block('simulink/Sources/In1', [subPath '/Va'], ...
    'Position', [40, 93, 70, 107], 'Port', '1');
add_block('simulink/Sources/In1', [subPath '/T_load'], ...
    'Position', [40, 233, 70, 247], 'Port', '2');

% 전기부: (Va - Ke*N*omega) -> 1/(La*s + Ra) -> i_a
add_block('simulink/Math Operations/Sum', [subPath '/Sum_Voltage'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', ...
    'Position', [130, 90, 160, 130]);

add_block('simulink/Continuous/Transfer Fcn', [subPath '/Electrical_Dynamics'], ...
    'Numerator', '[1]', 'Denominator', '[La Ra]', ...
    'Position', [210, 92, 310, 128]);

% 모터 토크 및 웜기어 감속기: T_assist = N * Kt * i_a
add_block('simulink/Math Operations/Gain', [subPath '/Gain_NKt'], ...
    'Gain', 'N * Kt', ...
    'Position', [365, 92, 435, 128]);

% 기계부: Jeq*d(omega)/dt = T_assist - T_load - Beq*omega - Keq*theta
% 미분기 없이 각속도(omega)와 각도(theta)를 얻기 위해 적분기 2개로 구성
add_block('simulink/Math Operations/Sum', [subPath '/Sum_Torque'], ...
    'IconShape', 'rectangular', 'Inputs', '+---', ...
    'Position', [490, 95, 520, 195]);

add_block('simulink/Math Operations/Gain', [subPath '/Gain_invJeq'], ...
    'Gain', '1 / Jeq', ...
    'Position', [565, 127, 635, 163]);

add_block('simulink/Continuous/Integrator', [subPath '/Int_Omega'], ...
    'InitialCondition', '0', ...
    'Position', [680, 130, 710, 160]);

add_block('simulink/Continuous/Integrator', [subPath '/Int_Theta'], ...
    'InitialCondition', '0', ...
    'Position', [775, 130, 805, 160]);

% 내부 물리 피드백 (역기전력, 등가 점성마찰, 선형화 복원강성)
add_block('simulink/Math Operations/Gain', [subPath '/Gain_BackEMF'], ...
    'Gain', 'Ke * N', 'Orientation', 'left', ...
    'Position', [365, 290, 435, 324]);

add_block('simulink/Math Operations/Gain', [subPath '/Gain_Beq'], ...
    'Gain', 'Beq', 'Orientation', 'left', ...
    'Position', [565, 225, 635, 255]);

add_block('simulink/Math Operations/Gain', [subPath '/Gain_Keq'], ...
    'Gain', 'Keq', 'Orientation', 'left', ...
    'Position', [565, 345, 635, 375]);

% 출력 포트 (조향각, 각속도, 전기자 전류)
add_block('simulink/Sinks/Out1', [subPath '/theta_out'], ...
    'Position', [885, 138, 915, 152], 'Port', '1');
add_block('simulink/Sinks/Out1', [subPath '/omega_out'], ...
    'Position', [885, 198, 915, 212], 'Port', '2');
add_block('simulink/Sinks/Out1', [subPath '/i_a'], ...
    'Position', [885, 53, 915, 67], 'Port', '3');

% 서브시스템 내부 신호선 연결
add_line(subPath, 'Va/1',                  'Sum_Voltage/1',         'autorouting', 'on');
add_line(subPath, 'Gain_BackEMF/1',        'Sum_Voltage/2',         'autorouting', 'on');
add_line(subPath, 'Sum_Voltage/1',         'Electrical_Dynamics/1', 'autorouting', 'on');
add_line(subPath, 'Electrical_Dynamics/1', 'Gain_NKt/1',            'autorouting', 'on');
add_line(subPath, 'Electrical_Dynamics/1', 'i_a/1',                 'autorouting', 'on');

add_line(subPath, 'Gain_NKt/1',            'Sum_Torque/1',          'autorouting', 'on');
add_line(subPath, 'T_load/1',              'Sum_Torque/2',          'autorouting', 'on');
add_line(subPath, 'Gain_Beq/1',            'Sum_Torque/3',          'autorouting', 'on');
add_line(subPath, 'Gain_Keq/1',            'Sum_Torque/4',          'autorouting', 'on');

add_line(subPath, 'Sum_Torque/1',          'Gain_invJeq/1',         'autorouting', 'on');
add_line(subPath, 'Gain_invJeq/1',         'Int_Omega/1',           'autorouting', 'on');
add_line(subPath, 'Int_Omega/1',           'Int_Theta/1',           'autorouting', 'on');
add_line(subPath, 'Int_Theta/1',           'theta_out/1',           'autorouting', 'on');

add_line(subPath, 'Int_Omega/1',           'omega_out/1',           'autorouting', 'on');
add_line(subPath, 'Int_Omega/1',           'Gain_Beq/1',            'autorouting', 'on');
add_line(subPath, 'Int_Omega/1',           'Gain_BackEMF/1',        'autorouting', 'on');
add_line(subPath, 'Int_Theta/1',           'Gain_Keq/1',            'autorouting', 'on');

%% 3. 최상위 개루프 검증용 입력 및 출력 로깅 연결
Va_step_amp     = 1.0;
Tload_step_amp  = 0.0;
Tload_step_time = sim_cfg.t_dist;

add_block('simulink/Sources/Step', [modelName '/Step_Va'], ...
    'Time', '0', 'Before', '0', 'After', 'Va_step_amp', ...
    'Position', [100, 140, 140, 170]);

add_block('simulink/Sources/Step', [modelName '/Step_Tload'], ...
    'Time', 'Tload_step_time', 'Before', '0', 'After', 'Tload_step_amp', ...
    'Position', [100, 210, 140, 240]);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_theta'], ...
    'VariableName', 'sim_theta', 'SaveFormat', 'Array', ...
    'Position', [540, 130, 620, 155]);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_omega'], ...
    'VariableName', 'sim_omega', 'SaveFormat', 'Array', ...
    'Position', [540, 178, 620, 203]);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_ia'], ...
    'VariableName', 'sim_ia', 'SaveFormat', 'Array', ...
    'Position', [540, 226, 620, 251]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_theta'], ...
    'Position', [555, 70, 595, 105]);

add_line(modelName, 'Step_Va/1',    'EPS_Plant/1',   'autorouting', 'on');
add_line(modelName, 'Step_Tload/1', 'EPS_Plant/2',   'autorouting', 'on');
add_line(modelName, 'EPS_Plant/1',  'Log_theta/1',   'autorouting', 'on');
add_line(modelName, 'EPS_Plant/1',  'Scope_theta/1', 'autorouting', 'on');
add_line(modelName, 'EPS_Plant/2',  'Log_omega/1',   'autorouting', 'on');
add_line(modelName, 'EPS_Plant/3',  'Log_ia/1',      'autorouting', 'on');

save_system(modelName, modelFile);
fprintf('   %s 생성 및 저장 완료\n', modelFile);

%% 4. Simulink 플랜트와 MATLAB 전달함수(Gp, Gd) 응답 일치 검증
% ode45 가변 스텝 출력 시간(t_sim)은 간격이 일정하지 않아 step() 비교용 균일 시간축 생성
t_eval = (0 : 1e-3 : sim_cfg.T_end)';

% 테스트 1: Va = 1V, T_load = 0 -> Gp(s) 계단 응답과 비교
assignin('base', 'Va_step_amp', 1.0);
assignin('base', 'Tload_step_amp', 0.0);
assignin('base', 'Tload_step_time', 0.0);
simOut_Gp = sim(modelName, 'ReturnWorkspaceOutputs', 'on');
t_sim1 = simOut_Gp.tout(:);
y_sim1 = squeeze(simOut_Gp.get('sim_theta')); y_sim1 = y_sim1(:);
[t_u1, idx1] = unique(t_sim1, 'last');
y_sim1_eval  = interp1(t_u1, y_sim1(idx1), t_eval, 'linear', 'extrap');
y_tf1_eval   = step(Gp, t_eval);
err_Gp       = max(abs(y_sim1_eval - y_tf1_eval));

% 테스트 2: Va = 0V, T_load = 2.0 N*m -> Gd(s) 계단 응답과 비교
assignin('base', 'Va_step_amp', 0.0);
assignin('base', 'Tload_step_amp', sim_cfg.Tload_step);
assignin('base', 'Tload_step_time', 0.0);
simOut_Gd = sim(modelName, 'ReturnWorkspaceOutputs', 'on');
t_sim2 = simOut_Gd.tout(:);
y_sim2 = squeeze(simOut_Gd.get('sim_theta')); y_sim2 = y_sim2(:);
[t_u2, idx2] = unique(t_sim2, 'last');
y_sim2_eval  = interp1(t_u2, y_sim2(idx2), t_eval, 'linear', 'extrap');
y_tf2_eval   = sim_cfg.Tload_step * step(Gd, t_eval);
err_Gd       = max(abs(y_sim2_eval - y_tf2_eval));

% 검증 후 기본 입력값 원복
assignin('base', 'Va_step_amp', 1.0);
assignin('base', 'Tload_step_amp', 0.0);
assignin('base', 'Tload_step_time', sim_cfg.t_dist);

fprintf('\n[전달함수 vs Simulink 플랜트 일치 검증]\n');
fprintf('   Gp(s) 경로 최대 오차: %.3e rad\n', err_Gp);
fprintf('   Gd(s) 경로 최대 오차: %.3e rad\n', err_Gd);
if err_Gp < 1e-4 && err_Gd < 1e-4
    fprintf('   => 오차 1e-4 미만으로 정상 일치 확인됨\n');
else
    fprintf('   => 오차가 크므로 블록 연결 및 파라미터 재확인 필요\n');
end

%% 5. 검증 그래프 저장
f5 = figure('Name', 'Fig1-5 Simulink vs TF Verification', 'Position', [180, 130, 960, 400]);

subplot(1, 2, 1);
plot(t_eval, y_tf1_eval, 'b-', 'LineWidth', 2.2); hold on;
plot(t_eval, y_sim1_eval, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('시간 t [s]');
ylabel('조향 출력각 \theta_{out} [rad]');
title(sprintf('(a) G_p(s) vs Simulink 비교 (최대오차 %.2e rad)', err_Gp));
legend('전달함수 G_p(s)', 'Simulink 플랜트', 'Location', 'southeast');

subplot(1, 2, 2);
plot(t_eval, y_tf2_eval, 'b-', 'LineWidth', 2.2); hold on;
plot(t_eval, y_sim2_eval, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('시간 t [s]');
ylabel('조향 출력각 \theta_{out} [rad]');
title(sprintf('(b) G_d(s) vs Simulink 비교 (최대오차 %.2e rad)', err_Gd));
legend('전달함수 G_d(s)', 'Simulink 플랜트', 'Location', 'northeast');

saveas(f5, fullfile(fig_dir, 'Fig1_5_simulink_vs_tf.png'));
fprintf('   검증 그래프 저장 완료 (figures/Fig1_5_simulink_vs_tf.png)\n\n');
