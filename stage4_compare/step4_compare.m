% step4_compare.m
% 2026 제어공학응용 Term Project (23조)
% 파트 2(근궤적 기반 PID+Lag)와 파트 3(보드선도 기반 PI+Lead)의 동일 조건 종합 비교
% 미보상(C=1) 대비 두 제어기의 추종성능, 주파수 여유, 외란 억제, 제어 전압을 정량 비교

%% 0. 초기화 및 공통 파라미터 로드
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    close all; clc;
end
stageDir = fileparts(mfilename('fullpath'));
if isempty(stageDir), stageDir = pwd; end
rootDir = fileparts(stageDir);
addpath(rootDir);
params_eps;

fig_dir = fullfile(rootDir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

fprintf('--- [Step 4] 근궤적(PID+Lag) vs 보드선도(PI+Lead) 종합 비교 ---\n');

%% 1. 파트 2(Crl) 및 파트 3(Cbode) 최종 제어기 불러오기
s = tf('s');

% 파트 2 제어기 (stage2_root_locus/controller.mat의 Crl 로드)
matRL = fullfile(rootDir, 'stage2_root_locus', 'controller.mat');
if exist(matRL, 'file')
    tmpRL = load(matRL, 'Crl');
    Crl = tmpRL.Crl;
else
    error('stage2_root_locus/controller.mat 파일이 없습니다. step2_root_locus를 먼저 실행하세요.');
end

% 파트 3 제어기 (stage3_bode_simulink/controller_bode.mat 로드, 없으면 6차 최종 파라미터로 생성)
matBode = fullfile(rootDir, 'stage3_bode_simulink', 'controller_bode.mat');
if exist(matBode, 'file')
    tmpB = load(matBode, 'Cbode');
    Cbode = tmpB.Cbode;
else
    wc = 26; wi = 2; wz = 26/sqrt(3); wp = 26*sqrt(3);
    C0 = (1 + wi/s) * (1 + s/wz) / (1 + s/wp);
    K_bode = 1 / abs(evalfr(C0 * Gp, 1j*wc));
    Cbode = minreal(K_bode * C0);
end

C_list = {tf(1), Crl, Cbode};
C_names = {'Uncompensated (C=1)', 'Root Locus (PID+Lag)', 'Bode (PI+Lead)'};

%% 2. 동일 선형 기준 조건에서 전 항목 성능 계산
t_vec = (0 : 0.0005 : sim_cfg.T_end)';
r_step = sim_cfg.theta_ref_step;     % 0.20 rad
r_ramp = sim_cfg.ramp_slope * t_vec; % 0.50 rad/s

nC = numel(C_list);
Y_step = zeros(numel(t_vec), nC);
E_ramp = zeros(numel(t_vec), nC);
Y_dist = zeros(numel(t_vec), nC);
U_step = zeros(numel(t_vec), nC);

metrics = table('Size', [nC, 12], ...
    'VariableTypes', {'string','double','double','double','double','double','double','double','double','double','double','double'}, ...
    'VariableNames', {'Controller','Tr_s','Ts_s','OS_pct','StepSS_pct','Kv','RampErr_pct_ref','PM_deg','GM_dB','DistMaxDev_rad','DistRec2pct_s','MaxVolt_V'});

for i = 1:nC
    Ci = C_list{i};
    Li = minreal(Ci * Gp, 1e-6);
    Ti = feedback(Li, 1);                  % 지령 추종 폐루프 전달함수
    Si = feedback(1, Li);                  % 민감도 함수 (오차 전달함수)
    Td = minreal(Gd * Si, 1e-6);           % 외란 토크 -> 출력각 전달함수
    Gu = minreal(feedback(Ci, Gp), 1e-6);  % 지령 -> 제어 전압 전달함수

    % (1) Step 응답 (0.20 rad)
    y_s = r_step * step(Ti, t_vec);
    Y_step(:, i) = y_s;
    info_s = stepinfo(y_s, t_vec, r_step, 'SettlingTimeThreshold', 0.02);
    ess_step = abs(r_step - y_s(end)) / r_step * 100;

    % (2) Ramp 응답 (0.50 rad/s) 및 속도 오차 상수 Kv
    y_r = lsim(Ti, r_ramp, t_vec);
    E_ramp(:, i) = r_ramp - y_r;
    if i == 1
        Kv_i = 0;
        ramp_err_pct = Inf;
    else
        Kv_i = dcgain(minreal(s * Li, 1e-6));
        % 기준각 0.20 rad 대비 이론 정상 Ramp 오차율 (파트 2 기준과 통일)
        ramp_err_pct = (sim_cfg.ramp_slope / Kv_i) / r_step * 100;
    end

    % (3) 주파수 안정성 여유 (PM, GM)
    [gm_i, pm_i] = margin(Li);
    gm_dB = 20 * log10(gm_i);

    % (4) 노면 부하 외란 응답 (t = 1.5 s에 2.0 N*m 인가)
    u_dist = zeros(size(t_vec));
    u_dist(t_vec >= sim_cfg.t_dist) = sim_cfg.Tload_step;
    y_d = lsim(Td, u_dist, t_vec);
    Y_dist(:, i) = y_d;

    idx_d = t_vec >= sim_cfg.t_dist;
    td_sub = t_vec(idx_d) - sim_cfg.t_dist;
    dev_sub = abs(y_d(idx_d));
    max_dev = max(dev_sub);
    tol_2pct = 0.02 * r_step; % 0.004 rad
    last_out = find(dev_sub > tol_2pct, 1, 'last');
    if isempty(last_out)
        t_rec = 0;
    elseif last_out == numel(td_sub)
        t_rec = NaN; % 시뮬레이션 종료 시점(3s)까지 미복귀
    else
        t_rec = td_sub(last_out + 1);
    end

    % (5) Step 0.20 rad 기준 최대 요구 제어 전압 (선형, 포화 전)
    u_s = r_step * step(Gu, t_vec);
    U_step(:, i) = u_s;
    max_v = max(abs(u_s));

    metrics.Controller(i)      = C_names{i};
    metrics.Tr_s(i)            = info_s.RiseTime;
    metrics.Ts_s(i)            = info_s.SettlingTime;
    metrics.OS_pct(i)          = info_s.Overshoot;
    metrics.StepSS_pct(i)      = ess_step;
    metrics.Kv(i)              = Kv_i;
    metrics.RampErr_pct_ref(i) = ramp_err_pct;
    metrics.PM_deg(i)          = pm_i;
    metrics.GM_dB(i)           = gm_dB;
    metrics.DistMaxDev_rad(i)  = max_dev;
    metrics.DistRec2pct_s(i)   = t_rec;
    metrics.MaxVolt_V(i)       = max_v;
end

disp(metrics);
writetable(metrics, fullfile(stageDir, 'comparison_final.csv'));

%% 3. 종합 비교 그래프 생성 및 저장 (2x2 레이아웃)
f_cmp = figure('Name', 'Fig4-1 Final Controller Comparison', ...
    'Color', 'w', 'Position', [80, 80, 1080, 720]);

% (a) Step 추종 비교
subplot(2, 2, 1);
plot(t_vec, r_step*ones(size(t_vec)), 'k--', 'LineWidth', 1.3); hold on;
plot(t_vec, Y_step(:,1), 'Color', [0.5 0.5 0.5], 'LineWidth', 1.4);
plot(t_vec, Y_step(:,2), 'b-',  'LineWidth', 1.8);
plot(t_vec, Y_step(:,3), 'r-.', 'LineWidth', 1.8);
grid on; xlim([0 1.0]); ylim([0 0.24]);
xlabel('시간 t [s]'); ylabel('조향 출력각 \theta_{out} [rad]');
title('(a) Step 추종 응답 비교 (0.20 rad)');
legend('Reference', 'Uncompensated', 'Root Locus (PID+Lag)', 'Bode (PI+Lead)', ...
    'Location', 'southeast');

% (b) Ramp 추종 오차 비교 (두 제어기 비교)
subplot(2, 2, 2);
plot(t_vec, E_ramp(:,2), 'b-',  'LineWidth', 1.8); hold on;
plot(t_vec, E_ramp(:,3), 'r-.', 'LineWidth', 1.8);
yline(0.004, 'k:', '±2% 기준 (0.004 rad)');
grid on; xlim([0 3.0]);
xlabel('시간 t [s]'); ylabel('Ramp 추종 오차 e(t) [rad]');
title('(b) Ramp 추종 오차 비교 (기울기 0.50 rad/s)');
legend('Root Locus (PID+Lag)', 'Bode (PI+Lead)', 'Location', 'northeast');

% (c) 노면 부하 외란 응답 비교 (t=1.5s, 2.0 N*m)
subplot(2, 2, 3);
plot(t_vec, Y_dist(:,1), 'Color', [0.5 0.5 0.5], 'LineWidth', 1.4); hold on;
plot(t_vec, Y_dist(:,2), 'b-',  'LineWidth', 1.8);
plot(t_vec, Y_dist(:,3), 'r-.', 'LineWidth', 1.8);
xline(sim_cfg.t_dist, 'k--');
yline(-0.004, 'k:'); yline(0.004, 'k:');
grid on; xlim([1.3 3.0]);
xlabel('시간 t [s]'); ylabel('조향각 이탈량 \Delta\theta_{out} [rad]');
title('(c) 노면 외란 억제 응답 비교 (T_{load}=2.0 N\cdotm)');
legend('Uncompensated', 'Root Locus (PID+Lag)', 'Bode (PI+Lead)', ...
    'Location', 'southeast');

% (d) 제어기 요구 전압 비교 (포화 전 선형 기준, ±12 V 제한선 표시)
subplot(2, 2, 4);
plot(t_vec, U_step(:,2), 'b-',  'LineWidth', 1.8); hold on;
plot(t_vec, U_step(:,3), 'r-.', 'LineWidth', 1.8);
yline(Vmax, 'k--', '+12 V 배터리 제한');
yline(-Vmax, 'k--');
grid on; xlim([0 0.5]); ylim([-5 30]);
xlabel('시간 t [s]'); ylabel('제어기 요구 전압 V_a [V]');
title('(d) 초기 요구 제어 전압 비교 (0.20 rad Step, 포화 전)');
legend('Root Locus (PID+Lag)', 'Bode (PI+Lead)', 'Location', 'northeast');

sgtitle('EPS 제어기 종합 비교: 미보상 vs 근궤적(PID+Lag) vs 보드선도(PI+Lead)');
saveas(f_cmp, fullfile(fig_dir, 'Fig4_1_final_comparison.png'));

fprintf('\nStep 4 종합 비교 완료 (comparison_final.csv 및 figures/Fig4_1_final_comparison.png 저장)\n\n');
