% step1_modeling.m
% 파트 1: EPS 선형화 모델 검증, 개루프 극점 분석 및 미보상 폐루프 응답 확인
% 단독 실행 및 run_all.m 일괄 실행 모두 지원

%% 0. 초기화 및 공통 파라미터 로드
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    close all; clc;
end
stageDir = fileparts(mfilename('fullpath'));
rootDir  = fileparts(stageDir);
addpath(rootDir);
params_eps;

% 결과 그래프 저장용 폴더 생성
fig_dir = fullfile(rootDir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

fprintf('--- [Step 1] EPS 모델링 및 개루프 동특성 분석 ---\n');

%% 1. 등가 파라미터 및 전달함수 확인
fprintf('\n1) 출력축 기준 등가 파라미터\n');
fprintf('   Jeq = %.6f kg*m^2, Beq = %.6f N*m*s/rad, Keq = %.4f N*m/rad\n', Jeq, Beq, Keq);
fprintf('   12V 최대 구속 보조토크 = %.2f N*m (최대 전류 %.1f A)\n', N*Kt*(Vmax/Ra), Vmax/Ra);

fprintf('\n2) 전압 입력 전달함수 Gp(s)\n');
disp(Gp);
fprintf('   정규화 분모 계수: [1, %.4f, %.4f, %.4f]\n', ...
    den_Gp(2)/den_Gp(1), den_Gp(3)/den_Gp(1), den_Gp(4)/den_Gp(1));
fprintf('   개루프 DC gain Gp(0) = %.4f rad/V (%.2f deg/V)\n', dcgain(Gp), rad2deg(dcgain(Gp)));

fprintf('\n3) 노면 외란 전달함수 Gd(s)\n');
disp(Gd);

%% 2. 개루프 극점 및 안정성 분석 (3차 원모델 vs 2차 근사)
% 실수부가 큰(느린 지배 극점) 순서대로 정렬
poles_3rd = sort(pole(Gp), 'descend');
poles_2nd = sort(pole(Gp_2nd), 'descend');

fprintf('\n4) 개루프 극점 분석 (모든 극점이 LHP에 위치 -> 개루프 안정)\n');
fprintf('   3차 원모델: %.4f, %.4f, %.4f [rad/s]\n', ...
    real(poles_3rd(1)), real(poles_3rd(2)), real(poles_3rd(3)));
fprintf('   2차 근사  : %.4f, %.4f [rad/s]\n', ...
    real(poles_2nd(1)), real(poles_2nd(2)));

%% 3. 미보상 단위 피드백(C=1) 성능 확인
% 제어기 적용 전 기준 성능을 확인해 제어기 필요성 파악
T_uncomp = feedback(Gp, 1);
info_ol  = stepinfo(Gp);
info_cl0 = stepinfo(T_uncomp);
ess_uncomp_pct = abs(1 - dcgain(T_uncomp)) * 100;

% 개루프 주파수 여유 계산
[GM_ol, PM_ol, Wcg_ol, Wcp_ol] = margin(Gp);
GM_ol_dB = 20 * log10(GM_ol);

fprintf('\n5) 개루프 및 미보상 폐루프(C=1) 성능\n');
fprintf('   개루프 1V Step : Tr = %.4f s, Ts = %.4f s, OS = %.2f%%\n', ...
    info_ol.RiseTime, info_ol.SettlingTime, info_ol.Overshoot);
if isinf(PM_ol)
    fprintf('   개루프 여유    : GM = %.2f dB (@ %.1f rad/s), PM = Inf (전 주파수 이득 < 0 dB)\n', ...
        GM_ol_dB, Wcg_ol);
else
    fprintf('   개루프 여유    : GM = %.2f dB (@ %.1f rad/s), PM = %.2f deg (@ %.1f rad/s)\n', ...
        GM_ol_dB, Wcg_ol, PM_ol, Wcp_ol);
end
fprintf('   미보상 폐루프  : Tr = %.4f s, Ts = %.4f s, OS = %.2f%%, ess = %.2f%%\n', ...
    info_cl0.RiseTime, info_cl0.SettlingTime, info_cl0.Overshoot, ess_uncomp_pct);

%% 4. 그래프 생성 및 저장

% (1) 비선형 마찰, 타이어 복원 토크와 원점 선형화 곡선 비교
f1 = figure('Name', 'Fig1-1 Linearization', 'Position', [80, 120, 960, 400]);

subplot(1, 2, 1);
w_vec = linspace(-1.0, 1.0, 400);
plot(w_vec, Tc * tanh(w_vec / w0), 'b-', 'LineWidth', 1.8); hold on;
plot(w_vec, Bnl * w_vec, 'r--', 'LineWidth', 1.6);
xline(0, ':k'); yline(0, ':k');
grid on;
xlabel('조향 각속도 \omega_{out} [rad/s]');
ylabel('마찰 토크 T_{fric} [N\cdotm]');
title('(a) 비선형 마찰 토크 및 원점 선형화');
legend('비선형 T_c tanh(\omega/\omega_0)', '선형화 B_{nl}\omega', 'Location', 'northwest');
ylim([-0.10, 0.10]);

subplot(1, 2, 2);
th_vec = linspace(-0.8, 0.8, 400);
plot(th_vec, Tsat_max * tanh(th_vec / theta0), 'b-', 'LineWidth', 1.8); hold on;
plot(th_vec, Keq * th_vec, 'r--', 'LineWidth', 1.6);
% 정상 주행 시 선형화 근사가 잘 맞는 구간(±0.25 rad) 음영 표시
patch([-0.25 0.25 0.25 -0.25], [-5 -5 5 5], [0.85 0.93 1.0], ...
      'FaceAlpha', 0.35, 'EdgeColor', 'none');
uistack(findobj(gca, 'Type', 'line'), 'top');
xline(0, ':k'); yline(0, ':k');
grid on;
xlabel('조향 각도 \theta_{out} [rad]');
ylabel('복원 토크 T_{sat} [N\cdotm]');
title('(b) 비선형 타이어 복원 토크 및 원점 선형화');
legend('비선형 T_{sat,max} tanh(\theta/\theta_0)', '선형화 K_{eq}\theta', ...
       '주요 선형 구간(\pm0.25 rad)', 'Location', 'northwest');
ylim([-5.0, 5.0]);

saveas(f1, fullfile(fig_dir, 'Fig1_1_linearization.png'));

% (2) 개루프 극점 분포 (전체 영역 및 지배 극점 확대)
f2 = figure('Name', 'Fig1-2 Pole-Zero Map', 'Position', [120, 140, 820, 420]);

subplot(1, 2, 1);
plot(real(poles_3rd), imag(poles_3rd), 'bx', 'MarkerSize', 11, 'LineWidth', 2); hold on;
plot(real(poles_2nd), imag(poles_2nd), 'ro', 'MarkerSize', 9, 'LineWidth', 1.6);
xline(0, '--k', 'LineWidth', 1.0); yline(0, ':k');
grid on;
xlabel('Real Axis [s^{-1}]');
ylabel('Imag Axis [s^{-1}]');
title('(a) 전체 개루프 극점 분포');
legend('3차 원모델 G_p(s)', '2차 근사 G_{p,2nd}(s)', 'Location', 'northwest');
xlim([-240, 20]); ylim([-20, 20]);

subplot(1, 2, 2);
plot(real(poles_3rd), imag(poles_3rd), 'bx', 'MarkerSize', 11, 'LineWidth', 2); hold on;
plot(real(poles_2nd), imag(poles_2nd), 'ro', 'MarkerSize', 9, 'LineWidth', 1.6);
xline(0, '--k', 'LineWidth', 1.0); yline(0, ':k');
grid on;
xlabel('Real Axis [s^{-1}]');
ylabel('Imag Axis [s^{-1}]');
title('(b) 지배 극점 영역 확대');
legend('3차 원모델', '2차 근사', 'Location', 'northwest');
xlim([-45, 5]); ylim([-10, 10]);

saveas(f2, fullfile(fig_dir, 'Fig1_2_openloop_poles.png'));

% (3) 개루프 1V 계단 응답 및 Bode 선도 비교
f3 = figure('Name', 'Fig1-3 Open-Loop Response & Bode', 'Position', [160, 120, 960, 420]);

subplot(1, 2, 1);
t_ol = linspace(0, 3.0, 1000);
plot(t_ol, step(Gp, t_ol), 'b-', 'LineWidth', 1.8); hold on;
plot(t_ol, step(Gp_2nd, t_ol), 'r--', 'LineWidth', 1.5);
yline(dcgain(Gp), ':k', sprintf('정상상태값 = %.4f rad', dcgain(Gp)));
grid on;
xlabel('시간 t [s]');
ylabel('조향 출력각 \theta_{out} [rad]');
title('(a) 개루프 1V 계단 응답 비교');
legend('3차 원모델 G_p(s)', '2차 근사 G_{p,2nd}(s)', 'Location', 'southeast');

subplot(1, 2, 2);
w_bode = logspace(-1, 4, 1000);
[mag3, phase3] = bode(Gp, w_bode);
[mag2, phase2] = bode(Gp_2nd, w_bode);
mag3_dB = 20*log10(squeeze(mag3));
mag2_dB = 20*log10(squeeze(mag2));
phase3  = squeeze(phase3);
phase2  = squeeze(phase2);

yyaxis left;
semilogx(w_bode, mag3_dB, 'b-', 'LineWidth', 1.7); hold on;
semilogx(w_bode, mag2_dB, 'b--', 'LineWidth', 1.2);
ylabel('Magnitude [dB]');
yyaxis right;
semilogx(w_bode, phase3, 'r-', 'LineWidth', 1.5); hold on;
semilogx(w_bode, phase2, 'r--', 'LineWidth', 1.1);
ylabel('Phase [deg]');
grid on;
xlabel('주파수 \omega [rad/s]');
title('(b) 개루프 Bode 선도 비교');
legend('Mag (3차)', 'Mag (2차)', 'Phase (3차)', 'Phase (2차)', 'Location', 'southwest');

saveas(f3, fullfile(fig_dir, 'Fig1_3_openloop_step_bode.png'));

% (4) 미보상 폐루프 계단 응답 및 노면 부하 외란 응답
f4 = figure('Name', 'Fig1-4 Uncompensated Baseline', 'Position', [200, 140, 960, 400]);
t_cl = linspace(0, sim_cfg.T_end, 1500);

subplot(1, 2, 1);
y_uncomp = sim_cfg.theta_ref_step * step(T_uncomp, t_cl);
plot(t_cl, sim_cfg.theta_ref_step * ones(size(t_cl)), 'k--', 'LineWidth', 1.4); hold on;
plot(t_cl, y_uncomp, 'b-', 'LineWidth', 1.8);
grid on;
xlabel('시간 t [s]');
ylabel('조향 출력각 \theta_{out} [rad]');
title(sprintf('(a) 미보상 폐루프 계단 응답 (목표 %.2f rad, e_{ss}=%.1f%%)', ...
    sim_cfg.theta_ref_step, ess_uncomp_pct));
legend('목표 조향각 \theta_{ref}', '미보상 응답 (C=1)', 'Location', 'east');
ylim([0, sim_cfg.theta_ref_step * 1.25]);

subplot(1, 2, 2);
% 미보상 단위 피드백에서 외란 전달함수: Gd / (1 + Gp)
T_dist_uncomp = minreal(Gd / (1 + Gp));
y_dist = sim_cfg.Tload_step * step(T_dist_uncomp, t_cl);
plot(t_cl, y_dist, 'm-', 'LineWidth', 1.8);
yline(0, ':k');
grid on;
xlabel('시간 t [s]');
ylabel('조향각 이탈량 \Delta\theta_{out} [rad]');
title(sprintf('(b) 미보상 폐루프 외란 응답 (T_{load}=%.1f N\\cdotm)', sim_cfg.Tload_step));
legend('미보상 외란 편차', 'Location', 'southeast');

saveas(f4, fullfile(fig_dir, 'Fig1_4_uncompensated_baseline.png'));

fprintf('\nStep 1 완료 (figures 폴더에 그래프 4종 저장됨)\n\n');
