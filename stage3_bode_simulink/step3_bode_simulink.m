%% Bode Plot 기반 PI + Lead 제어기 설계
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clear; clc; close all;
end

%% 1. EPS Plant 및 공통 파라미터 불러오기
addpath(fileparts(fileparts(mfilename('fullpath'))));
params_eps;

%% 2. 제어기 설계 파라미터

% [설계 변경 기록]
% 1차: wc=20, wi=2, wz=10, wp=40
% 2차: wc=30, wi=2, wz=10, wp=40
% 3차: wc=30, wi=2, wz=15, wp=60
% 4차: wc=25, wi=2, wz=12.5, wp=50
% 5차: wc=26, wi=2, wz=13, wp=52
% 6차: wc=26, wi=2, wz=26/sqrt(3), wp=26*sqrt(3)

% [최종 설계 - 6차]
wc = 26;             % 목표 이득 교차 주파수 [rad/s]
wi = 2;              % PI 영점 주파수 [rad/s]
wz = 26/sqrt(3);     % Lead 영점 주파수 [rad/s]
wp = 26*sqrt(3);     % Lead 극점 주파수 [rad/s]

%% 3. 보상 전 EPS Plant 주파수 응답 분석

% 목표 교차 주파수에서 Plant 응답
[mag, phase] = bode(Gp, wc);

mag = squeeze(mag);
phase = squeeze(phase);

% 목표 교차 주파수에서 필요한 제어기 크기
K_required = 1 / mag;

fprintf('\n--- EPS Plant 주파수 응답 ---\n');
fprintf('Target Crossover Frequency = %.2f rad/s\n', wc);
fprintf('Plant Magnitude = %.6f\n', mag);
fprintf('Plant Phase = %.2f deg\n', phase);
fprintf('Required Controller Magnitude = %.4f\n', K_required);

% 보상 전 Bode Plot
figure;
margin(Gp);
grid on;
title('Uncompensated EPS Plant');

%% 4. PI + Lead 보상기 설계

s = tf('s');

% PI 및 Lead 보상기
C_PI   = 1 + wi/s;
C_Lead = (1 + s/wz) / (1 + s/wp);

% 이득을 제외한 제어기
C0 = C_PI * C_Lead;

% 목표 교차 주파수에서 이득 K 결정
mag_L0 = abs(evalfr(C0*Gp, 1j*wc));
K = 1 / mag_L0;

% 최종 제어기 및 개루프 전달함수
C = minreal(K*C0);
L = minreal(C*Gp);

fprintf('\n--- PI + Lead 설계 결과 ---\n');
fprintf('K = %.4f\n', K);
fprintf('PI Zero Frequency = %.4f rad/s\n', wi);
fprintf('Lead Zero Frequency = %.4f rad/s\n', wz);
fprintf('Lead Pole Frequency = %.4f rad/s\n', wp);

%% 5. 보상 후 안정성 여유 분석

[Gm, Pm, Wcg, Wcp] = margin(L);

fprintf('\n--- Stability Margins ---\n');
fprintf('Gain Margin = %.2f dB\n', 20*log10(Gm));
fprintf('Phase Margin = %.2f deg\n', Pm);
fprintf('Gain Crossover = %.2f rad/s\n', Wcp);

% 보상 후 Bode Plot
figure;
margin(L);
grid on;
title('Compensated EPS - PI + Lead');

%% 6. 폐루프 Step 응답 분석

% 단위 피드백 폐루프 전달함수
T = feedback(L, 1);

% 시뮬레이션 조건
t = linspace(0, sim_cfg.T_end, 3000);
r = sim_cfg.theta_ref_step;

% Step 응답 계산
[y, t] = step(r*T, t);

% Step 응답 그래프
figure;
plot(t, r*ones(size(t)), 'k--', 'LineWidth', 1.5);
hold on;
plot(t, y, 'b-', 'LineWidth', 1.8);
grid on;

xlabel('Time [s]');
ylabel('Steering Angle [rad]');
title('Closed-loop Step Response');
legend('Reference', 'PI + Lead');

% 성능 지표 계산
info = stepinfo(y, t, r, 'SettlingTimeThreshold', 0.02);
ess = abs(r - y(end)) / r * 100;

fprintf('\n--- Step 응답 성능 ---\n');
fprintf('Rise Time = %.4f s\n', info.RiseTime);
fprintf('Settling Time = %.4f s\n', info.SettlingTime);
fprintf('Overshoot = %.2f %%\n', info.Overshoot);
fprintf('Steady-state Error (3s) = %.4f %%\n', ess);

%% 7. 제어 전압 분석 (Saturation 적용 전)

% 기준 조향각 -> 제어기 출력 전압 전달함수
% U(s)/R(s) = C(s)/(1 + C(s)*Gp(s))
G_ur = feedback(C, Gp);

% 제어 전압 계산
[u, ~] = step(r*G_ur, t);

% 전압 제한 및 최대/최소 요구 전압
V_limit = 12;
V_max = max(u);
V_min = min(u);

fprintf('\n--- 제어 전압 분석 (포화 전) ---\n');
fprintf('Voltage Limit = +/- %.2f V\n', V_limit);
fprintf('Maximum Voltage = %.4f V\n', V_max);
fprintf('Minimum Voltage = %.4f V\n', V_min);

% 통합 비교(step4_compare.m)에서 사용할 수 있도록 최종 Bode 제어기 저장
Cbode = C;
save(fullfile(fileparts(mfilename('fullpath')), 'controller_bode.mat'), ...
    'Cbode', 'K', 'wi', 'wz', 'wp', 'wc');

