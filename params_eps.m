% params_eps.m
% 2026 제어공학응용 Term Project (23조)
% 전동식 조향장치(EPS) 공통 파라미터 및 전달함수 정의 파일
% 파트 1~3 스크립트와 Simulink 모델에서 공통으로 불러와서 사용

%% 1. DC 보조모터 전기적 파라미터 (12V 승용차 C-EPS 기준)
% Kim & Song(2002), Marouf et al.(2012) 승용 C-EPS 제원 참고
Ra   = 0.20;        % 전기자 저항 [Ohm] (12V 인가 시 최대 전류 60A)
La   = 0.0008;      % 전기자 인덕턴스 [H] (0.8 mH, 시정수 La/Ra = 4 ms)
Kt   = 0.055;       % 모터 토크 상수 [N*m/A]
Ke   = 0.055;       % 역기전력 상수 [V*s/rad] (SI 단위계에서 Kt와 동일)
Vmax = 12.0;        % 배터리 최대 인가 전압 제한 [V]

%% 2. 감속기 및 조향 기구부 기계적 파라미터
N    = 16.5;        % 웜기어 감속비 (theta_m / theta_out)
Jm   = 3.5e-4;      % 모터 회전자 관성 모멘트 [kg*m^2]
Bm   = 3.0e-4;      % 모터 축 점성 마찰 계수 [N*m*s/rad]
Jc   = 0.040;       % 조향 컬럼 및 피니언 관성 모멘트 [kg*m^2]
Bc   = 0.100;       % 조향 컬럼 점성 마찰 계수 [N*m*s/rad]

%% 3. 비선형 요소 파라미터 및 원점 근방 선형화
% 쿨롱 마찰: Tc * tanh(omega / w0) 를 omega = 0 근방에서 선형화
Tc       = 0.06;    % 쿨롱 마찰 토크 크기 [N*m]
w0       = 0.30;    % 마찰 천이 각속도 [rad/s]
Bnl      = Tc / w0; % 선형화 등가 마찰 감쇠 (0.20 N*m*s/rad)

% 타이어 복원 토크: Tsat_max * tanh(theta / theta0) 를 theta = 0 근방에서 선형화
Tsat_max = 4.0;     % 최대 타이어 복원 토크 [N*m]
theta0   = 0.50;    % 복원 토크 특성 각도 [rad]
Keq      = Tsat_max / theta0; % 선형화 등가 복원 강성 (8.0 N*m/rad)

%% 4. 조향 출력축 기준 등가 파라미터 환산
% 모터 측 관성과 점성 마찰은 감속비 N^2을 곱해 출력축 기준으로 합산
Jeq = Jc + (N^2) * Jm;          % 등가 관성 모멘트 [kg*m^2]
Beq = Bc + (N^2) * Bm + Bnl;    % 등가 점성 감쇠 계수 [N*m*s/rad]

%% 5. 선형화 SISO 전달함수 정의
% 모터 전압 -> 조향 출력각 전달함수: Gp(s) = Theta_out(s) / Va(s)
num_Gp = N * Kt;
den_Gp = [La*Jeq, (La*Beq + Ra*Jeq), (La*Keq + Ra*Beq + (N^2)*Kt*Ke), Ra*Keq];
Gp = tf(num_Gp, den_Gp);

% 노면 부하 외란 토크 -> 조향 출력각 전달함수: Gd(s) = Theta_out(s) / T_load(s)
num_Gd = -[La, Ra];
Gd = tf(num_Gd, den_Gp);

% 전기 인덕턴스(La)가 매우 작아 La=0으로 둔 2차 근사 모델 (비교 참고용)
% 실제 제어기 설계 및 시뮬레이션은 정확한 3차 모델 Gp 사용
num_Gp2 = N * Kt;
den_Gp2 = [Ra*Jeq, (Ra*Beq + (N^2)*Kt*Ke), Ra*Keq];
Gp_2nd = tf(num_Gp2, den_Gp2);

%% 6. 공통 시뮬레이션 조건 및 설계 목표
sim_cfg.T_end           = 3.0;   % 시뮬레이션 시간 [s]
sim_cfg.theta_ref_step  = 0.20;  % 기준 Step 목표 조향각 [rad] (약 11.5 deg)
sim_cfg.theta_ref_large = 0.50;  % 포화 및 Anti-windup 검증용 대각도 Step [rad]
sim_cfg.ramp_slope      = 0.50;  % Ramp 입력 기울기 [rad/s]
sim_cfg.Tload_step      = 2.0;   % 노면 외란 부하 토크 [N*m]
sim_cfg.t_dist          = 1.5;   % 외란 인가 시점 [s]
sim_cfg.param_var_pct   = 0.20;  % 강성/마찰 파라미터 변동 범위 (±20%)

% 정량적 설계 목표
spec.Tr_max       = 0.15;        % 상승 시간 [s]
spec.Ts_max       = 0.40;        % 정착 시간 (2% 기준) [s]
spec.OS_max       = 5.0;         % 최대 오버슈트 [%]
spec.ess_step_max = 0.0;         % Step 정상상태 오차 [%]
spec.ess_ramp_max = 2.0;         % Ramp 정상상태 오차 [%]
spec.t_rec_max    = 0.50;        % 외란 회복 시간 [s]
spec.PM_min       = 50.0;        % 최소 위상 여유 [deg]
spec.GM_min       = 10.0;        % 최소 이득 여유 [dB]
