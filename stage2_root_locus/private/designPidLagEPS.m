function d = designPidLagEPS(Gp, filterRate, m, sim_cfg, spec)
% 1차와 최종 설계에서 공통으로 사용하는 계산. m만 바꾸어 같은 순서로 설계한다.

%% 1. 근궤적 방정식으로 목표 극점 계산
% 공칭 플랜트의 느린 두 안정극을 PID 영점으로 보상하면 분모는 s(s+a)(s+b).
% s = -sigma + j*m*sigma를 대입하고 허수부를 0으로 둔다.
% (3-m^2)*sigma^2 - 2*(a+b)*sigma + a*b = 0
rates = sort(-pole(Gp));
a = rates(3);                         % 가장 빠른 플랜트 극점의 크기
b = filterRate;                       % 미분 필터 주파수 Ra/La
rootTerm = sqrt((a + b)^2 - (3 - m^2) * a * b);
sigma = a * b / (a + b + rootTerm);   % 양의 이득을 주는 작은 근
d.sdPID = sigma * (-1 + 1i*m);

%% 2. 각도 조건으로 두 번째 영점, 크기 조건으로 PID 이득 계산
s = tf('s');
H = (s + rates(1)) / (s * (s + b));
[d.pidShape, d.Kpid, zpid] = angleDesign(Gp, H, d.sdPID);
d.Cpid = d.Kpid * d.pidShape;
assert(abs(zpid - rates(2)) < 1e-6, '두 번째 영점과 공칭 극점이 일치하지 않습니다.');

%% 3. 최대 강성에서도 Ramp 오차 기준을 만족하기 위한 이득 배수
errorLimit = sim_cfg.theta_ref_step * spec.ess_ramp_max / 100;
KvMin = sim_cfg.ramp_slope / errorLimit;
d.KvPID = d.Kpid * rates(1) * zpid * dcgain(Gp) / b;
d.ratioMin = (1 + sim_cfg.param_var_pct) * KvMin / d.KvPID;

%% 4. Lag 추가 후 같은 목표점에서 영점과 이득 재계산
% 필요한 배수 이상인 2의 거듭제곱을 택한다. 관측 시간은 약 4시정수로 둔다.
d.beta = 2^ceil(log2(max(1, d.ratioMin)));
d.zLag = 4 / sim_cfg.T_end;
lagPole = d.zLag / d.beta;
Lag = (s + d.zLag) / (s + lagPole);

[d.finalShape, d.Krl, d.zFinal] = angleDesign(Gp, H * Lag, d.sdPID);
d.Crl = d.Krl * d.finalShape;
end
