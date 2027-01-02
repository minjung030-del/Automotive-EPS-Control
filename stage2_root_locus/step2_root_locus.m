% step2_root_locus.m
% 2026 제어공학응용 Term Project (23조) — Stage 2: Root Locus Design
% 실행 순서  1~4 제어기 설계 → 5 성능 검증 → 6 그림 출력 → 7 결과 저장

%% 1. 공통 모델과 시뮬레이션 시간
outDir = fileparts(mfilename('fullpath'));
addpath(fileparts(outDir));
params_eps;
s = tf('s');
time = (0:0.0005:sim_cfg.T_end)';        % 0.5 ms 간격 [s]

%% 2. 비교 기준 P와 초기 PI 설계
% P는 실축 -12에서, PI는 정착시간 경계 -10 ± 10j에서 설계한다.
KpOnly = -1 / real(evalfr(Gp, -12));
Cp = tf(KpOnly);

sigma0 = 4 / spec.Ts_max;
sdPI = sigma0 * (-1 + 1i);
[piShape, Kpi, zpi] = angleDesign(Gp, 1/s, sdPI);
Cpi = Kpi * piShape;

%% 3. 1차 PID + Lag 설계 및 초과율 확인
% m = 허수부 크기 / 실수부 크기. 초기 PI와 같은 비율(m = 1)을 유지한다.
first = designPidLagEPS(Gp, Ra/La, 1, sim_cfg, spec);
trial = verifyEPS(first.Crl, time);
fprintf('1차 설계 최대 초과율 %.3f%% (기준 %.1f%%)\n', max(trial.OS_pct), spec.OS_max);

%% 4. 최종 PID + Lag 설계
% 1차 설계의 초과율이 기준을 넘었다. 허용치의 절반을 변동에 대비해 남긴다.
osBudget = spec.OS_max / 2;             % 내부 초과율 목표 [%]
m = pi / abs(log(osBudget / 100));     % OS/100 = exp(-pi/m)
design = designPidLagEPS(Gp, Ra/La, m, sim_cfg, spec);
Cpid = design.Cpid;                    % Lag 적용 전
Crl  = design.Crl;                     % 최종 제어기 (Part 3 전달용)

%% 5. 공칭 성능 비교 및 강성·감쇠 9개 조합 검증
names = ["Unity", "P", "PI", "PID", "PID + lag"];
controllers = {tf(1), Cp, Cpi, Cpid, Crl};
[comparison, poleTable, stepCurves, rampErrors] = ...
    compareEPS(Gp, controllers, names, sim_cfg, time);
[results2, stepCases, rampCases] = verifyEPS(Crl, time);

showDesignEPS(design, Cpi * Gp, time, stepCurves(:,3));
disp(comparison)
disp(poleTable)
disp(results2)
fprintf('Linear pass: %d / %d\n', sum(results2.LinearPass), height(results2));

%% 6. 그림 1 근궤적, 그림 2 추종 성능, 그림 3 파라미터 변동
loops = {Gp, piShape * Gp, design.pidShape * Gp, design.finalShape * Gp};
gains = [KpOnly, Kpi, design.Kpid, design.Krl];
plotLocusEPS(loops, gains, outDir);
plotTrackingEPS(time, stepCurves, rampErrors, names, sim_cfg, spec, outDir);
plotVariationEPS(time, stepCases, rampCases, results2, Keq, Beq, sim_cfg, spec, outDir);

%% 7. 검증표와 팀 공용 제어기 저장
writetable(trial, fullfile(outDir, 'trial.csv'));
writetable(comparison, fullfile(outDir, 'comparison.csv'), 'WriteRowNames', true);
writetable(poleTable, fullfile(outDir, 'poles.csv'));
writetable(results2, fullfile(outDir, 'verification.csv'));

assert(all(results2.LinearPass), '설계 기준 미충족. verification.csv를 확인하세요.');
design.sdPI = sdPI;
design.results2 = results2;
design.sim_cfg = sim_cfg;
design.spec = spec;
save(fullfile(outDir, 'controller.mat'), '-struct', 'design', ...
    'Crl', 'Krl', 'sdPID', 'zFinal', 'sdPI', 'beta', 'zLag', 'KvPID', 'results2', 'sim_cfg', 'spec');
