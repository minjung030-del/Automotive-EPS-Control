function [comparison, poleTable, stepCurves, rampErrors] = compareEPS(Gp, controllers, names, sim_cfg, time)
% 같은 지령에 대한 과도응답, 정상오차 및 전체 폐루프 극점을 비교한다.
target = sim_cfg.theta_ref_step;
slope = sim_cfg.ramp_slope;
band = 0.02 * target;
count = numel(controllers);
stepCurves = zeros(numel(time), count);
rampErrors = zeros(numel(time), count);
metrics = zeros(count, 8);
poleRows = cell(count, 1);

for j = 1:count
    L = controllers{j} * Gp;    % 루프 전달함수
    T = feedback(L, 1);         % 목표각 -> 실제각, T = L/(1+L)
    poles = pole(T);
    stable = all(real(poles) < 0);
    labels = repmat(names(j), numel(poles), 1);
    poleRows{j} = table(labels, real(poles), imag(poles), ...
        'VariableNames', {'Controller','Real','Imag'});

    response = step(target * T, time);
    errorRamp = slope*time - lsim(T, slope*time, time);
    stepCurves(:,j) = response;
    rampErrors(:,j) = errorRamp;
    [rise, settling, overshoot] = stepMetrics(time, response, target, band);

    % RampEnd는 관측 종료 시점의 오차다. 이론 정상오차와 분리해 기록한다.
    stepSS = 100 * abs(1 - dcgain(T));
    rampSS = rampSteadyError(L, slope, stable);
    metrics(j,:) = [rise, settling, overshoot, stepSS, rampSS, ...
        errorRamp(end), max(real(poles)), stable];
end

comparison = array2table(metrics, 'RowNames', cellstr(names), ...
    'VariableNames', {'Rise_s','Settle_s','OS_pct','StepSS_pct', ...
    'RampSS_rad','RampEnd_rad','Rightmost','Stable'});
poleTable = vertcat(poleRows{:});
end
