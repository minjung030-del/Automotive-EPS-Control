function [results2, stepCases, rampCases] = verifyEPS(Crl, time)
% 공통값을 함수 내부에서 읽어 원본 파라미터와 팀 작업 공간을 보호한다.
params_eps;
target = sim_cfg.theta_ref_step;
slope = sim_cfg.ramp_slope;
band = 0.02 * target;
% 제어기는 고정하고 각 계수의 하한, 공칭, 상한을 독립적으로 조합한다.
factors = 1 + [-1 0 1] * sim_cfg.param_var_pct;
caseCount = numel(factors)^2;
caseData = zeros(caseCount, 11);
stepCases = zeros(numel(time), caseCount);
rampCases = zeros(numel(time), caseCount);
idx = 0;

for kFactor = factors
    for bFactor = factors
        idx = idx + 1;
        stiffness = Keq * kFactor;
        damping = Beq * bFactor;

        % 공칭은 Part 1 전달함수를 그대로 사용한다. 변동 시
        % 공통 분모를 다시 계산하되 원본 Keq, Beq는 변경하지 않는다.
        if kFactor == 1 && bFactor == 1
            plant = Gp;
        else
            den = [La*Jeq, La*damping + Ra*Jeq, ...
                La*stiffness + Ra*damping + N^2*Kt*Ke, Ra*stiffness];
            plant = tf(num_Gp, den);
        end

        L = Crl * plant;
        T = feedback(L, 1);
        S = feedback(1, L);     % 감도 함수 S = 1/(1+L)
        stable = isstable(T);
        response = step(target*T, time);
        errorRamp = slope*time - lsim(T, slope*time, time);
        stepCases(:,idx) = response;
        rampCases(:,idx) = errorRamp;

        [rise, settling, overshoot] = stepMetrics(time, response, target, band);
        stepSS = 100 * abs(dcgain(S));
        if ~stable
            stepSS = Inf;
        end
        rampSS = rampSteadyError(L, slope, stable);
        rampPercent = 100 * rampSS / target;

        stepOK = rise <= spec.Tr_max && settling <= spec.Ts_max && ...
            overshoot <= spec.OS_max && stepSS <= spec.ess_step_max + 1e-8;
        trackingOK = rampPercent <= spec.ess_ramp_max;
        passed = stable && stepOK && trackingOK;

        caseData(idx,:) = [stiffness, damping, stable, rise, settling, ...
            overshoot, stepSS, rampSS, rampPercent, errorRamp(end), ...
            passed];
    end
end

results2 = array2table(caseData, 'VariableNames', ...
    {'Keq','Beq','Stable','Rise_s','Settle_s','OS_pct','StepSS_pct', ...
    'RampSS_rad','RampSS_pct','RampEnd_rad','LinearPass'});
end
