function err = rampSteadyError(L, slope, stable)
    % 이 설계에서 미보상과 P는 0형, PI와 PID 계열은 1형이다.
    % 안정한 1형의 Kv = lim(s->0) sL(s) = 분자 상수항 / 분모 일차항.
    [num, den] = tfdata(L,'v');
    if ~stable || den(end) ~= 0
        err = Inf;
    else
        Kv = num(end) / den(end-1);
        err = abs(slope / Kv);
    end
end
