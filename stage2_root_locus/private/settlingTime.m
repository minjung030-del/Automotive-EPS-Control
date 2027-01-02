function duration = settlingTime(t, deviation, tolerance)
    % 마지막 이탈 직후부터 관측 종료까지 허용 범위를 유지하는 시간을 찾는다.
    last = find(abs(deviation) > tolerance, 1, 'last');
    if isempty(last)
        duration = 0;          % 이탈 없음
    elseif last == numel(t)
        duration = Inf;        % 관측 종료까지 미정착
    else
        duration = t(last + 1);
    end
end
