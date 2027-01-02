function [rise, settling, overshoot] = stepMetrics(t, y, target, band)
    % 모든 제어기에 동일한 목표각을 적용한다. 90% 미도달은 NaN으로 기록한다.
    low = find(y >= 0.1*target, 1);
    high = find(y >= 0.9*target, 1);
    rise = NaN;
    if ~isempty(high)
        rise = t(high) - t(low);
    end
    settling = settlingTime(t, y - target, band);
    overshoot = max(0, 100 * (max(y)/target - 1));
end
