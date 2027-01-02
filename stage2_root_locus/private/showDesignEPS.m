function showDesignEPS(d, piLoop, time, piResponse)
% 보고서 4.1절의 PI 초과율 분석. 단위 계단응답 T(s)/s의 극점별 기여를 표시한다.
[num, den] = tfdata(feedback(piLoop, 1), 'v');
p = roots(den);
% 단순극 p에서 잔여계수는 N(p) / [p D'(p)]이다.
residuePI = polyval(num, p) ./ (p .* polyval(polyder(den), p));
[~, peakIndex] = max(piResponse);
peakTime = time(peakIndex);
contribution = real(residuePI .* exp(p * peakTime));

fprintf('PI 최대 응답 시각 %.4f s (단위 계단 기준)\n', peakTime);
disp(table(p, residuePI, contribution))
fprintf('목표 극점 %.4f ± %.4fj, 최종 이득 %.6f\n', real(d.sdPID), imag(d.sdPID), d.Krl);
fprintf('PID Kv %.3f, 필요 배수 %.3f, 적용 배수 %g\n', d.KvPID, d.ratioMin, d.beta);
end
