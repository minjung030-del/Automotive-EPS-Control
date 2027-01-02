function [shape, K, z] = angleDesign(G, H, sd)
    % C(s) = K*H(s)*(s+z). G는 플랜트, H는 이미 정한 보상기 부분이다.
    % 각도 조건: G(sd)*H(sd)에 부족한 각도 phi를 영점 -z로 보충한다.
    % phi = (180° - angle(GH)) mod 360°, K = 1/|G H (sd+z)|
    h = evalfr(G*H, sd);
    phi = mod(pi - angle(h), 2*pi);
    z = imag(sd) / tan(phi) - real(sd);
    assert(phi > 0 && phi < pi && z > 0, '목표 극점에서 좌반평면 영점을 구할 수 없습니다.')

    % 크기 조건: 목표 극점에서 루프 전달함수의 절댓값이 1이 되게 한다.
    shape = H * tf([1 z],1);
    K = 1 / abs(evalfr(shape*G, sd));
    loopValue = evalfr(K*shape*G, sd);
    assert(abs(1 + loopValue) < 1e-8, '폐루프 특성방정식을 확인하세요.')
    fprintf('sd = %g%+gj, phi = %.4f deg, zero = %.6f, K = %.6f\n', ...
        real(sd), imag(sd), rad2deg(phi), -z, K);
end
