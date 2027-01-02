function plotLocusEPS(loops, gains, outDir)
% 각 행의 왼쪽은 전체 설계점, 오른쪽은 원점 부근이다.
titles = {'Plant / P','PI','PID','PID + lag'};
views = [-340 40 -160 160; -55 5 -50 50];  % 전체 설계점과 원점 부근 확대

fig = figure('Position',[60 80 1100 1140],'Name','EPS | Root locus');
theme(fig,'light');
tiledlayout(4,2,'Padding','compact');
for j = 1:numel(loops)
    loop = loops{j};
    locus = rlocus(loop, [0 logspace(-5,5,3500)]);
    openPoles = pole(loop);
    openZeros = zero(loop);
    selected = pole(feedback(gains(j)*loop, 1));

    for viewIndex = 1:2
        nexttile
        hold on
        grid on
        plot(real(locus.'), imag(locus.'), '.', 'Color',[.07 .42 .65], 'MarkerSize',3)
        xline(0,'k:')
        plot(real(openPoles), imag(openPoles), 'kx', 'MarkerSize',10, 'LineWidth',2)
        plot(real(openZeros), imag(openZeros), 'ko', 'MarkerSize',8)
        plot(real(selected), imag(selected), 'rd', 'MarkerFaceColor','r', 'MarkerSize',6)
        axis(views(viewIndex,:))
        xlabel('Real (1/s)')
        ylabel('Imaginary (rad/s)')
        title(sprintf('%s   |   K = %g',titles{j},gains(j)))
    end
end
sgtitle('EPS root locus     x  poles      o  zeros      red diamonds  selected poles')
exportgraphics(fig, fullfile(outDir,'locus.png'), 'Resolution',150)
end
