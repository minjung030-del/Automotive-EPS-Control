function plotVariationEPS(time, stepCases, rampCases, results2, Keq, Beq, sim_cfg, spec, outDir)
% 9개 조합 중 한 계수만 바꾼 경우를 표시한다. 기준 조건은 두 열에 공통이다.
groups = {find(results2.Beq == Beq), find(results2.Keq == Keq)};
names = {'K_{eq}', 'B_{eq}'};
target = sim_cfg.theta_ref_step;
limit = target * spec.ess_ramp_max / 100;
change = 100 * sim_cfg.param_var_pct;
labels = {sprintf('-%g%%',change),'Nominal',sprintf('+%g%%',change)};

fig = figure('Name','EPS | Parameter variation','Position',[60 60 1100 750]);
theme(fig,'light');
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
for col = 1:2
    idx = groups{col}; % verifyEPS의 각 그룹은 하한, 기준, 상한 순서
    nexttile(col)
    drawCases(time, stepCases(:,idx), labels)
    yline(target,'k:','Target');
    yline(1.02*target,'k--','+2%');
    yline(0.98*target,'k--','-2%');
    xlim([0 .55])
    ylim(target*[.95 1.045])
    ylabel('Angle (rad)')
    title(['Step near target  |  ' names{col} ' variation'])

    nexttile(col+2)
    % 오차가 겹치는 감쇠 비교는 초기 과도구간을 확대한다.
    drawCases(time, 1000*rampCases(:,idx), labels)
    yline(1000*limit,'k--','Limit','LabelHorizontalAlignment','center');
    if col == 1
        title('Ramp error  |  K_{eq} variation')
    else
        xlim([0 .20])
        title('Ramp error  |  B_{eq} variation (first 0.20 s)')
    end
    ylabel('Tracking error (mrad)')
end
exportgraphics(fig,fullfile(outDir,'responses.png'),'Resolution',180)
end

function drawCases(t, y, labels)
styles = {'--','-',':'};
colors = [0.07 .38 .72; .11 .12 .15; .86 .32 .04];
hold on
for k = 1:3
    plot(t,y(:,k),styles{k},'Color',colors(k,:),'LineWidth',2.2)
end
grid on
xlabel('Time (s)')
legend(labels,'AutoUpdate','off','Location','best')
end
