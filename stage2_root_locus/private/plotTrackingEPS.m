function plotTrackingEPS(time, stepCurves, rampErrors, names, sim_cfg, spec, outDir)
target = sim_cfg.theta_ref_step;
slope = sim_cfg.ramp_slope;
rampLimit = target * spec.ess_ramp_max / 100;
fig = figure('Position',[80 80 1100 750]);
theme(fig,'light');
tiledlayout(2,2);

nexttile
plot(time, stepCurves, 'LineWidth',1.7)
hold on
yline(target,'k--')
grid on
xlim([0 1])
xlabel('Time (s)')
ylabel('Angle (rad)')
title(sprintf('Step | %.2f rad',target))
legend([names "Target"],'Location','southeast')

nexttile
plot(time, rampErrors, 'LineWidth',1.7)
hold on
yline(rampLimit,'k--')
legend([names "Limit"],'Location','northeast')
grid on
ylim([-.01 .09])
xlabel('Time (s)')
ylabel('Error (rad)')
title('Ramp error | zoom near zero')
nexttile
plot(time, slope*time - rampErrors, 'LineWidth',1.7)
hold on
plot(time, slope*time,'k--')
grid on
xlabel('Time (s)')
ylabel('Angle (rad)')
title(sprintf('Ramp tracking | %.2f rad/s',slope))
legend([names "Target"],'Location','northwest')

nexttile
plot(time, rampErrors,'LineWidth',1.7)
grid on
xlabel('Time (s)')
ylabel('Error (rad)')
title('Ramp error | full range')
legend(names,'Location','northwest')
exportgraphics(fig, fullfile(outDir,'comparison.png'), 'Resolution',150)
end
