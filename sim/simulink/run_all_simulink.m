% run_all_simulink.m - compile the firmware S-function, build the Simulink/Simscape model,
% run the short-circuit scenario and write figures to sim/results/.
%
% Scenario (operator actions):
%   0.10 s  SET DC1 ON, SET DC2 ON
%   1.00 s  jumper closed across the DC1 LED (short test)
%   1.80 s  jumper removed
%   2.00 s  RESET DC1  (FAULT -> OFF, never straight to ON)
%   2.20 s  SET DC1 ON again
here = fileparts(mfilename('fullpath')); cd(here);
inc = fullfile(here, '..', '..', 'FinalProject', 'Core', 'Inc');
src = fullfile(here, '..', '..', 'FinalProject', 'Core', 'Src', 'fp_core.c');
mex('-silent', ['-I' inc], 'fp_sfun.c', src);
build_model;

dt = 1/2000;
% command columns: [SET DC1 ON, SET DC2 ON, RESET DC1, ALLOFF] as rising edges
fp_cmd = [0    0 0 0 0;
          0.10 1 1 0 0;
          0.15 0 0 0 0;
          2.00 0 0 1 0;
          2.05 0 0 0 0;
          2.20 1 0 0 0;
          2.25 0 0 0 0];
fp_short = [0 0; 1.00 1; 1.80 0];
assignin('base', 'fp_cmd', fp_cmd); assignin('base', 'fp_short', fp_short);

out = sim('fp_system');
st = out.fw_state; ms = out.fw_meas; ti = out.true_i;
t = st.Time; s1 = squeeze(st.Data(:, 1)); s2 = squeeze(st.Data(:, 2));
i_fw1 = squeeze(ms.Data(:, 1)) * 1e3; i_fw2 = squeeze(ms.Data(:, 2)) * 1e3;
tt = ti.Time; i_true1 = squeeze(ti.Data(:, 1)) * 1e3; i_true2 = squeeze(ti.Data(:, 2)) * 1e3;

t_fault = t(find(s1 == 2, 1));
r.i_dc1_true = mean(i_true1(tt > 0.6 & tt < 0.99));
r.i_dc1_fw   = mean(i_fw1(t > 0.6 & t < 0.99));
r.i_dc2_true = mean(i_true2(tt > 0.6 & tt < 0.99));
r.i_dc2_fw   = mean(i_fw2(t > 0.6 & t < 0.99));
r.i_dc1_short = max(i_true1(tt > 1.0 & tt < t_fault));
r.trip_ms = (t_fault - 1.0) * 1000;
r.dc2_state_during_fault = mode(s2(t > t_fault & t < 1.8));
r.dc1_state_end = s1(end);
fprintf('\nSimulink + Simscape results\n');
fprintf('  DC1 current: Simscape %.3f mA, firmware %.3f mA\n', r.i_dc1_true, r.i_dc1_fw);
fprintf('  DC2 current: Simscape %.3f mA, firmware %.3f mA\n', r.i_dc2_true, r.i_dc2_fw);
fprintf('  DC1 shorted: %.3f mA; FAULT %.0f ms after the short\n', r.i_dc1_short, r.trip_ms);
fprintf('  DC2 state while DC1 latched: %d (1 = ON); DC1 state at end: %d\n', r.dc2_state_during_fault, r.dc1_state_end);
writetable(struct2table(r), fullfile(here, '..', 'results', 'simulink_summary.csv'));

%% figure for the slides
f = figure('Visible', 'off', 'Position', [0 0 1600 900], 'Color', 'w');
theme(f, 'light');
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl, [2 1]); hold(ax1, 'on');
plot(ax1, tt, i_true1, 'Color', [0.55 0.55 0.55], 'LineWidth', 1.2);
plot(ax1, t, i_fw1, 'Color', [0.12 0.36 0.84], 'LineWidth', 2.2);
plot(ax1, tt, i_true2, '--', 'Color', [0.09 0.54 0.24], 'LineWidth', 1.6);
yline(ax1, 5, ':', 'limit 5 mA', 'Color', [0.88 0.27 0.10], 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(ax1, 1.0, '-', 'short', 'Color', [0.3 0.3 0.3]);
xline(ax1, t_fault, '-', sprintf('trip +%.0f ms', r.trip_ms), 'Color', [0.88 0.27 0.10], 'LineWidth', 1.5);
ylabel(ax1, 'current (mA)'); ylim(ax1, [-0.3 7.5]); xlim(ax1, [0 2.8]);
legend(ax1, {'DC1 circuit current (Simscape)', 'DC1 firmware reading (100 ms windows)', 'DC2 circuit current (Simscape)'}, ...
    'Location', 'northwest', 'Box', 'off');
set(ax1, 'FontSize', 16, 'XTickLabel', [], 'Box', 'off');
ax2 = nexttile(tl); hold(ax2, 'on');
stairs(ax2, t, s1, 'Color', [0.1 0.1 0.1], 'LineWidth', 2);
stairs(ax2, t, s2 + 0.04, '--', 'Color', [0.09 0.54 0.24], 'LineWidth', 1.6);
set(ax2, 'YTick', [0 1 2], 'YTickLabel', {'OFF', 'ON', 'FAULT'}, 'FontSize', 16, 'Box', 'off');
ylim(ax2, [-0.3 2.4]); xlim(ax2, [0 2.8]); xlabel(ax2, 'time (s)');
legend(ax2, {'DC1 state', 'DC2 state'}, 'Location', 'northwest', 'Box', 'off');
exportgraphics(f, fullfile(here, '..', 'results', 'simulink_dc1_trip.png'), 'Resolution', 150);
close(f);

%% model diagrams for the slides
load_system('fp_system');
print('-sfp_system', '-dpng', '-r200', fullfile(here, '..', 'results', 'simulink_model_top.png'));
print('-sfp_system/DC1 circuit (red LED)', '-dpng', '-r200', fullfile(here, '..', 'results', 'simulink_dc1_circuit.png'));
print('-sfp_system/AC1 front end (myDAQ AO0)', '-dpng', '-r200', fullfile(here, '..', 'results', 'simulink_ac1_circuit.png'));
close_system('fp_system', 0);
copyfile('fp_uart.log', fullfile(here, '..', 'results', 'simulink_uart.log'));
fprintf('figures written to sim/results/\n');
