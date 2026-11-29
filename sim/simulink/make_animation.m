% make_animation.m - turn the Simulink + Simscape run into a slide video.
% Every value drawn comes from the simulation output (run_all_simulink.m must run first
% in the same session, or this script runs it). Plays the 2.8 s run at 1/4 speed.
here = fileparts(mfilename('fullpath')); cd(here);
if ~exist('out', 'var') || ~isprop(out, 'fw_state'), run_all_simulink; end
st = out.fw_state; ms = out.fw_meas; ti = out.true_i;
t = st.Time; s1 = squeeze(st.Data(:, 1)); s2 = squeeze(st.Data(:, 2));
i_fw1 = squeeze(ms.Data(:, 1)) * 1e3;
tt = ti.Time; i1 = squeeze(ti.Data(:, 1)) * 1e3; i2 = squeeze(ti.Data(:, 2)) * 1e3;
t_fault = t(find(s1 == 2, 1));

C.grey = [0.55 0.55 0.55]; C.blue = [0.12 0.36 0.84]; C.green = [0.09 0.54 0.24];
C.orange = [0.88 0.27 0.10]; C.ink = [0.04 0.04 0.04];
names = {'OFF', 'ON', 'FAULT'}; scol = {C.grey, C.green, C.orange};

f = figure('Visible', 'off', 'Units', 'pixels', 'Position', [0 0 1280 800], 'Color', 'w');
theme(f, 'light');
ax1 = axes(f, 'Units', 'pixels', 'Position', [110 330 1130 400]); hold(ax1, 'on');
ax2 = axes(f, 'Units', 'pixels', 'Position', [110 105 1130 170]); hold(ax2, 'on');
fs = 22;
h1 = plot(ax1, nan, nan, 'Color', C.grey, 'LineWidth', 2);
h2 = plot(ax1, nan, nan, 'Color', C.blue, 'LineWidth', 3.5);
h3 = plot(ax1, nan, nan, '--', 'Color', C.green, 'LineWidth', 2.5);
yline(ax1, 5, ':', 'limit 5 mA', 'Color', C.orange, 'LineWidth', 2, 'FontSize', fs - 4, 'LabelHorizontalAlignment', 'right');
set(ax1, 'XLim', [0 2.8], 'YLim', [-0.3 7.6], 'FontSize', fs, 'XTickLabel', [], 'Box', 'off', 'TickDir', 'out');
ylabel(ax1, 'current (mA)');
legend(ax1, [h1 h2 h3], {'DC1 circuit (Simscape)', 'DC1 firmware reading', 'DC2 circuit (Simscape)'}, ...
    'Location', 'northwest', 'Box', 'off', 'FontSize', fs - 4, 'AutoUpdate', 'off');
g1 = stairs(ax2, nan, nan, 'Color', C.ink, 'LineWidth', 3);
g2 = stairs(ax2, nan, nan, '--', 'Color', C.green, 'LineWidth', 2.5);
set(ax2, 'XLim', [0 2.8], 'YLim', [-0.4 2.5], 'YTick', [0 1 2], 'YTickLabel', names, ...
    'FontSize', fs, 'Box', 'off', 'TickDir', 'out');
xlabel(ax2, 'time (s)');
legend(ax2, [g1 g2], {'DC1 state', 'DC2 state'}, 'Location', 'northwest', 'Box', 'off', 'FontSize', fs - 4, 'AutoUpdate', 'off');
cur1 = xline(ax1, 0, '-', 'Color', [0.8 0.8 0.8]); cur2 = xline(ax2, 0, '-', 'Color', [0.8 0.8 0.8]);
lab = annotation(f, 'textbox', 'Units', 'pixels', 'Position', [840 735 380 50], 'String', '', ...
    'EdgeColor', 'none', 'FontSize', fs, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
events = {1.0, 'short'; t_fault, sprintf('trip +%.0f ms', (t_fault - 1.0) * 1000); 2.0, 'RESET'; 2.2, 'SET ON'};
shown = false(size(events, 1), 1);

fps = 30; slow = 4; nfr = ceil(2.8 * slow * fps);
outdir = fullfile(here, '..', '..', 'video');
vw = VideoWriter(fullfile(outdir, 'simulink_dc1_trip.mp4'), 'MPEG-4');
vw.FrameRate = fps; vw.Quality = 95; open(vw);
for k = 1:nfr + fps                     % hold the last frame for 1 s
    tn = min(k / (slow * fps), 2.8);
    a = tt <= tn; b = t <= tn;
    set(h1, 'XData', tt(a), 'YData', i1(a)); set(h3, 'XData', tt(a), 'YData', i2(a));
    set(h2, 'XData', t(b), 'YData', i_fw1(b));
    set(g1, 'XData', t(b), 'YData', s1(b)); set(g2, 'XData', t(b), 'YData', s2(b) + 0.05);
    set([cur1 cur2], 'Value', tn);
    for e = 1:size(events, 1)
        if ~shown(e) && tn >= events{e, 1}
            col = C.ink; if e == 2, col = C.orange; end
            xline(ax1, events{e, 1}, '-', events{e, 2}, 'Color', col, 'LineWidth', 1.5, 'FontSize', fs - 6, ...
                'LabelVerticalAlignment', 'top', 'LabelOrientation', 'horizontal');
            shown(e) = true;
        end
    end
    sk = s1(find(b, 1, 'last'));
    set(lab, 'String', sprintf('DC1  %s', names{sk + 1}), 'Color', scol{sk + 1});
    drawnow;
    writeVideo(vw, getframe(f));
end
close(vw);
exportgraphics(f, fullfile(here, '..', 'results', 'simulink_dc1_trip_slide.png'), 'Resolution', 150);
close(f);
fprintf('video written: video/simulink_dc1_trip.mp4 (%d frames)\n', nfr + fps);
