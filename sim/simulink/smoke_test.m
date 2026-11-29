% smoke_test.m - check fp_sfun (unchanged fp_core.c) in plain Simulink, no Simscape.
% DC1 node voltages are fed from fixed currents: 2.89 mA, then 6.60 mA after a short at 1.0 s.
% Expected: DC1 goes ON at 0.1 s, then FAULT 3 to 4 windows (300 to 400 ms) after the short.
mdl = 'fp_smoke';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl, 'loadonly');
set_param(mdl, 'Solver', 'FixedStepDiscrete', 'FixedStep', '1/2000', 'StopTime', '2');

add_block('simulink/User-Defined Functions/S-Function', [mdl '/fp_core'], 'FunctionName', 'fp_sfun');
% DC1 current: 2.89 mA before the short, 6.60 mA after, times the GPIO output
add_block('simulink/Sources/Step', [mdl '/I_dc1'], 'Time', '1.0', 'Before', '2.89e-3', 'After', '6.60e-3', 'SampleTime', '1/2000');
add_block('simulink/Math Operations/Product', [mdl '/gate']);
add_block('simulink/Signal Routing/Demux', [mdl '/gpio'], 'Outputs', '2');
add_block('simulink/Math Operations/Gain', [mdl '/Rs'], 'Gain', '470');
add_block('simulink/User-Defined Functions/Fcn', [mdl '/VA'], 'Expression', '(u(1)>0)*(3.3-30*u(1))');
add_block('simulink/Sources/Constant', [mdl '/zeros'], 'Value', '[0 0 1.65 1.65]');
add_block('simulink/Signal Routing/Mux', [mdl '/vin'], 'Inputs', '3');
add_block('simulink/Sources/Step', [mdl '/cmd_on'], 'Time', '0.1', 'Before', '0', 'After', '1', 'SampleTime', '1/2000');
add_block('simulink/Sources/Constant', [mdl '/cmd_rest'], 'Value', '[0 0 0]');
add_block('simulink/Signal Routing/Mux', [mdl '/cmd'], 'Inputs', '2');
for k = 1:4, add_block('simulink/Sinks/Terminator', sprintf('%s/t%d', mdl, k)); end
add_block('simulink/Sinks/To Workspace', [mdl '/state'], 'VariableName', 'st', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl '/meas'], 'VariableName', 'ms', 'SaveFormat', 'Timeseries');

add_line(mdl, 'I_dc1/1', 'gate/1');
add_line(mdl, 'fp_core/1', 'gpio/1');
add_line(mdl, 'gpio/1', 'gate/2');
add_line(mdl, 'gpio/2', 't1/1');
add_line(mdl, 'gate/1', 'Rs/1');
add_line(mdl, 'gate/1', 'VA/1');
add_line(mdl, 'VA/1', 'vin/1');
add_line(mdl, 'Rs/1', 'vin/2');
add_line(mdl, 'zeros/1', 'vin/3');
add_line(mdl, 'vin/1', 'fp_core/1');
add_line(mdl, 'cmd_on/1', 'cmd/1');
add_line(mdl, 'cmd_rest/1', 'cmd/2');
add_line(mdl, 'cmd/1', 'fp_core/2');
add_line(mdl, 'fp_core/2', 'state/1');
add_line(mdl, 'fp_core/3', 'meas/1');
add_line(mdl, 'fp_core/4', 't2/1');

out = sim(mdl);
st = out.st; ms = out.ms;
s1 = squeeze(st.Data(:, 1)); t = st.Time;
t_on = t(find(s1 == 1, 1)); t_fault = t(find(s1 == 2, 1));
i_before = squeeze(ms.Data(t > 0.8 & t < 0.99, 1));
fprintf('DC1 ON at %.3f s, FAULT at %.3f s (%.0f ms after the short)\n', t_on, t_fault, (t_fault - 1.0) * 1000);
fprintf('firmware DC1 current before the short: %.3f mA\n', mean(i_before) * 1000);
type fp_uart.log
close_system(mdl, 0);
