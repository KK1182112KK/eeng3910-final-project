% build_model.m - build fp_system.slx: the unchanged firmware core (fp_core.c, via the
% fp_sfun S-function) closed-loop with Simscape models of the DC1, DC2 and AC1 circuits.
%
% Component values are the same as sim/spice/*.cir:
%   GPIO 3.3 V with Ron = 30 ohm, Rs = 470 ohm, DC2 load 1 kohm, jumper 0.05 ohm,
%   AC1: 1.65 V + 1.0 Vpk 60 Hz, 2.2 kohm v-path, 10 kohm + 100 nF i-path.
% The Foundation-library diode is piecewise linear, so the red LED (SPICE: IS=1e-18, N=2,
% RS=5) is linearised at its operating point: Vf = 1.789 V, Ron = 22.9 ohm, which gives
% the same 2.89 mA as the SPICE model.
%
% Run: build_model   (needs Simscape; compile fp_sfun first, see run_all_simulink.m)

mdl = 'fp_system';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl, 'loadonly');
set_param(mdl, 'Solver', 'ode23t', 'MaxStep', '1e-4', 'StopTime', '2.8', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on');

FL  = 'fl_lib/Electrical/Electrical Elements/';
SRC = 'fl_lib/Electrical/Electrical Sources/';
SEN = 'fl_lib/Electrical/Electrical Sensors/';
S2P = sprintf('nesl_utility/Simulink-PS\nConverter');
P2S = sprintf('nesl_utility/PS-Simulink\nConverter');
CFG = sprintf('nesl_utility/Solver\nConfiguration');
load_system('fl_lib'); load_system('nesl_utility');

%% ---------- plant subsystems ----------
dc_channel(mdl, 'DC1 circuit (red LED)', [60 60 260 180], 'led');
dc_channel(mdl, 'DC2 circuit (1 kohm)', [60 230 260 350], 'res');
ac_channel(mdl, 'AC1 front end (myDAQ AO0)', [60 400 260 500]);

%% ---------- firmware ----------
add_block('simulink/User-Defined Functions/S-Function', [mdl '/fp_core.c (unchanged firmware)'], ...
    'FunctionName', 'fp_sfun', 'Position', [520 170 720 390]);
fw = [mdl '/fp_core.c (unchanged firmware)'];
mk = Simulink.Mask.create(fw);
mk.Display = ['disp(''STM32 firmware\nfp_core.c (unchanged)\n2 kHz sample tick'');' ...
    'port_label(''input'',1,''ADC nodes'');port_label(''input'',2,''UART commands'');' ...
    'port_label(''output'',1,''GPIO'');port_label(''output'',2,''state'');' ...
    'port_label(''output'',3,''readings'');port_label(''output'',4,''alarm'');'];
add_block('simulink/Signal Routing/Mux', [mdl '/ADC inputs'], 'Inputs', '[2 2 2]', 'Position', [400 180 410 380]);
add_block('simulink/Signal Routing/Demux', [mdl '/GPIO'], 'Outputs', '2', 'Position', [790 470 800 530], 'Orientation', 'left');

%% ---------- operator: commands and the short-circuit jumper ----------
add_block('simulink/Sources/From Workspace', [mdl '/Operator commands'], ...
    'VariableName', 'fp_cmd', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', '1/2000', 'Position', [360 420 470 450]);
add_block('simulink/Sources/From Workspace', [mdl '/DC1 jumper'], ...
    'VariableName', 'fp_short', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', '1/2000', 'Position', [-120 75 0 105]);
add_block('simulink/Sources/Constant', [mdl '/DC2 jumper'], 'Value', '0', 'Position', [-60 250 0 280]);

%% ---------- logging ----------
lg = {'Channel states', [880 250 960 280]; 'Firmware readings', [880 310 960 340]; ...
      'Alarm LED', [880 370 960 400]; 'True DC currents', [400 60 480 90]};
vn = {'fw_state', 'fw_meas', 'fw_alarm', 'true_i'};
for k = 1:4
    add_block('simulink/Sinks/To Workspace', [mdl '/' lg{k, 1}], 'VariableName', vn{k}, ...
        'SaveFormat', 'Timeseries', 'Position', lg{k, 2});
end
add_block('simulink/Sinks/To Workspace', [mdl '/GPIO log'], 'VariableName', 'fw_gpio', ...
    'SaveFormat', 'Timeseries', 'Position', [880 190 960 220]);
add_block('simulink/Signal Routing/Mux', [mdl '/true I'], 'Inputs', '2', 'Position', [340 50 345 100]);

%% ---------- wiring ----------
d1 = [mdl '/DC1 circuit (red LED)']; d2 = [mdl '/DC2 circuit (1 kohm)']; a1 = [mdl '/AC1 front end (myDAQ AO0)'];
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('DC1 jumper/1', 'DC1 circuit (red LED)/2');
L('DC2 jumper/1', 'DC2 circuit (1 kohm)/2');
L('DC1 circuit (red LED)/1', 'ADC inputs/1');
L('DC2 circuit (1 kohm)/1', 'ADC inputs/2');
L('AC1 front end (myDAQ AO0)/1', 'ADC inputs/3');
L('ADC inputs/1', 'fp_core.c (unchanged firmware)/1');
L('Operator commands/1', 'fp_core.c (unchanged firmware)/2');
L('fp_core.c (unchanged firmware)/1', 'GPIO/1');
L('fp_core.c (unchanged firmware)/1', 'GPIO log/1');
L('GPIO/1', 'DC1 circuit (red LED)/1');
L('GPIO/2', 'DC2 circuit (1 kohm)/1');
L('fp_core.c (unchanged firmware)/2', 'Channel states/1');
L('fp_core.c (unchanged firmware)/3', 'Firmware readings/1');
L('fp_core.c (unchanged firmware)/4', 'Alarm LED/1');
L('DC1 circuit (red LED)/2', 'true I/1');
L('DC2 circuit (1 kohm)/2', 'true I/2');
L('true I/1', 'True DC currents/1');

save_system(mdl);
fprintf('built %s.slx\n', mdl);

%% ======================================================================
function dc_channel(mdl, name, pos, kind)
% Inputs: 1 = GPIO (0/1), 2 = jumper (0/1). Outputs: 1 = [VA VB] (V), 2 = true current (A).
FL  = 'fl_lib/Electrical/Electrical Elements/';
SRC = 'fl_lib/Electrical/Electrical Sources/';
SEN = 'fl_lib/Electrical/Electrical Sensors/';
S2P = sprintf('nesl_utility/Simulink-PS\nConverter');
P2S = sprintf('nesl_utility/PS-Simulink\nConverter');
CFG = sprintf('nesl_utility/Solver\nConfiguration');
s = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
delete_line(s, 'In1/1', 'Out1/1'); delete_block([s '/In1']); delete_block([s '/Out1']);
add_block('simulink/Sources/In1', [s '/GPIO']);
add_block('simulink/Sources/In1', [s '/Jumper']);
add_block('simulink/Sinks/Out1', [s '/VA VB to ADC']);
add_block('simulink/Sinks/Out1', [s '/True current']);
add_block([SRC 'DC Voltage Source'], [s '/3.3 V supply'], 'v0', '3.3');
add_block([FL 'Switch'], [s '/GPIO pin (Ron 30 ohm)'], 'R_closed', '30', 'Threshold', '0.5');
add_block([FL 'Switch'], [s '/Jumper (short test)'], 'R_closed', '0.05', 'Threshold', '0.5');
if strcmp(kind, 'led')
    add_block([FL 'Diode'], [s '/Red LED'], 'Vf', '1.789', 'Ron', '22.9', 'Goff', '1e-9');
    load_name = 'Red LED';
else
    add_block([FL 'Resistor'], [s '/Load 1 kohm'], 'R', '1000');
    load_name = 'Load 1 kohm';
end
add_block([FL 'Resistor'], [s '/Shunt 470 ohm'], 'R', '470');
add_block([SEN 'Current Sensor'], [s '/I sensor']);
add_block([SEN 'Voltage Sensor'], [s '/VA sensor']);
add_block([SEN 'Voltage Sensor'], [s '/VB sensor']);
add_block([FL 'Electrical Reference'], [s '/GND']);
add_block(CFG, [s '/Solver']);
add_block(S2P, [s '/to PS 1']); add_block(S2P, [s '/to PS 2']);
add_block(P2S, [s '/VA']); add_block(P2S, [s '/VB']); add_block(P2S, [s '/I']);
add_block('simulink/Signal Routing/Mux', [s '/Mux'], 'Inputs', '2');

h = @(b) get_param([s '/' b], 'PortHandles');
C = @(p1, p2) add_line(s, p1, p2, 'autorouting', 'smart');
sup = h('3.3 V supply'); gp = h('GPIO pin (Ron 30 ohm)'); jp = h('Jumper (short test)');
ld = h(load_name); rs = h('Shunt 470 ohm'); is = h('I sensor');
va = h('VA sensor'); vb = h('VB sensor'); g = h('GND'); cf = h('Solver');
% supply + -> GPIO switch -> node VA -> load -> node VB -> current sensor -> shunt -> GND
% one ground symbol per return path keeps the diagram readable
for k = 2:4, add_block([FL 'Electrical Reference'], sprintf('%s/GND%d', s, k)); end
g2 = h('GND2'); g3 = h('GND3'); g4 = h('GND4');
C(sup.LConn(1), gp.LConn(1));          % + to switch top
C(gp.RConn(2), ld.LConn(1));           % switch bottom = node VA = load +
C(ld.RConn(1), is.LConn(1));           % load - = node VB
C(is.RConn(2), rs.LConn(1));
C(rs.RConn(1), g.LConn(1));
C(sup.RConn(1), g2.LConn(1));
C(jp.LConn(1), ld.LConn(1));           % jumper across the load
C(jp.RConn(2), ld.RConn(1));
C(va.LConn(1), ld.LConn(1)); C(va.RConn(2), g3.LConn(1));
C(vb.LConn(1), ld.RConn(1)); C(vb.RConn(2), g4.LConn(1));
C(cf.RConn(1), sup.RConn(1));
% control and measurement signals
add_line(s, 'GPIO/1', 'to PS 1/1'); C(h('to PS 1').RConn(1), gp.RConn(1));
add_line(s, 'Jumper/1', 'to PS 2/1'); C(h('to PS 2').RConn(1), jp.RConn(1));
C(va.RConn(1), h('VA').LConn(1)); C(vb.RConn(1), h('VB').LConn(1)); C(is.RConn(1), h('I').LConn(1));
add_line(s, 'VA/1', 'Mux/1'); add_line(s, 'VB/1', 'Mux/2');
add_line(s, 'Mux/1', 'VA VB to ADC/1'); add_line(s, 'I/1', 'True current/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function ac_channel(mdl, name, pos)
% Output: [V_PA4 V_PB0] (V)
FL  = 'fl_lib/Electrical/Electrical Elements/';
SRC = 'fl_lib/Electrical/Electrical Sources/';
SEN = 'fl_lib/Electrical/Electrical Sensors/';
P2S = sprintf('nesl_utility/PS-Simulink\nConverter');
CFG = sprintf('nesl_utility/Solver\nConfiguration');
s = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
delete_line(s, 'In1/1', 'Out1/1'); delete_block([s '/In1']); delete_block([s '/Out1']);
add_block('simulink/Sinks/Out1', [s '/PA4 PB0 to ADC']);
add_block([SRC 'DC Voltage Source'], [s '/Offset 1.65 V'], 'v0', '1.65');
add_block([SRC 'AC Voltage Source'], [s '/AO0 1.0 Vpk 60 Hz'], 'amp', '1.0', 'frequency', '60');
add_block([FL 'Resistor'], [s '/v path 2.2 kohm'], 'R', '2200');
add_block([FL 'Resistor'], [s '/i path 10 kohm'], 'R', '10e3');
add_block([FL 'Capacitor'], [s '/100 nF'], 'c', '100e-9');
add_block([FL 'Capacitor'], [s '/ADC pin 5 pF'], 'c', '5e-12');
add_block([SEN 'Voltage Sensor'], [s '/PA4 sensor']);
add_block([SEN 'Voltage Sensor'], [s '/PB0 sensor']);
add_block([FL 'Electrical Reference'], [s '/GND']);
add_block(CFG, [s '/Solver']);
add_block(P2S, [s '/PA4']); add_block(P2S, [s '/PB0']);
add_block('simulink/Signal Routing/Mux', [s '/Mux'], 'Inputs', '2');
h = @(b) get_param([s '/' b], 'PortHandles');
C = @(p1, p2) add_line(s, p1, p2, 'autorouting', 'smart');
dc = h('Offset 1.65 V'); ac = h('AO0 1.0 Vpk 60 Hz'); rv = h('v path 2.2 kohm'); ri = h('i path 10 kohm');
ci = h('100 nF'); cp = h('ADC pin 5 pF'); s4 = h('PA4 sensor'); s0 = h('PB0 sensor'); g = h('GND'); cf = h('Solver');
for k = 2:5, add_block([FL 'Electrical Reference'], sprintf('%s/GND%d', s, k)); end
gg = arrayfun(@(k) h(sprintf('GND%d', k)), 2:5);
C(dc.RConn(1), g.LConn(1));
C(dc.LConn(1), ac.RConn(1));
C(ac.LConn(1), rv.LConn(1)); C(ac.LConn(1), ri.LConn(1));
C(rv.RConn(1), cp.LConn(1)); C(cp.RConn(1), gg(1).LConn(1));
C(ri.RConn(1), ci.LConn(1)); C(ci.RConn(1), gg(2).LConn(1));
C(s4.LConn(1), rv.RConn(1)); C(s4.RConn(2), gg(3).LConn(1));
C(s0.LConn(1), ri.RConn(1)); C(s0.RConn(2), gg(4).LConn(1));
C(cf.RConn(1), dc.RConn(1));
C(s4.RConn(1), h('PA4').LConn(1)); C(s0.RConn(1), h('PB0').LConn(1));
add_line(s, 'PA4/1', 'Mux/1'); add_line(s, 'PB0/1', 'Mux/2'); add_line(s, 'Mux/1', 'PA4 PB0 to ADC/1');
Simulink.BlockDiagram.arrangeSystem(s);
end
