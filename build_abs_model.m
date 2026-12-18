function build_abs_model(ctrl_choice)
% BUILD_ABS_MODEL  Creates and opens the Simulink model abs_mcs.slx.
%   build_abs_model          -> manual switch starts on STATE FEEDBACK (pole placement / LQR)
%   build_abs_model('relay') -> manual switch starts on RELAY ABS
% Colours: orange = plant, yellow = sensors, cyan = observer, green = state-feedback controller,
%          pink = relay ABS, grey = logging.
if nargin < 1, ctrl_choice = 'sf'; end
evalin('base','abs_init_ws');                       % create workspace variables
mdl = 'abs_mcs';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);  open_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep','5e-4','StopTime','4', ...
    'InitFcn','abs_init_ws');

add = @(name,lib,pos,varargin) add_block(lib,[mdl '/' name],'Position',pos,varargin{:});
ln  = @(a,b) add_line(mdl,a,b,'autorouting','on');
SRC = 'simulink/Sources/'; MATH = 'simulink/Math Operations/'; CONT = 'simulink/Continuous/';
SIG = 'simulink/Signal Routing/'; SNK = 'simulink/Sinks/';

%% ---------------- plant (orange)
add('Road',[SRC 'Step'],[520 20 560 40],'Time','road_t','Before','1','After','2','BackgroundColor','orange');
add('MuxPlant',[SIG 'Mux'],[610 70 615 130],'Inputs','2');
add('Plant','simulink/User-Defined Functions/S-Function',[660 60 800 140], ...
    'FunctionName','abs_plant','Parameters','plant_par,road_tab','BackgroundColor','orange');
add('DemuxPlant',[SIG 'Demux'],[840 50 845 150],'Outputs','4');
add('Actuator',[CONT 'State-Space'],[450 90 550 130],'A','-1/tau_a','B','1/tau_a','C','1','D','0', ...
    'X0','Tb0','BackgroundColor','orange');
%% ---------------- sensors (yellow)
add('NoiseW',[SRC 'Band-Limited White Noise'],[880 10 940 40],'Cov','sig_w^2*1e-3','Ts','1e-3','Seed','[101]');
add('SumW',[MATH 'Sum'],[980 55 1010 85],'Inputs','++','BackgroundColor','yellow');
add('NoiseA',[SRC 'Band-Limited White Noise'],[880 190 940 220],'Cov','sig_a^2*1e-3','Ts','1e-3','Seed','[202]');
add('BiasA',[SRC 'Constant'],[880 235 940 255],'Value','bias_a');
add('SumA',[MATH 'Sum'],[980 140 1010 190],'Inputs','+++','BackgroundColor','yellow');
%% ---------------- observer (cyan)
add('IntV',[CONT 'Integrator'],[700 300 740 330],'InitialCondition','vinit','BackgroundColor','cyan');
add('MuxObs',[SIG 'Mux'],[780 340 785 400],'Inputs','3');
add('Obs',[CONT 'State-Space'],[830 340 940 400],'A','Ao','B','Bo','C','eye(2)','D','zeros(2,3)', ...
    'X0','[vinit*(1-lam0)/Rw; Tb0]','BackgroundColor','cyan');
add('DemuxObs',[SIG 'Demux'],[980 345 985 395],'Outputs','2');
%% ---------------- state-feedback controller (green)
add('GainWn',[MATH 'Gain'],[560 450 640 480],'Gain','(1-lam0)/Rw');
add('ConstTb0',[SRC 'Constant'],[560 520 620 540],'Value','Tb0');
add('SumDw',[MATH 'Sum'],[700 440 730 470],'Inputs','+-');
add('SumDT',[MATH 'Sum'],[700 510 730 540],'Inputs','+-');
add('IntZ',[CONT 'Integrator'],[770 440 810 470],'LimitOutput','on', ...
    'UpperSaturationLimit','zlim','LowerSaturationLimit','-zlim');
add('MuxK',[SIG 'Mux'],[850 460 855 540],'Inputs','3');
add('GainK',[MATH 'Gain'],[890 485 960 515],'Gain','K_sel','Multiplication','Matrix(K*u)','BackgroundColor','green');
add('SumU',[MATH 'Sum'],[1000 490 1030 520],'Inputs','+-');
add('SatU','simulink/Discontinuities/Saturation',[1070 490 1120 520],'UpperLimit','Tmax','LowerLimit','0');
%% ---------------- relay ABS (pink)
add('GainRy',[MATH 'Gain'],[560 620 620 650],'Gain','Rw');
add('DivLam',[MATH 'Product'],[680 615 710 660],'Inputs','*/');
add('ConstOne',[SRC 'Constant'],[680 575 710 595],'Value','1');
add('SumLam',[MATH 'Sum'],[760 600 790 650],'Inputs','+-');
add('ConstLam0',[SRC 'Constant'],[760 700 820 720],'Value','lam0');
add('SumE',[MATH 'Sum'],[860 620 890 650],'Inputs','+-');
add('RelayABS','simulink/Discontinuities/Relay',[930 620 990 650],'OnSwitchValue','relay_h', ...
    'OffSwitchValue','-relay_h','OnOutputValue','relay_lo','OffOutputValue','relay_hi','BackgroundColor','pink');
%% ---------------- selector
sw = '1'; if strcmpi(ctrl_choice,'relay'), sw = '0'; end
add('SwCtrl',[SIG 'Manual Switch'],[1180 545 1220 585],'sw',sw);
%% ---------------- logging (grey)
add('IntDist',[CONT 'Integrator'],[880 780 920 810],'InitialCondition','0');
add('GainRw',[MATH 'Gain'],[880 830 940 860],'Gain','Rw');
add('ErrV',[MATH 'Sum'],[1000 760 1030 790],'Inputs','+-');
add('ErrW',[MATH 'Sum'],[1000 810 1030 840],'Inputs','+-');
add('ErrT',[MATH 'Sum'],[1000 860 1030 890],'Inputs','+-');
add('MuxEst',[SIG 'Mux'],[1080 760 1085 890],'Inputs','3');
add('MuxSlip',[SIG 'Mux'],[1080 600 1085 680],'Inputs','3');
add('MuxSpd',[SIG 'Mux'],[1080 700 1085 750],'Inputs','3');
add('MuxTrq',[SIG 'Mux'],[1280 545 1285 585],'Inputs','2');
add('MuxLog',[SIG 'Mux'],[1180 650 1185 760],'Inputs','8');
add('ScopeSlip',[SNK 'Scope'],[1160 600 1200 640]);
add('ScopeSpeed',[SNK 'Scope'],[1160 700 1200 740]);
add('ScopeTorque',[SNK 'Scope'],[1330 545 1370 585]);
add('ScopeEst',[SNK 'Scope'],[1160 790 1200 830]);
add('ToWS',[SNK 'To Workspace'],[1260 690 1340 720],'VariableName','abs_log','SaveFormat','Array', ...
    'MaxDataPoints','inf','BackgroundColor','lightBlue');
add('CmpStop','simulink/Logic and Bit Operations/Compare To Constant',[1000 20 1060 50],'relop','<','const','vhand');
add('StopSim',[SNK 'Stop Simulation'],[1100 20 1140 50]);

%% ---------------- wires
ln('SwCtrl/1','Actuator/1');   ln('Actuator/1','MuxPlant/1');  ln('Road/1','MuxPlant/2');
ln('MuxPlant/1','Plant/1');    ln('Plant/1','DemuxPlant/1');
% sensors
ln('DemuxPlant/2','SumW/1');   ln('NoiseW/1','SumW/2');
ln('DemuxPlant/4','SumA/1');   ln('NoiseA/1','SumA/2');         ln('BiasA/1','SumA/3');
% observer
ln('SumA/1','IntV/1');
ln('SumA/1','MuxObs/1');       ln('SwCtrl/1','MuxObs/2');        ln('SumW/1','MuxObs/3');
ln('MuxObs/1','Obs/1');        ln('Obs/1','DemuxObs/1');
% state-feedback controller
ln('IntV/1','GainWn/1');
ln('DemuxObs/1','SumDw/1');    ln('GainWn/1','SumDw/2');
ln('DemuxObs/2','SumDT/1');    ln('ConstTb0/1','SumDT/2');
ln('SumDw/1','IntZ/1');
ln('SumDw/1','MuxK/1');        ln('SumDT/1','MuxK/2');           ln('IntZ/1','MuxK/3');
ln('MuxK/1','GainK/1');
ln('ConstTb0/1','SumU/1');     ln('GainK/1','SumU/2');
ln('SumU/1','SatU/1');         ln('SatU/1','SwCtrl/1');
% relay ABS
ln('SumW/1','GainRy/1');       ln('GainRy/1','DivLam/1');        ln('IntV/1','DivLam/2');
ln('ConstOne/1','SumLam/1');   ln('DivLam/1','SumLam/2');
ln('SumLam/1','SumE/1');       ln('ConstLam0/1','SumE/2');
ln('SumE/1','RelayABS/1');     ln('RelayABS/1','SwCtrl/2');
% logging / scopes
ln('DemuxPlant/1','IntDist/1'); ln('DemuxPlant/2','GainRw/1');
ln('IntV/1','ErrV/1');          ln('DemuxPlant/1','ErrV/2');
ln('DemuxObs/1','ErrW/1');      ln('DemuxPlant/2','ErrW/2');
ln('DemuxObs/2','ErrT/1');      ln('Actuator/1','ErrT/2');
ln('ErrV/1','MuxEst/1');        ln('ErrW/1','MuxEst/2');          ln('ErrT/1','MuxEst/3');
ln('MuxEst/1','ScopeEst/1');
ln('DemuxPlant/3','MuxSlip/1'); ln('SumLam/1','MuxSlip/2');      ln('ConstLam0/1','MuxSlip/3');
ln('MuxSlip/1','ScopeSlip/1');
ln('DemuxPlant/1','MuxSpd/1');  ln('IntV/1','MuxSpd/2');         ln('GainRw/1','MuxSpd/3');
ln('MuxSpd/1','ScopeSpeed/1');
ln('SwCtrl/1','MuxTrq/1');      ln('Actuator/1','MuxTrq/2');      ln('MuxTrq/1','ScopeTorque/1');
ln('DemuxPlant/1','MuxLog/1');  ln('DemuxPlant/2','MuxLog/2');    ln('DemuxPlant/3','MuxLog/3');
ln('Actuator/1','MuxLog/4');    ln('SwCtrl/1','MuxLog/5');        ln('IntV/1','MuxLog/6');
ln('SumLam/1','MuxLog/7');      ln('IntDist/1','MuxLog/8');       ln('MuxLog/1','ToWS/1');
ln('DemuxPlant/1','CmpStop/1'); ln('CmpStop/1','StopSim/1');

save_system(mdl);
fprintf(['\nModel abs_mcs created.\n' ...
 '  Manual Switch (right side): double-click to flip  state feedback <-> relay ABS.\n' ...
 '  Pick the gain set before running:  K_sel = K_pp;  or  K_sel = K_lqr;  (default LQR)\n' ...
 '  Scenarios (set in the command window before pressing Run):\n' ...
 '     road_t = 0.8;      %% dry -> wet at t = 0.8 s\n' ...
 '     load_scale = 1.2;  %% +20%% wheel load\n' ...
 '     lam_init = 0.6;    %% ABS starts far from the target slip\n' ...
 '  After a run, abs_log columns = [v w slip Tb Tcmd v_hat slip_hat distance]; time is tout.\n']);
end
