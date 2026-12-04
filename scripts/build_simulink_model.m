%% Programmatically Build Simulink Model: quadrotor_control_sim.slx
% Run this script in MATLAB (with Simulink installed) to generate the
% closed-loop Simulink block diagram connecting Reference, Controller,
% NLESO Observer, and 6-DOF Quadrotor Plant.

modelName = 'quadrotor_control_sim';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist([modelName '.slx'], 'file')
    delete([modelName '.slx']);
end

new_system(modelName);
open_system(modelName);

set_param(modelName, 'Solver', 'ode4', 'FixedStep', '0.005', 'StopTime', '10.0');

% Add core subsystems / blocks
add_block('simulink/Sources/Clock',          [modelName '/Clock'],      'Position', [40,  110,  80,  140]);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Reference'],  'Position', [140, 95,  260, 155]);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Controller'], 'Position', [330, 95,  460, 165]);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/NLESO'],      'Position', [330, 220, 460, 285]);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Plant_6DOF'], 'Position', [530, 95,  660, 165]);
add_block('simulink/Continuous/Integrator',  [modelName '/State_Int'],  'Position', [710, 110, 750, 150]);
set_param([modelName '/State_Int'], 'InitialCondition', 'zeros(12,1)');
add_block('simulink/Sinks/Scope',            [modelName '/Pos_Scope'],  'Position', [820, 110, 860, 150]);

% Connect main closed-loop signal lines
add_line(modelName, 'Clock/1',      'Reference/1');
add_line(modelName, 'Reference/1',  'Controller/1');
add_line(modelName, 'Controller/1', 'Plant_6DOF/1');
add_line(modelName, 'Plant_6DOF/1', 'State_Int/1');
add_line(modelName, 'State_Int/1',  'Pos_Scope/1');
add_line(modelName, 'State_Int/1',  'Controller/2', 'autorouting', 'on');
add_line(modelName, 'State_Int/1',  'NLESO/1',      'autorouting', 'on');
add_line(modelName, 'NLESO/1',      'Controller/3', 'autorouting', 'on');

save_system(modelName);
fprintf('Generated %s.slx successfully.\n', modelName);
