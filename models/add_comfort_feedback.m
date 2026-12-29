function add_comfort_feedback(mdl,g)
%ADD_COMFORT_FEEDBACK Add sampled nonlinear corrections to a fresh model.
% P2 review draft. Validate with validate_lqr_comfort and validate_simulink_lqr(true).
ws = get_param(mdl,'ModelWorkspace');
assignin(ws,'guard',g);
b = @(name) [mdl '/' name];
wire = @(a,z) add_line(mdl,a,z,'autorouting','on');
gain = @(name,value,pos) add_block('simulink/Math Operations/Gain',b(name), ...
    'Gain',value,'Multiplication','Matrix(K*u)','Position',pos);
sumBlock = @(name,signs,pos) add_block('simulink/Math Operations/Sum',b(name), ...
    'Inputs',signs,'Position',pos);
gain('Tyre signal','guard.state+[0 0 guard.change 0]',[580 35 675 65]);
gain('Trend memory','[0 0 guard.change 0]',[580 100 675 130]);
add_block('simulink/Discrete/Unit Delay',b('Last sample'), ...
    'SampleTime','lqrTs','InitialCondition','0','Position',[715 100 775 130]);
sumBlock('Signal','+-',[810 40 840 85]);
add_block('simulink/Discontinuities/Dead Zone',b('Load band'), ...
    'LowerValue','-guard.threshold','UpperValue','guard.threshold','Position',[885 45 940 75]);
add_block('simulink/Discontinuities/Saturation',b('Positive part'), ...
    'LowerLimit','0','UpperLimit','inf','Position',[975 20 1035 50]);
gain('Positive weight','1-guard.reverse',[1080 20 1150 50]);
gain('Reverse weight','guard.reverse',[1080 90 1150 120]);
gain('Projected travel','[1 guard.lookahead 0 -guard.lookahead]',[580 -95 690 -65]);
add_block('simulink/Discontinuities/Dead Zone',b('Travel band'), ...
    'LowerValue','-guard.knee','UpperValue','guard.knee','Position',[755 -95 825 -65]);
gain('Stop stiffness','guard.stiffness',[880 -95 970 -65]);
sumBlock('Comfort force','+++-',[1220 -40 1250 80]);
wire('Sample States/1','Tyre signal/1');
wire('Sample States/1','Trend memory/1');
wire('Trend memory/1','Last sample/1');
wire('Tyre signal/1','Signal/1');
wire('Last sample/1','Signal/2');
wire('Signal/1','Load band/1');
wire('Load band/1','Positive part/1');
wire('Positive part/1','Positive weight/1');
wire('Load band/1','Reverse weight/1');
wire('Sample States/1','Projected travel/1');
wire('Projected travel/1','Travel band/1');
wire('Travel band/1','Stop stiffness/1');
wire('LQR Feedback/1','Comfort force/1');
wire('Positive weight/1','Comfort force/2');
wire('Reverse weight/1','Comfort force/3');
wire('Stop stiffness/1','Comfort force/4');
wire('Comfort force/1','Force Limit/1');
end
