function fmo2_loop(top,pos)
% Keep the original 20 Hz controller block and delay, independent of the car.
p=[top '/MPC'];
add_block('built-in/SubSystem',p,'Position',pos,'BackgroundColor','lightBlue');
s=fmo_library('User-Defined Functions','Level-2 MATLAB S-Function');
add_block('built-in/Inport',[p '/State'],'Position',[30 142 60 158],'PortDimensions','7','SampleTime','0.05');
add_block(s,[p '/Preview'],'FunctionName','fmo_ref_sfun','Position',[65 190 202 234]);
add_block(s,[p '/Controller'],'FunctionName','fmo_controller_sfun','Position',[310 60 505 300],'BackgroundColor','lightBlue');
add_block('built-in/UnitDelay',[p '/Warm start'],'SampleTime','0.05','InitialCondition','0', ...
    'Orientation','left','Position',[366 342 450 382],'BackgroundColor','yellow');
add_block('built-in/Outport',[p '/Request'],'Position',[720 92 750 108]);
add_block('built-in/Mux',[p '/Frame'],'Inputs','4','Position',[620 203 624 387]);
add_block('simulink/Sinks/To Workspace',[p '/Monitor'],'VariableName','fmoLog', ...
    'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','0.05', ...
    'Decimation','1','Position',[694 275 810 313]);
join('State/1','Controller/1');
join('Preview/1','Controller/2');
join('Warm start/1','Controller/3');
join('Controller/2','Warm start/1');
join('Controller/1','Request/1');
join('State/1','Frame/1');
join('Preview/1','Frame/2');
join('Controller/1','Frame/3');
join('Controller/3','Frame/4');
join('Frame/1','Monitor/1');
    function join(a,b)
        add_line(p,a,b,'autorouting','on');
    end
end
