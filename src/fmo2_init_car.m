function fmo2_init_car(mdl,folder)
% Initial motion of the working copy. Stock suspension preload and body height.
speed=10; wheel=speed/0.304;
for file={'PassVeh14DOF','Driveline'}
    n=file{1};
    load_system(fullfile(folder,[n '.slx']));
    assert(strcmpi(get_param(n,'FileName'),fullfile(folder,[n '.slx'])));
end
for name={mdl,'PassVeh14DOF'}
    w=get_param(name{1},'ModelWorkspace');
    veh=w.getVariable('VEH');
    veh.InitialLongPosition=0;veh.InitialLatPosition=0.25;
    veh.InitialLongVel=speed;veh.InitialLatVel=0;
    veh.InitialYawAngle=0;veh.InitialYawRate=0;
    w.assignin('VEH',veh);
end
block='PassVeh14DOF/Wheels and Tires/VDBS/Tires/MF Tires Vector/Combined Slip Wheel 2DOF';
set_param(block,'omegao',num2str(wheel,17));
diff='Driveline/Driveline Model/Rear Wheel Drive Active Differential/Active Differential';
% In the supplied active differential, port velocities are the negatives
% of the two internal axle states (Superposition/y/Unary Minus1).
set_param(diff,'omegaw1o',num2str(-wheel,17),'omegaw2o',num2str(-wheel,17));
trans='Driveline/Transmission/Ideal/Ideal Fixed Gear Transmission';
% Initialise *measured* engine speed consistently with the second gear.
tr=get_param('Driveline','ModelWorkspace');
spec=tr.getVariable('Trans');
spin=wheel*spec.FinalDrive*spec.GearRatios(spec.GearNums==2);
set_param(trans,'G_o','2','omega_o',num2str(spin,17),'omegaN_o','100');
save_system('PassVeh14DOF');
save_system('Driveline');
end
