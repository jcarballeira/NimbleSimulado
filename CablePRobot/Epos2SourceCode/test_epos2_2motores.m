% test of EPOS2 class

% create motor
Motor1 = Epos2(1);
Motor2 = Epos2(2);
Motor3=Epos2(4);
Motor4=Epos2(8);
% Check error
if (Motor1.IsInErrorState)
    Motor1.ClearErrorState;
end
if (Motor2.IsInErrorState)
    Motor2.ClearErrorState;
end
if (Motor3.IsInErrorState)
    Motor3.ClearErrorState;
end
if (Motor4.IsInErrorState)
    Motor4.ClearErrorState;
end
% enable motor
Motor1.EnableNode;
Motor2.EnableNode;
Motor3.EnableNode;
Motor4.EnableNode;

% Change to Home Mode
%Motor1.SetOperationMode( OperationModes.HommingMode );º

% Home to actual position
%Motor1.SetHommingMethod( HommingMethods.ActualPosition );

% Perform Home
%Motor1.DoHomming;

% Change to Profile Position
Motor1.SetOperationMode( OperationModes.ProfilePositionMode );
Motor2.SetOperationMode( OperationModes.ProfilePositionMode );
Motor3.SetOperationMode( OperationModes.ProfilePositionMode );
Motor4.SetOperationMode( OperationModes.ProfilePositionMode );
% Move to 132000 pulses, with 3000 rpm in velocity and 4000 rpm/s in acc
Motor1.MotionInPosition( 40000, 3000, 4000 );
Motor2.MotionInPosition( 40000, 3000, 4000 );
Motor3.MotionInPosition( 40000, 3000, 4000 );
Motor4.MotionInPosition( 40000, 3000, 4000 );
% Wait a maximum of 10 seconds until motion done
Motor1.WaitUntilDone( 10000 );
Motor2.WaitUntilDone( 10000 );
Motor3.WaitUntilDone( 10000 );
Motor4.WaitUntilDone( 10000 );

% Display actual position
msg = sprintf('Actual Motor Position is: %i', Motor1.ActualPosition );
disp( msg );
msg = sprintf('Actual Motor Position is: %i', Motor2.ActualPosition );
disp( msg );
msg = sprintf('Actual Motor Position is: %i', Motor3.ActualPosition );
disp( msg );
msg = sprintf('Actual Motor Position is: %i', Motor4.ActualPosition );
disp( msg );
% Ok
disp('All done ... bye');

% destroy motor
delete(Motor1)
delete(Motor2)
delete(Motor3)
delete(Motor4)
% clear variable
clear Motor1 Motor2 Motor3 Motor4;
