function splines=createRefTrajectories(speed,bodyheight)

%   Function to create reference trajectories for hip abduction, hip
%   flexion, knee flexion and ankle flexion.
 
%   createRefTrajectories(speed,bodyheight);      (with speed in kph and body height in m)
%   returns the piece wise (5th order) quibic spline for the different joints.
%
%   The splines are based on predicted key events.
%   These key events are obtained by regression equations, which are stored in regEq.mat
%   Between each consecutive pair of key-events a piece-wise quintic spline is fitted.
%   Each spline is based on 6 constrains (initial and final position,
%   velocity and acceleration).
%
%  For a detailed description of this method see "SPEED-DEPENDENT REFERENCE
%  JOINT TRAJECTORY GENERATION FOR ROBOTIC GAIT SUPPORT" (including the
%  supplementary material)
%
%   For example:
%   splines=createRefTrajectories(3,1.75);
%   Returns the joint trajectories for a subject of 1.75m, walking at 3 kph.
%   The generates splines are presented in a structure format.

%   splines.hipAbduction.ySpline:       [1x1001 double]  -> Reconstructed angular trajectories for the hip abduction
%   splines.hipAbduction.dySpline:      [1x1001 double]  -> Reconstructed angular velocities for the hip abduction
%   splines.hipAbduction.d2ydx2Spline:  [1x1001 double]  -> Reconstructed angular accelerations for the hip abduction
%   splines.hipAbduction.xSpline:       [1x1001 double]  -> Corresponding % of the gait cycle (x-axis)

%   splines.hipAbduction.keyEvents.x    [1X6 double]     -> % of the gait cycle of the key events              
%   splines.hipAbduction.keyEvents.y    [1X6 double]     -> joint angle of the key events   
%   splines.hipAbduction.keyEvents.x    [1X6 double]     -> joint angular velocity of the key events    
%   splines.hipAbduction.keyEvents.x    [1X6 double]     -> joint angular acceleration of the key events 

%   Written by: Bram Koopman
%   Revision: 1.1
%   Date 11-10-2013

%Check number of inputs arguments and use default values in case no input
%arguments are provided
if nargin==0
    speed=2.5;
    bodyheight=1.74;
    warndlg(sprintf('No speed and body height were provided as input arguments\nTrajectories are calculated for person of 1.74 m walking at 2.5 km/h'))
elseif nargin==1
    error('Please specify a walking speed and body height as input arguments')
end

%Check whether input speed and body height are within the allowed range
if speed<0.5 || speed>5
    error('Generated trajectories outside the range of 0.5-5 km/h are not validated')
end
if bodyheight<1.5 || bodyheight>1.90
    error('Generated trajectories outside the range of 1.5-1.90 m are not validated')
end

load('regEq');
jointCell={'hipAbduction','hipFlexion','kneeFlexion','ankleFlexion'};

warning('off','MATLAB:nearlySingularMatrix')
for iJoint=1:4;
    clear x y dydx d2ydx2 coef
    
    joint=jointCell{iJoint};
    
    %% get x,y, dydx and d2ydx parameters of the 6 key evenx(i)
    x=regEq.(joint).x*[1 speed speed^2 bodyheight]'; x=round((x*100))/100;
    y=regEq.(joint).y*[1 speed speed^2 bodyheight]';
    dydx=regEq.(joint).dydx*[1 speed speed^2 bodyheight]';
    d2ydx2=regEq.(joint).d2ydx2*[1 speed speed^2 bodyheight]';
    
    %% remove second key evenx(i) for hip flexion below 3.5 kph, see table 2
    if speed<3.5 && strcmp(joint,'hipFlexion')
        x(2)=[];y(2)=[];dydx(2)=[];d2ydx2(2)=[];
    end
    
    %% continuity condition, to ensure continuity of the spline we define the angle, velocity and acceleration at the end of the sixth last spline to be equal to the start of the first spline
    x(end+1)=101; %#ok<*AGROW>
    y(end+1)=y(1);
    dydx(end+1)=dydx(1);
    d2ydx2(end+1)=d2ydx2(1);
    
    %% define coeffiecient of piecewise quibic spline
    for i=1:length(x)-1;
        A=...
            [1   x(i)     x(i)^2    x(i)^3      x(i)^4      x(i)^5;...
            0    1        2*x(i)    3*x(i)^2    4*x(i)^3    5*x(i)^4;...
            0    0        2         6*x(i)      12*x(i)^2   20*x(i)^3;...
            1    x(i+1)   x(i+1)^2  x(i+1)^3    x(i+1)^4    x(i+1)^5;...
            0    1        2*x(i+1)  3*x(i+1)^2  4*x(i+1)^3  5*x(i+1)^4;...
            0    0        2         6*x(i+1)    12*x(i+1)^2 20*x(i+1)^3];
        
        S=[y(i) dydx(i) d2ydx2(i) y(i+1) dydx(i+1) d2ydx2(i+1)]';
        coef(:,i)=A\S;
    end
    
    %% define splines and first and second derivaties
    index=1;
    for ti=1:0.1:101;
        for i=1:length(x)-1; c(i)= x(i) <= ti && ti<= x(i+1);end ;interval=find(c,1);
        splines.(joint).ySpline(index)=  [1 ti ti^2 ti^3    ti^4    ti^5]*coef(:,interval);
        splines.(joint).dySpline(index)= [0 1  2*ti 3*ti^2  4*ti^3  5*ti^4]*coef(:,interval);
        splines.(joint).d2ydx2Spline(index)=[0 0  2    6*ti    12*ti^2 20*ti^3]*coef(:,interval);
        splines.(joint).xSpline(index)=ti;
        index=index+1;
    end
    splines.(joint).keyEvents.x=x;
    splines.(joint).keyEvents.y=y;
    splines.(joint).keyEvents.dydx=dydx;
    splines.(joint).keyEvents.d2ydx2=d2ydx2;
    
    %% plot trajectories
    figure(99);
    subplot(2,2,iJoint);
    set(gcf,'name',sprintf('joint trajectories at %G kph, for a subject of %G m',speed,bodyheight))
    plot(splines.(joint).xSpline,splines.(joint).ySpline,'k','linewidth',3);
    hold on;
    plot(x,y,'or','markerfacecolor','r');title(joint);
    xlabel('gait cycle [%]');
    ylabel('angle [deg]');
    xlim([0 100])
    if iJoint==1;legend({'angular trajectory','key event'},'Location','NorthWest');end
    
end
warning('on','MATLAB:nearlySingularMatrix')

