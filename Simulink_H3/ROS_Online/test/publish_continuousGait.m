function publish_jointSP(numSteps, secondsStep)

global jointsSP_publisher jointsSP_msg


load('angSpline.mat');
hip=interp1([1:length(splines.hipFlexion.ySpline)], splines.hipFlexion.ySpline, linspace(1, length(splines.hipFlexion.ySpline), 51));
knee=interp1([1:length(splines.kneeFlexion.ySpline)], splines.kneeFlexion.ySpline, linspace(1, length(splines.kneeFlexion.ySpline), 51));
ankle=interp1([1:length(splines.ankleFlexion.ySpline)], splines.ankleFlexion.ySpline, linspace(1, length(splines.ankleFlexion.ySpline), 51));

numPoints=length(hip)-1;
timeWait=secondsStep/numPoints; %Seconds

%First SP
id_point=1;
id_point2=id_point+numPoints/2;
publish_jointSP(hip(id_point), knee(id_point), ankle(id_point), hip(id_point2), knee(id_point2), ankle(id_point2));
pause(3) %Espera 3 segundos

for id_step=1:numSteps
    for id_point=1:numPoints
        id_point2=id_point+numPoints/2;
        if id_point2>numPoints
            id_point2=id_point2-numPoints;
        end

        publish_jointSP(hip(id_point), knee(id_point), ankle(id_point), hip(id_point2), knee(id_point2), ankle(id_point2));
        pause(0.01)
    end
end