clear
clc

global assistLevel_publisher assistLevel_msg
global controlMode_publisher controlMode_msg
global executionMode_publisher executionMode_msg
global jointsSP_publisher jointsSP_msg

%% Test Node to publish all topics
testNode = ros2node("/testNode");

%Niveles de asistencia
assistLevel_publisher = ros2publisher(testNode,"/assistLevel", "std_msgs/Int32MultiArray");
assistLevel_msg = ros2message(assistLevel_publisher);

%Control mode - control individual de cada articulación
controlMode_publisher = ros2publisher(testNode,"/controlMode", "std_msgs/Int32MultiArray");
controlMode_msg = ros2message(controlMode_publisher);

%Execution mode - modo de funcionamiento del H3 al completo
executionMode_publisher = ros2publisher(testNode,"/executionMode", "std_msgs/Int32");
executionMode_msg = ros2message(executionMode_publisher);

%Joints SP - Set Point para comandar las articulaciones en cada ejecución
jointsSP_publisher = ros2publisher(testNode,"/jointsSP", "sensor_msgs/JointState");
jointsSP_msg = ros2message(jointsSP_publisher);

%% Test Node to be subscribed to simulink generated topics
readerNode = ros2node("/readerNode");

%Suscrito a la info de los FSRs
% infoSubscriber_FSR = ros2subscriber(readerNode,"/FSR","std_msgs/ByteMultiArray",@FSR_topicCallback);

%Suscrito a la info de los FSRs
% infoSubscriber_torque = ros2subscriber(readerNode,"/torqueInteraction","std_msgs/Float32MultiArray", @gauges_topicCallback);

%Suscrito a la info de las articulaciones
% infoSubscriber_jointState = ros2subscriber(readerNode,"/joints_state","sensor_msgs/JointState", @joints_topicCallback);