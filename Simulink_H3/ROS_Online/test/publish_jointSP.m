function publish_jointSP(hipR, kneeR, ankleR, hipL, kneeL, ankleL)

global jointsSP_publisher jointsSP_msg

 publish_vector6Joints_jointState(jointsSP_publisher, jointsSP_msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)