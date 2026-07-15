function publish_controlMode(hipR, kneeR, ankleR, hipL, kneeL, ankleL)

global controlMode_publisher controlMode_msg


publish_vector6Joints_int32(controlMode_publisher, controlMode_msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)
