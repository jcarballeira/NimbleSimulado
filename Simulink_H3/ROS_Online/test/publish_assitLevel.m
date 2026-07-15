function publish_assitLevel(hipR, kneeR, ankleR, hipL, kneeL, ankleL)

global assistLevel_publisher assistLevel_msg

publish_vector6Joints_int32(assistLevel_publisher, assistLevel_msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)
