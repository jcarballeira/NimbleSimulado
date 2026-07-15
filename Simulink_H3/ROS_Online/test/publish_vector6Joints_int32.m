function publish_vector6Joints_single(publisher, msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)

msg.data=[int32(hipR), int32(kneeR), int32(ankleR), int32(hipL), int32(kneeL), int32(ankleL)];

send(publisher,msg)