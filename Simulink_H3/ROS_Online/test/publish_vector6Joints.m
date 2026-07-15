function publish_vector6Joints_single(publisher, msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)

msg.data=[single(hipR), single(kneeR), single(ankleR), single(hipL), single(kneeL), single(ankleL)];

send(publisher,msg)