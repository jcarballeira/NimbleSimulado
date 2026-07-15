function publish_vector6Joints_jointState(publisher, msg, hipR, kneeR, ankleR, hipL, kneeL, ankleL)

msg.position=[double(hipR), double(kneeR), double(ankleR), double(hipL), double(kneeL), double(ankleL)];
msg.name={'hipR', 'kneeR', 'ankleR', 'hipL', 'kneeL', 'ankleL'};

send(publisher,msg)