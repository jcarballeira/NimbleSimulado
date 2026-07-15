function publish_1data_int32(publisher, msg, data)

msg.data=[int32(data)];

send(publisher,msg)