function FSR_topicCallback(message)

disp(['FSRs: ', num2str(message.data(1)), ', ', num2str(message.data(2)), ', ', num2str(message.data(3)), ', ', num2str(message.data(4)), '.']);