function gauges_topicCallback(message)

disp(['Gauges: ', num2str(message.data(1)), ', ', num2str(message.data(2)), ', ', num2str(message.data(3)), ', ', num2str(message.data(4)), ', ', num2str(message.data(5)), ', ', num2str(message.data(6)), '.']);