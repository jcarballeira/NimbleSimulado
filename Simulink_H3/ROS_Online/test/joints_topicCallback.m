function joints_topicCallback(message)

disp(['Positions: ', num2str(message.position(1)), ' y ', num2str(message.position(end)), '. Vel: ', num2str(message.velocity(1)), ' y ', num2str(message.velocity(end)), '. Effort: ', num2str(message.effort(1)), ' y ', num2str(message.effort(end)), '.'])
end