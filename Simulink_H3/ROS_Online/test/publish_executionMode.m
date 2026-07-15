function publish_executionMode (executionMode)

global executionMode_publisher executionMode_msg

publish_1data_int32(executionMode_publisher, executionMode_msg, executionMode)