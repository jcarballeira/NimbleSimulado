#include "h3_can_to_ros/h3_can_to_ros_node.hpp"

H3CanToRosNode::H3CanToRosNode() : Node("h3_can_to_ros_node")
{
    //Port name for the CAN communication
    this->declare_parameter<std::string>("port_name", "can0");

    //Port name for the CAN communication
    std::string port_name_str;
    this->get_parameter("port_name", port_name_str);

    //Copy str port name in char variable
    std::strncpy(port_name, port_name_str.c_str(), sizeof(port_name) - 1);
    port_name[sizeof(port_name) - 1] = '\0'; // Ensure null-termination
    
    publisher_jointsState = this->create_publisher<sensor_msgs::msg::JointState>("joints_state", 10);
    publisher_torqueInteraction = this->create_publisher<std_msgs::msg::Float32MultiArray>("torqueInteraction", 10);
    publisher_FSR = this->create_publisher<std_msgs::msg::ByteMultiArray>("FSR", 10);

    subscription_executionMode = this->create_subscription<std_msgs::msg::Int32>(
        "executionMode", 10,
        std::bind(&H3CanToRosNode::subscription_executionMode_callback, this, std::placeholders::_1));
    subscription_pelvisSP = this->create_subscription<sensor_msgs::msg::JointState>(
        "pelvisSP", 10,
        std::bind(&H3CanToRosNode::subscription_pelvisSP_callback, this, std::placeholders::_1));
    subscription_jointSP = this->create_subscription<sensor_msgs::msg::JointState>(
        "jointsSP", 10,
        std::bind(&H3CanToRosNode::subscription_jointSP_callback, this, std::placeholders::_1));
    subscription_assistLevel = this->create_subscription<std_msgs::msg::Int32MultiArray>(
        "assistLevel", 10,
        std::bind(&H3CanToRosNode::subscription_assistLevel_callback, this, std::placeholders::_1));
    subscription_controlMode = this->create_subscription<std_msgs::msg::Int32MultiArray>(
        "controlMode", 10,
        std::bind(&H3CanToRosNode::subscription_controlMode_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&H3CanToRosNode::timer_callback, this));

    // Initialize CAN communication
    if (!h3_can_utils::setup_can_socket(port_name))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to set up CAN socket.");
    }

    // Create continuous reading thread
    read_thread_ = std::thread(&H3CanToRosNode::read_can_continuously, this);
}

// Method to delete the created thread and close CAN communication
H3CanToRosNode::~H3CanToRosNode()
{
    // Join thread
    if (read_thread_.joinable())
    {
        read_thread_.join();
    }

    // Close CAN socket
    h3_can_utils::close_can_communication();
}

// Method to read incoming CAN messages continuously
void H3CanToRosNode::read_can_continuously()
{
    struct can_frame frame;
    while (rclcpp::ok())
    {
        auto start_time = std::chrono::high_resolution_clock::now();
        // The frame is received and its ID checked
        if (h3_can_utils::read_can(frame))
        {
            int16_t type_change = 0;
            switch (frame.can_id)
            {
            case 49:
                RCLCPP_INFO(this->get_logger(), "WARNING");
                break;
            case 50:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Right_Hip_Angle_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Right_Knee_Angle_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Right_Ankle_Angle_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 51:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Left_Hip_Angle_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Left_Knee_Angle_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Left_Ankle_Angle_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 52:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Right_Hip_Vel_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Right_Knee_Vel_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Right_Ankle_Vel_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 53:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Left_Hip_Vel_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Left_Knee_Vel_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Left_Ankle_Vel_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 54:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Right_Hip_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Right_Knee_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Right_Ankle_Torque_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 55:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Left_Hip_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Left_Knee_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Left_Ankle_Torque_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 56:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Right_Hip_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Right_Knee_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Right_Ankle_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 57:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = (frame.data[0] | (frame.data[1] << 8));
                Left_Hip_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[2] | (frame.data[3] << 8));
                Left_Knee_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                type_change = (frame.data[4] | (frame.data[5] << 8));
                Left_Ankle_Motor_Torque_ = static_cast<double>(type_change) * 0.1;
                read_mutex.unlock();
                break;
            case 58:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = frame.data[0];
                Right_Heel_ = static_cast<double>(type_change);
                type_change = frame.data[1];
                Right_Toe_ = static_cast<double>(type_change);
                type_change = frame.data[2];
                Left_Heel_ = static_cast<double>(type_change);
                type_change = frame.data[3];
                Left_Toe_ = static_cast<double>(type_change);
                type_change = frame.data[4];
                Battery_Volt_ = (static_cast<double>(type_change)) * 0.1;
                type_change = frame.data[5];
                Trigger_Input_ = static_cast<double>(type_change);
                read_mutex.unlock();
                break;
            case 59:
                // The data is transformed from signed int to double and stored in variables
                read_mutex.lock();
                type_change = frame.data[0];
                Exo_State_ = static_cast<double>(type_change);
                type_change = frame.data[1];
                Command_App_State_ = static_cast<double>(type_change);
                type_change = frame.data[2];
                Capture_Counter_ = static_cast<double>(type_change);
                type_change = frame.data[3];
                Run_Time_Min_ = static_cast<double>(type_change);
                type_change = frame.data[4];
                Run_Time_Sec_ = static_cast<double>(type_change);
                type_change = frame.data[5];
                Run_Time_Centi_Sec_ = static_cast<double>(type_change);
                read_mutex.unlock();
                break;
            }
        }
        // std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Ajusta el intervalo según sea necesario

        // Time meassurements
        auto end_time = std::chrono::high_resolution_clock::now();
        auto read_time = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
        // RCLCPP_INFO(this->get_logger(), "Read time: %ld us", read_time);
    }
}

// Subscription callbacks to store the incoming ROS2 messages
void H3CanToRosNode::subscription_executionMode_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
    executionMode_ = msg->data;
}

void H3CanToRosNode::subscription_pelvisSP_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // sensor_msgs::msg::JointState has a name and four arrays, take only the position one
    pelvisSP_ = msg->position;
}

void H3CanToRosNode::subscription_jointSP_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // sensor_msgs::msg::JointState has a name and four arrays, take only the position one
    jointSP_ = msg->position;
}

void H3CanToRosNode::subscription_assistLevel_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
    assistanceLevel_ = msg->data;
}

void H3CanToRosNode::subscription_controlMode_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
    controlMode_ = msg->data;
}


//Callback for timer control loop
void H3CanToRosNode::timer_callback()
{
    auto start_time = std::chrono::high_resolution_clock::now();
    auto message_jointsState = sensor_msgs::msg::JointState();
    auto message_torqueInteraction = std_msgs::msg::Float32MultiArray();
    auto message_FSR = std_msgs::msg::ByteMultiArray();

    message_jointsState.position.resize(6);
    message_jointsState.velocity.resize(6);
    message_jointsState.effort.resize(6);

    message_torqueInteraction.data.resize(6);
    message_FSR.data.resize(4);

    // Prepare all variables in messages to publish them
    read_mutex.lock();

    message_jointsState.position[0] = Right_Hip_Angle_;
    message_jointsState.position[1] = Right_Knee_Angle_;
    message_jointsState.position[2] = Right_Ankle_Angle_;
    message_jointsState.position[3] = Left_Hip_Angle_;
    message_jointsState.position[4] = Left_Knee_Angle_;
    message_jointsState.position[5] = Left_Ankle_Angle_;

    message_jointsState.velocity[0] = Right_Hip_Vel_;
    message_jointsState.velocity[1] = Right_Knee_Vel_;
    message_jointsState.velocity[2] = Right_Ankle_Vel_;
    message_jointsState.velocity[3] = Left_Hip_Vel_;
    message_jointsState.velocity[4] = Left_Knee_Vel_;
    message_jointsState.velocity[5] = Left_Ankle_Vel_;

    message_jointsState.effort[0] = Right_Hip_Motor_Torque_;
    message_jointsState.effort[1] = Right_Knee_Motor_Torque_;
    message_jointsState.effort[2] = Right_Ankle_Motor_Torque_;
    message_jointsState.effort[3] = Left_Hip_Motor_Torque_;
    message_jointsState.effort[4] = Left_Knee_Motor_Torque_;
    message_jointsState.effort[5] = Left_Ankle_Motor_Torque_;

    message_torqueInteraction.data[0] = Right_Hip_Torque_;
    message_torqueInteraction.data[1] = Right_Knee_Torque_;
    message_torqueInteraction.data[2] = Right_Ankle_Torque_;
    message_torqueInteraction.data[3] = Left_Hip_Torque_;
    message_torqueInteraction.data[4] = Left_Knee_Torque_;
    message_torqueInteraction.data[5] = Left_Ankle_Torque_;

    message_FSR.data[0] = Right_Heel_;
    message_FSR.data[1] = Right_Toe_;
    message_FSR.data[2] = Left_Heel_;
    message_FSR.data[3] = Left_Toe_;

    read_mutex.unlock();

    // Publish jointsState, torqueInteraction and FSR
    message_jointsState.header.stamp=now();
    publisher_jointsState->publish(message_jointsState);
    publisher_torqueInteraction->publish(message_torqueInteraction);
    publisher_FSR->publish(message_FSR);

    read_mutex.lock();
    if (executionMode_ != old_executionMode_)
    {
        has_sent = false;
    }

    switch (executionMode_)
    {
    case 0:
        // Print and send "startReception" only once
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "startReception");
            h3_can_utils::send_startReception();
            has_sent = true;
        }
        break;
    case 1:
        // Print and send "transparent" only once
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "transparent");
            h3_can_utils::send_transparent();
            has_sent = true;
        }
        break;
    case 2:
        // Print and send "release" only once
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "release");
            h3_can_utils::send_release();
            has_sent = true;
        }
        break;
    case 3:
        // Print and send "motorsOn" and "trunkAngle" only once
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "motorsOn");
            h3_can_utils::send_motorsOn();
            h3_can_utils::send_trunkAngle();
            has_sent = true;
        }
        break;
    case 4:
        // Print only once and send "SPTransmission" with the received jointSP
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "SPTransmission");
            has_sent = true;
        }
        h3_can_utils::send_SPTransmission(jointSP_);
        break;
    case 5:
        // Print and send "sitdown" only once
        if (!has_sent)
        {
            RCLCPP_INFO(this->get_logger(), "sitdown");
            h3_can_utils::send_sitdown();
            has_sent = true;
        }
        break;
    }
    old_executionMode_ = executionMode_;
    read_mutex.unlock();

    /*read_mutex.lock();
    // Send assistance_level if it has changed
    if (old_assistanceLevel_ != assistanceLevel_)
    {
        h3_can_utils::send_assistanceLevel(assistanceLevel_);
        old_assistanceLevel_ = assistanceLevel_;
    }
    read_mutex.unlock();*/

    // Time meassurements
    auto end_time = std::chrono::high_resolution_clock::now();
    auto elapsed_time = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    // RCLCPP_INFO(this->get_logger(), "Elapsed time: %ld us", elapsed_time);
}

// ***********Define the main function***********
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<H3CanToRosNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}