#ifndef H3_CAN_TO_ROS_NODE_HPP
#define H3_CAN_TO_ROS_NODE_HPP

#include <memory>
#include <thread>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "h3_can_utils/h3_can_utils.h"

class H3CanToRosNode : public rclcpp::Node
{
public:
    H3CanToRosNode();
    ~H3CanToRosNode(); 

private:
    void timer_callback();
    void read_can_continuously();

    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_jointsState;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_torqueInteraction;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr publisher_FSR;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_executionMode;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_pelvisSP;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_jointSP;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_assistLevel;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_controlMode;

    void subscription_executionMode_callback(const std_msgs::msg::Int32::SharedPtr msg);
    void subscription_pelvisSP_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void subscription_jointSP_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void subscription_assistLevel_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg);
    void subscription_controlMode_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg);

    int executionMode_ = 0;
    int old_executionMode_ = -1;
    std::vector<double> jointSP_;
    std::vector<double> pelvisSP_;
    std::vector<int> assistanceLevel_;
    std::vector<int> old_assistanceLevel_;
    std::vector<int> controlMode_;

    double Right_Hip_Angle_;
    double Right_Knee_Angle_;
    double Right_Ankle_Angle_;
    double Left_Hip_Angle_;
    double Left_Knee_Angle_;
    double Left_Ankle_Angle_;

    double Right_Hip_Vel_;
    double Right_Knee_Vel_;
    double Right_Ankle_Vel_;
    double Left_Hip_Vel_;
    double Left_Knee_Vel_;
    double Left_Ankle_Vel_;

    double Right_Hip_Torque_;
    double Right_Knee_Torque_;
    double Right_Ankle_Torque_;
    double Left_Hip_Torque_;
    double Left_Knee_Torque_;
    double Left_Ankle_Torque_;

    double Right_Hip_Motor_Torque_;
    double Right_Knee_Motor_Torque_;
    double Right_Ankle_Motor_Torque_;
    double Left_Hip_Motor_Torque_;
    double Left_Knee_Motor_Torque_;
    double Left_Ankle_Motor_Torque_;

    double Right_Heel_;
    double Right_Toe_;
    double Left_Heel_;
    double Left_Toe_;
    double Battery_Volt_;
    double Trigger_Input_;
    double Exo_State_;
    double Command_App_State_;
    double Capture_Counter_;
    double Run_Time_Min_;
    double Run_Time_Sec_;
    double Run_Time_Centi_Sec_;

    std::thread read_thread_;

    bool has_sent = false;

    std::mutex read_mutex;
    
    //Port name
    char port_name[7] = "can0";
};

#endif // H3_CAN_TO_ROS_NODE_HPP