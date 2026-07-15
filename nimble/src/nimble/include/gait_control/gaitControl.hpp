#ifndef GAIT_CONTROL__GAITCONTROL_HPP_
#define GAIT_CONTROL__GAITCONTROL_HPP_

#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "nimble_interfaces/msg/cartesian_trajectory.hpp"
#include "nimble_interfaces/msg/joints_trajectory.hpp"
#include "nimble_interfaces/msg/therapy_requirements.hpp"
#include "nimble_interfaces/msg/zmp_target.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace gaitControl
{

// ***** Structs ***** // 
struct SharedData {
    nimble_interfaces::msg::JointsTrajectory joints_trajectory;
    nimble_interfaces::msg::CartesianTrajectory cartesian_trajectory;
    nimble_interfaces::msg::JointsTrajectory next_joints_trajectory;
    nimble_interfaces::msg::CartesianTrajectory next_cartesian_trajectory;
    nimble_interfaces::msg::CartesianTrajectory cartesian_state;
    nimble_interfaces::msg::TherapyRequirements therapy_requirements;
    nimble_interfaces::msg::TherapyRequirements next_therapy_requirements;
    nimble_interfaces::msg::JointsTrajectory  joint_target;
    std_msgs::msg::Int32 execution_mode;
    std_msgs::msg::Int32 pelvic_assist_level;
    std_msgs::msg::Int32 frame_assist_level;
    sensor_msgs::msg::JointState joints_state;
    std_msgs::msg::Int32 global_state;
    std_msgs::msg::Int32 direccion_manual;
    std_msgs::msg::Float32  step_length_medido; //longitud del paso medido
    trajectory_msgs::msg::JointTrajectory contact_sequence;
    
};

class gaitControlNode : public rclcpp::Node
{
public:
    gaitControlNode();

private:

    // Instances	
    rclcpp::TimerBase::SharedPtr timer_joint_target_; //timer a frecuencia de funcionamiento (10ms)
    SharedData shared_data_; //estructura de almacenamiento
    std::chrono::steady_clock::time_point time_jt_received_; //variable para cronometrar desde inicio de la trayectoria articular (permite acceso a cada set point cumpliendo la frecuencia)
    
    //Trayectorias pregrabadas en csvs
    trajectory_msgs::msg::JointTrajectory sit_trajectory;
    trajectory_msgs::msg::JointTrajectory stand_trajectory;
    trajectory_msgs::msg::JointTrajectory first_step_trajectory;
    trajectory_msgs::msg::JointTrajectory last_step_trajectoryR;
    trajectory_msgs::msg::JointTrajectory last_step_trajectoryL;
    
    sensor_msgs::msg::JointState initial_position; //posicion inicial de ciertas trayectorias para interpolar y evitar saltos bruscos
    nimble_interfaces::msg::CartesianTrajectory curr_cartesian_target; //Target actual cartesiano
    nimble_interfaces::msg::CartesianTrajectory future_cartesian_target; //Target futuro cartesiano (si adelantamos la actuacion de la pelvis)
    trajectory_msgs::msg::JointTrajectoryPoint future_joint_target; //Target futuro articular (si adelantamos la actuacion de la pelvis)
    float prev_index=0;
    float prev_X=0;
    float Xpelvis_prev=0;
    float prev_state_X=0;
    float prev_V=0;
    float max_dif=0;
    int ciclos=0; //ciclos con los parámetros actuales de marcha
    int ciclos_acumulados=0; //ciclos totales andados desde inicio de la terapia
    int traj_samples; //numero de puntos en la trayectoria grabada en csv
    int samples_curr=0; // punto actual de la trayectoria
    
    //Marcas de funcionamiento
    bool th_req_received; //marca para recepcion de requisitos
    bool cart_tr_received;//marca para recepcion de trayectoria cartesiana completa
    bool joints_tr_received;//marca para recepcion de trayectoria articular completa
    bool sit=false; //marca de estar sentado
    bool end50=false; //marca de finalizacion al apoyo del pie izquierdo
    bool end100=false; //marca de finalizacion al apoyo del pie izquierdo
    bool first_step=false; //marca de primer medio paso
    bool end=false; //marca de haber terrminado la marcha

    //Parametros
    float deriva_Y=0; //calculo de deriva en Y del KM para compensar y no se produzcan saltos en los movimientos Y de los cables
    int adelanto=0; //porcentaje de adelanto en los comandos del pelvisList, mandar setpoints más avanzados hace que la cadera del exo no caiga por gravedad
    float max_vel_ang=20; // //velocidad angular máxima de las articulaciones del exo
    double joints_target_ts=10.0; //periodo de publicacion de joints_target
    
    // Subscribers
    rclcpp::Subscription<nimble_interfaces::msg::JointsTrajectory>::SharedPtr subscriber_joints_trajectory;
    rclcpp::Subscription<nimble_interfaces::msg::CartesianTrajectory>::SharedPtr subscriber_cartesian_trajectory;
    rclcpp::Subscription<nimble_interfaces::msg::CartesianTrajectory>::SharedPtr subscriber_cartesian_state;
    rclcpp::Subscription<nimble_interfaces::msg::TherapyRequirements>::SharedPtr subscriber_therapy_requirements;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_joints_state;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscriber_global_state;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscriber_direccion_manual;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscriber_executionMode;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscriber_pelvic_assist_level;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscriber_frame_assist_level;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr subscriber_contact_sequence_;
   
    // Publishers
    rclcpp::Publisher<nimble_interfaces::msg::JointsTrajectory>::SharedPtr publisher_joints_target;//publishers
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_pelvis_SP;
    rclcpp::Publisher<nimble_interfaces::msg::CartesianTrajectory>::SharedPtr publisher_cartesian_target;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_posReference;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_gaitcontrol_fb;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_step_length_medido;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_velReference;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_ControlMode_Marco;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_Ciclos_Actuales;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_Ciclos_Acumulados;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_contact_target;

    
    
    // Subscribers callbacks
    void callback_joints_trajectory(const nimble_interfaces::msg::JointsTrajectory & joints_trajectory_msg);
    void callback_joints_state(const sensor_msgs::msg::JointState & joints_state_msg);
    void callback_cartesian_trajectory(const nimble_interfaces::msg::CartesianTrajectory & cartesian_trajectory_msg);
    void callback_cartesian_state(const nimble_interfaces::msg::CartesianTrajectory & cartesian_state_msg);
    void callback_therapy_requirements(const nimble_interfaces::msg::TherapyRequirements & therapy_requirements_msg);
    void callback_global_state(const std_msgs::msg::Int32 & global_state_msg);
    void callback_execution_mode(const std_msgs::msg::Int32 & execution_mode_msg);
    void callback_pelvic_assist_level(const std_msgs::msg::Int32 & pelvic_assist_level_msg);
    void callback_frame_assist_level(const std_msgs::msg::Int32 & frame_assist_level_msg);
    void callback_contact_sequence(const trajectory_msgs::msg::JointTrajectory & contact_sequence_msg);

    // Functions
    float get_step_percent();
    bool execute_jointmovement_from_csvfile(int traj_case);
    trajectory_msgs::msg::JointTrajectory rescale_csv_trajectory(int traj_case,std::string csv_file_path);
    trajectory_msgs::msg::JointTrajectoryPoint get_joint_target_from_index(float gait_percent,trajectory_msgs::msg::JointTrajectory trajectory);
    std::vector<geometry_msgs::msg::Point> get_cartesian_target_from_index(float step_percent, std::vector<geometry_msgs::msg::Point> points);
    bool is_node_active(const std::string & target_node_name);
   
   
     // Timer callbacks for publishers
    void callback_current_target();
    
    

};

}; // namespace stateMachine


#endif // STATE_MACHINE__STATEMACHINE_HPP_
