/*
 * Author: José L. Pulloquinga
 * Date: 06/02/2025
 * Description: .
 */

#ifndef CDPR_CONTROLLER_HPP
#define CDPR_CONTROLLER_HPP

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"

#include <chrono>
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <memory>

// Include Eigen library
#include <Eigen/Dense>

//Include CDPR model library
#include "cdpr_model/cdpr_3dof_kinematics.hpp"

//Include EPOS2 CAN utils
#include "Epos2_can_utils/epos_can_utils.h"

//Standar messaages for boolean variable
#include "std_msgs/msg/bool.hpp"
// Standard messages for char variable
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int32.hpp"
// Standard messages for float variable
#include "std_msgs/msg/float32.hpp"
// Standard messages for vectors and arrays
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
// Geometry message for 3D vector 
#include "geometry_msgs/msg/vector3.hpp"
//Standard messages from sensors packages
#include "sensor_msgs/msg/joint_state.hpp"

//Messages for cartesian coordinates from nimble interfaces
#include "nimble_interfaces/msg/cartesian_trajectory.hpp"
//Messages for HMI control from nimble interfaces
#include "nimble_interfaces/msg/hmi_cables.hpp"
#include "nimble_interfaces/msg/end_effector.hpp"

//Posible states for the machine state
namespace StatesMState{
    static const int ON = 0;
    static const int START = 1;
    static const int STAND_UP = 2;
    static const int WALK_NO_CYCLES = 3;
    static const int WALK_CYCLES = 4;
    static const int STOP = 5;
    static const int SIT_DOWN = 6;
}

//Cable tension states
namespace CableTensionHMI{
    static const int OFF = 1;
    static const int TENSE = 2;
    static const int RELEASE = 3;

}

class CDPRController : public rclcpp::Node
{
public:
    //Class constructor
    CDPRController(const rclcpp::NodeOptions & options);
    //Class destructor
    ~CDPRController();
    void spin();

private:

    //Methods
    //start the EPOS2 communication
    bool startEPOS2Communication();
    //stop the EPOS2 communication
    bool stopEPOS2Communication();
    //Enable all motors
    bool enableMotors();
    //Disable all motors
    bool disableMotors();
    //Set the operation to all motors
    bool setOperationModeMotors(int8_t Mode);
    //Get encoders and current from all motors
    bool getEncodersAndCurrent();
    //Get the encoder count from all motors
    bool getEncodersCount();
    //Get the current from all motors
    bool getMotorsCurrent();
    //Set current references for all motors
    bool setCurrentReferences();
    //Home setting
    void homeSetting();
    //Calculate End-effector pose by means Forward Kinematics
    void calculateEFPose();
    //Initial cable tension
    std::vector<short> initTension(const short cables_init_tension, double t_fin, double t);
    //Current PID controller
    std::vector<short> currentPIDController(Eigen::Vector4i Alpha_ref_qc, Eigen::Vector4i Alpha_mea_qc);
    //Parameter of class
    //Sample time in seconds
    float Ts{0.01};
    //Number of motors
    int N_motors{4}; 

    //Maximum current in mA
    const short Max_mA{10000};

    //Maximum velocity in RPM
    const long Max_RPM{25000};

    // Vector of Motor's current ref in mA
    std::vector<short> u_mA_ref;
    //Vector of motor's velocity ref in RPM
    std::vector<long> u_RPM_ref;
    
    //Vector of Operation Modes for each motor
    std::vector<int8_t> motor_modes;
    // Vector of actual Motor's encoder count from EPOS2
    std::vector<int> Alpha_mea_epos;
    // Vector of actual Motor's current from EPOS2
    std::vector<short> current_mea_epos;

    //Machine state from nimble package
    int MState{StatesMState::ON};
    //Previous state from nimble package
    int MState_ant{StatesMState::STOP};

    //Trayectory generator's timer init flag
    bool try_gen_timer_init {true};
    //Trayectory generator start timestamp
    std::chrono::time_point<std::chrono::high_resolution_clock> try_gen_start_time;

    /*HMI Controllers*/
    // Cables manual tension (Counts of encoders) 
    std::vector<int> cables_tension_HMI;
    // Cables manual initial tension (Counts of encoders)
    int cables_init_tension_HMI{0};
    // Previous cables initial tension (Counts of encoders)
    int cables_init_tension_ant_HMI{0};
    //Start home setting flag
    bool start_homing_flag{true};
    // cdrp home confirmed
    bool home_confirmed_HMI{false};
    //cdpr adjust cables
    bool adjust_cables_HMI{false};
    // Offset for End_effector
    int offset_y_HMI{0};
    int offset_z_HMI{0};
    int offset_psi_HMI{0};

    // CDPR ready response
    bool cdpr_ready_resp_HMI{false};
    // Current delta for variation of cable tension
    static const int delta_tension_HMI = 1;
    /*******************************/

    /*Exoskeleton interaction*/
    // Z from Cartesian target
    double z_cart_target{0.0};
    // Z from Cartesian state
    double z_cart_state{0.0};
    //double z_cart_state{1.08}; //Height to change TEST VALIDATION
    float jaime_test=0.00;
    // Previous Z from Cartesian state
    double z_cart_state_ant{-1.0};
    /*******************************/

    /*ROBOT modelling */
    //Define the conversion varaible from degrees to radians
    const float fc_deg2rad{M_PI/180.0};
    const float fc_rad2deg = 1 / fc_deg2rad;

    //Motor parameters
    //Encoders resolution
    const int PPR = 256;
    // Pulses per revolution
    const int CPR = 4 * PPR;
    // Reduction in motors and pulls
    const int i_motor = 26;
    const float i_pull = 60.0 / 16.0;
    // Rad to qc conversions (DEPEND SPECIFICATIONS MOTORS)
    // CPR=4*PPR(PPR=256) i_motor=26 i_pull=(60/16)  
    const float fc_rad2qc = (CPR * i_pull * i_motor) / (2 * M_PI);
    const float fc_qc2rad = 1 / fc_rad2qc;
    // const float fc_rad2qc = (1 / (2 * M_PI)) * 256 * 4 * (60 / 16);

    //CDPR model class
    PR_model::CDPR3DOFKinematics cdpr_model_;
    //Crossing cables boolean
    bool crossing_cables;
    //Height from the ground to the centre of CRPD coordinate system
    float H_ground;
    //Offset from hip to centre of the CDPR
    float Offset_hip;
    //Robot parameter 
    float Wf;
    float Hf;
    float h; 
    float H; 
    float W;
    float w; 
    float r; //Cable collector next to the motor
    float r_pulley; //Pulley at the end of the cable

    //Tolerance in vertical limits
    float tol_lin;
    //Tolerance in horizontal limits
    float tol_lin_lateral;

    //Initial End-effector pose reference
    Eigen::Vector3f Q_ini{0.0, 0.0, 0.0};
    //Initial Cable length reference
    Eigen::Vector4f L_ini{0.0, 0.0, 0.0, 0.0};
    //Initial alpha angles in radians
    Eigen::Vector4f Alpha_ini{0.0, 0.0, 0.0, 0.0};
    //Initial alpha angles in qc
    Eigen::Vector4i Alpha_ini_qc = Eigen::Vector4i::Zero();
    //Offset of angles in qc
    Eigen::Vector4i Alpha_offset_qc = Eigen::Vector4i::Zero();
    //Initial tension alpha angles in qc
    Eigen::Vector4i Alpha_ini_tens_qc = Eigen::Vector4i::Zero();

    //End-effector pose reference
    Eigen::Vector3f Q_ref{0.0, 0.0, 0.0};
    Eigen::Vector3f aux_Q_ref{0.0, 0.0, 0.0};
    //End-effecto pose from pelvisSP
    Eigen::Vector3f Q_ref_walk{0.0, 0.0, 0.0};
    //End-effector pose reference raw (witouth saturation)
    Eigen::Vector3f Q_ref_raw{0.0, 0.0, 0.0};
    //Offset for End-effector pose
    Eigen::Vector3f Q_offset{0.0, 0.0, 0.0};
    //Cable length reference
    Eigen::Vector4f L_ref{0.0, 0.0, 0.0, 0.0};
    //Alpha angles reference in radians
    Eigen::Vector4f Alpha_ref{0.0, 0.0, 0.0, 0.0};
    //Alpha angles reference in qc
    Eigen::Vector4i Alpha_ref_qc = Eigen::Vector4i::Zero();

    //Alpha angles measured in qc from EPOS2 after changing the sign of the angles for motors 3 and 4
    Eigen::Vector4i Alpha_mea_qc = Eigen::Vector4i::Zero();
    //End-effector pose calculated by forward kinematics
    Eigen::Vector3f Q_mea_calc{0.0, 0.0, 0.0};
    //Cable length calculated based on ecoder counts
    Eigen::Vector4f L_mea{0.0, 0.0, 0.0, 0.0};
    //Alpha angles measured in radians
    Eigen::Vector4f Alpha_mea{0.0, 0.0, 0.0, 0.0};

    //Variables for graph representation
    Eigen::RowVector4f Xee, Yee;
    float y_ci, y_cd;
    //Vector for beta angles
    Eigen::MatrixXd vbeta = Eigen::MatrixXd::Zero(4, 1);

    /*******************************/

    /*EPOS2 comunication */

    //Instance of the CANOpen comunication handler
    epos_can_utils::CANOpenEpos2 CANOpen_handler_;

    //Dynamic vector of Node IDs
    std::vector<uint8_t> MotorIDs;
    //Port name
    char port_name[7] = "can0";

    /*******************************/

    /*******************************/

    /*Current PID controller */
    //PID parameters for read from yaml file
    std::vector<double> Kp, Kd, Ki;
    //Gain Kp Kd and Ki for the PID controller
    Eigen::Vector4d Kp_mat, Kd_mat, Ki_mat;
    //Previous Integral error
    Eigen::Vector4d integ_ant = Eigen::Vector4d::Zero();
    //Previous error
    Eigen::Vector4d e_ant = Eigen::Vector4d::Zero();
    //Previous pose
    Eigen::Vector4d pose_ant = Eigen::Vector4d::Zero();
    //First iteration flag
    bool first_iter_pid{true};

    //Maximum outpur current in mA
    const double Max_output_mA{25000};
    /*******************************/

    //Publisher for cdpr ready response
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cdpr_ready_publisher_;
    //Publisher for elapsed time 
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr elapsed_time_publisher_;
    //Publisher for motor angle reference
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr motor_angle_ref_publisher_;
    //Publisher for motor angle measured
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr motor_angle_mea_publisher_;
    //Publisher for the angle eror 
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr motor_angle_error_publisher_;
    // //Publisher for End-effector pose reference
    // rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr end_effector_ref_publisher_;
    // //Publisher for End-effector pose measured
    // rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr end_effector_mea_publisher_;
    //Publisher for End-effector pose reference
    rclcpp::Publisher<nimble_interfaces::msg::EndEffector>::SharedPtr end_effector_ref_publisher_;
    //Publisher for End-effector pose measured
    rclcpp::Publisher<nimble_interfaces::msg::EndEffector>::SharedPtr end_effector_mea_publisher_;

    //Subscriber for the machine state
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr MState_subscriber_;
    //Subscriber for the User control from HMI
    rclcpp::Subscription<nimble_interfaces::msg::HmiCables>::SharedPtr HMI_cables_subscriber_;
    //Subscriber for cartesian target for the Exoskeleton
    rclcpp::Subscription<nimble_interfaces::msg::CartesianTrajectory>::SharedPtr cartesian_target_subscriber_;
    //Subscriber to Pelvis SP
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr pelvis_SP_subscriber_;
    //Suscriber for cartesian state of the Exoskeleton
    rclcpp::Subscription<nimble_interfaces::msg::CartesianTrajectory>::SharedPtr cartesian_state_subscriber_;

    //Timer for the control loop
    rclcpp::TimerBase::SharedPtr timer_;

    //Callback for the machine state
    void MStateCallback(const std_msgs::msg::Int32::SharedPtr msg);
    //Callback for the User control from HMI
    void HMICablesCallback(const nimble_interfaces::msg::HmiCables::SharedPtr msg);
    //Callback for the cartesian target for the Exoskeleton
    void cartesianTargetCallback(const nimble_interfaces::msg::CartesianTrajectory::SharedPtr msg);
    //Callback for pelvisSP
    void pelvisSPCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    //Callback for the cartesian state of the Exoskeleton
    void cartesianStateCallback(const nimble_interfaces::msg::CartesianTrajectory::SharedPtr msg);

    //Timer callback for control loop
    void timer_callback();

    //msg for cdpr ready response
    std_msgs::msg::Bool cdpr_ready_msg_;
    //msg for elapsed time
    std_msgs::msg::Float32 elapsed_time_msg_;
    
    /*************TEST VARIABLES*************/
    //Sigmoide generation with intermediate pauses
    //Counter of sections
    size_t i_sec;
    size_t i_sec_ang;
    //Total of sections
    size_t tot_sec;
    size_t tot_sec_ang;
    //Displacement vector
    std::vector<double> Delta_inc;
    //Displacement angular vector
    std::vector<double> Delta_inc_ang; 

    //Time vector for increments
    std::vector<double> vtime_inc;
    std::vector<double> vtime_inc_ang;
    //Pause at each increment
    std::vector<double> vtime_pause;
    std::vector<double> vtime_pause_ang;
    //Method to generate the sigmoide
    double generateSigmoide(double t);
    double generateSigmoideAng(double t);
    //Method to generate sinusoidal trajectory
    double generateSinusoidal(double t);
    double generateSinusoidalAng(double t);
    //Method to initialise the sigmoide parameters
    void initSigmoide();
    //Initial pose for the sigmoide
    double y_sig_ini{0.0};
    double y_sig_ini_ang{0.0};
    //Initial time for the sigmoide
    double t_sig_ini{0.0};
    double t_sig_ini_ang{0.0};
    //Final time for the sigmoide
    double t_sig_fin{0.0};
    double t_sig_fin_ang{0.0};
    //Final time after pause
    double t_fin_pause{0.0};
    double t_fin_pause_ang{0.0};
    //Transition flag
    bool trans_complete {true};
    bool trans_complete_ang {true};
    //Initial pose for the sinusoide
    double y_sin_ini{0.0};
    //Amplitude for the sinusoide
    double A_sin;
    double A_sin_ang;
    //Frequency for the sinusoide
    double F_sin;

    //Sigmoide value publisher
    //rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr sigmoide_publisher_;
    //rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr sigmoide_ang_publisher_;


    /*************TEST VARIABLES*************/

};

#endif // CDPR_CONTROLLER_HPP