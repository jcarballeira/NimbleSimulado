/*
 * Author: José L. Pulloquinga
 * Date: 06/02/2025
 * Description: .
 */

#include "nimble_cdpr/cdpr_controller.hpp"

using namespace std::chrono_literals;

//Method Constructor
CDPRController::CDPRController(const rclcpp::NodeOptions & options)
: Node("cdpr_controller", options)
{   
    //*****Parameters section*****
    //Parameter for sample time
    this->declare_parameter("Ts", 0.01);
    //Number of motors
    this->declare_parameter("N_motors", 4);
    //Parameters for the NodeIDs
    this->declare_parameter<std::vector<long>>("MotorIDs", {1, 2, 4, 8});
    //Port name for the CAN communication
    this->declare_parameter<std::string>("port_name", "can0");
    //Height from the ground to the centre of CRPD coordinate system
    this->declare_parameter("H_ground", 0.91);
    //Offset from hip to centre of the CDPR
    this->declare_parameter("Offset_hip", 0.15);
    //Parameters for the CDPR model
    this->declare_parameter("Wf", 0.882);
    this->declare_parameter("Hf", 0.960); 
    this->declare_parameter("H", 0.200); 
    this->declare_parameter("h", 0.201); //0.310
    this->declare_parameter("W", 0.882); 
    this->declare_parameter("w", 0.16); //0.171 ; 0.395
    this->declare_parameter("r", 0.052); //Cable collector next to the motor 
    this->declare_parameter("r_pulley", 0.020); //Pulley at the end of the cable
    this->declare_parameter("tol_lin", 0.07); 
    this->declare_parameter("tol_lin_lateral", 0.115);
    //Parameter PID controller
    //float K=0.4; float D=0.05; float I=2;
    this->declare_parameter<std::vector<double>>("Kp", {0.85, 0.85, 0.85, 0.85}); // EPOS2 150 0.8
    this->declare_parameter<std::vector<double>>("Kd", {0.05,0.05,0.05,0.05}); // EPOS2 200 0.1
    this->declare_parameter<std::vector<double>>("Ki", {1.1,1.1,1.1,1.1}); // EPOS2 10 0.02
    
    //Read sample time parameter from the yaml file or set default value
    this->get_parameter("Ts", Ts);
    //Read number of motors parameter from the yaml file or set default value
    this->get_parameter("N_motors", N_motors);
    //Node IDs in long format
    std::vector<long> MotorIDs_long;
    this->get_parameter("MotorIDs", MotorIDs_long);
    //Port name for the CAN communication
    std::string port_name_str;
    this->get_parameter("port_name", port_name_str);
    //read the height from the ground
    this->get_parameter("H_ground", H_ground);
    //read offset from hip to centre of the CDPR
    this->get_parameter("Offset_hip", Offset_hip);
    //Read parameters for the CDPR model
    this->get_parameter("Wf", Wf); 
    this->get_parameter("Hf", Hf); 
    this->get_parameter("H", H); 
    this->get_parameter("h", h); 
    this->get_parameter("W", W); 
    this->get_parameter("w", w); 
    this->get_parameter("r", r); 
    this->get_parameter("r_pulley", r_pulley); 
    this->get_parameter("tol_lin", tol_lin); 
    this->get_parameter("tol_lin_lateral", tol_lin_lateral);
    //Read PID controller gains
    this->get_parameter("Kp", Kp);
    this->get_parameter("Kd", Kd);
    this->get_parameter("Ki", Ki);

    //verify that the number of nodes is the same as the number of node IDs
    if (N_motors != static_cast<int>(MotorIDs_long.size()))
    {
        RCLCPP_ERROR(this->get_logger(), "Number of motors and motors IDs do not match.");
    }
    else
    {
        //Convert the node IDs to unsigned short
        for (int i = 0; i < N_motors; i++)
        {
            // Node IDs
            MotorIDs.push_back((uint8_t)MotorIDs_long[i]);
        }
    }

    //Copy str port name in char variable
    std::strncpy(port_name, port_name_str.c_str(), sizeof(port_name) - 1);
    port_name[sizeof(port_name) - 1] = '\0'; // Ensure null-termination
    //print the port name FOR DEBBUGING
    RCLCPP_INFO(this->get_logger(), "Port name: %s", port_name);

    //Resize the vectors according to the number of motors
    u_mA_ref.resize(N_motors, 0);
    u_RPM_ref.resize(N_motors, 0);
    motor_modes.resize(N_motors, epos_can_utils::OperationModes::ProfilePosition);
    Alpha_mea_epos.resize(N_motors, 0);
    current_mea_epos.resize(N_motors, 0);
    cables_tension_HMI.resize(N_motors, CableTensionHMI::OFF);

    //Convert double K gainds to eigen vectors
    Kp_mat =  Eigen::Map<Eigen::Vector4d>(Kp.data());
    Kd_mat =  Eigen::Map<Eigen::Vector4d>(Kd.data());
    Ki_mat =  Eigen::Map<Eigen::Vector4d>(Ki.data());

    //Update init values for the CDPR model
    cdpr_model_.init(Wf, Hf, h, H, W, w, r, r_pulley, tol_lin, tol_lin_lateral);
    //Decide crossing cables
    crossing_cables=true;

    //Initialize filter for joint position reference
    cdpr_model_.initJointFilter(Ts, (10*Ts));
    //Initialize filter for end-effector pose reference
    cdpr_model_.initPoseFilter(Ts, (3*Ts));

    //*****CAN communication initialization*****
    //Initialize the CAN communication
    if (startEPOS2Communication())
    {
        RCLCPP_INFO(this->get_logger(), "CAN communication initialized.");
    }

    //Enable all motors
    if (enableMotors())
    {
        RCLCPP_INFO(this->get_logger(), "Motors enabled.");
    }
    //Set current mode for all motors
    if (setOperationModeMotors(epos_can_utils::OperationModes::Current))
    {
        RCLCPP_INFO(this->get_logger(), "Current Operation mode set.");
    }

    /**************************************************************************************** */

    //Publisher for cdpr ready response
    cdpr_ready_publisher_ = this->create_publisher<std_msgs::msg::Bool>("cdpr/cdpr_ready", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::Reliable));
    //Publisher for elapsed time
    elapsed_time_publisher_ = this->create_publisher<std_msgs::msg::Float32>("cdpr/elapsed_time", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the motor angles reference
    motor_angle_ref_publisher_ = this->create_publisher<std_msgs::msg::Int32MultiArray>("cdpr/motor_angle_ref", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the motor angles measured
    motor_angle_mea_publisher_ = this->create_publisher<std_msgs::msg::Int32MultiArray>("cdpr/motor_angle_mea", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the motor angles error
    motor_angle_error_publisher_ = this->create_publisher<std_msgs::msg::Int32MultiArray>("cdpr/motor_angle_error", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    // //Publisher for the end-effector pose reference
    // end_effector_ref_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("cdpr/end_effector_ref", rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    // //Publisher for the end-effector pose measured
    // end_effector_mea_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("cdpr/end_effector_mea", rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the end-effector pose reference
    end_effector_ref_publisher_ = this->create_publisher<nimble_interfaces::msg::EndEffector>("cdpr/end_effector_ref", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the end-effector pose measured
    end_effector_mea_publisher_ = this->create_publisher<nimble_interfaces::msg::EndEffector>("cdpr/end_effector_mea", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //Publisher for the sigmoide value
    //sigmoide_publisher_ = this->create_publisher<std_msgs::msg::Float32>("cdpr/sigmoide", rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::BestEffort));
    //sigmoide_ang_publisher_ = this->create_publisher<std_msgs::msg::Float32>("cdpr/sigmoide_ang", rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::BestEffort));


    //Create subscriber for the machine states
    MState_subscriber_ = this->create_subscription<std_msgs::msg::Int32>("cdpr/MState", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort), std::bind(&CDPRController::MStateCallback, this, std::placeholders::_1));
    //Create subscriber for the User control from HMI
    HMI_cables_subscriber_ = this->create_subscription<nimble_interfaces::msg::HmiCables>("cdpr/HMI_cables", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort), std::bind(&CDPRController::HMICablesCallback, this, std::placeholders::_1));
    //Create subscriber for the cartesian target of the exoskeleton
    cartesian_target_subscriber_ = this->create_subscription<nimble_interfaces::msg::CartesianTrajectory>("cdpr/cartesian_target", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort), std::bind(&CDPRController::cartesianTargetCallback, this, std::placeholders::_1));
    //Subscriber to Pelvis SP
    pelvis_SP_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>("cdpr/pelvis_SP", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort), std::bind(&CDPRController::pelvisSPCallback, this, std::placeholders::_1));
    //Create subcriber for cartesian state of the exoskeleton
    cartesian_state_subscriber_ = this->create_subscription<nimble_interfaces::msg::CartesianTrajectory>("cdpr/cartesian_state", rclcpp::QoS(1).reliability(rclcpp::ReliabilityPolicy::BestEffort), std::bind(&CDPRController::cartesianStateCallback, this, std::placeholders::_1));

    //Sigmoide generation init
    initSigmoide();

    // Create control loop timer
    timer_ = this->create_wall_timer(std::chrono::duration<float>(Ts), std::bind(&CDPRController::timer_callback, this));
}

//Method Destructor
CDPRController::~CDPRController()
{
    //*****Class destruction
    
    //Disable all motors
    if (disableMotors())
    {
        RCLCPP_INFO(this->get_logger(), "Motors disabled.");
    }
    //Close the CAN communication
    if (stopEPOS2Communication())
    {
        RCLCPP_INFO(this->get_logger(), "CAN communication with EPOS2 closed.");
    }
}

//Method to spin the node
void CDPRController::spin()
{
    rclcpp::spin(shared_from_this());
}

//Method to start the EPOS2 communication
bool CDPRController::startEPOS2Communication()
{

    //Setup socketCAN
    if (!CANOpen_handler_.openCANCommunication(port_name,true,0x180))
    {
        RCLCPP_ERROR(this->get_logger(), "Opening CAN communication on port %s.", port_name);
        return false;
    } 
    RCLCPP_INFO(this->get_logger(), "CAN socket OK.");
    //sleep for 200 ms to ensure the CAN communication is established
    //std::this_thread::sleep_for(std::chrono::milliseconds(200));

    //Start NMT remote node at each motor
    RCLCPP_INFO(this->get_logger(), "NMT remote node starting...");
    for (int i = 0; i < N_motors; i++)
    {
        //Start NMT remote node
        if (CANOpen_handler_.start_nmt_remote_node(MotorIDs[i]))
        {
            RCLCPP_INFO(this->get_logger(), "Motor %d OK.", MotorIDs[i]);
        }
    }
    return true;
}

//Method to close the EPOS2 communication
bool CDPRController::stopEPOS2Communication()
{
    //Set NMT node to pre-operational for all motors (0x80), reset node (0x81)
    if (!CANOpen_handler_.send_nmt_command(0x00,0x81))
    {
        RCLCPP_ERROR(this->get_logger(), "Setting NMT node to pre-operational at all motors.");
        return false;
    }
    
    //Close CAN socket
    CANOpen_handler_.closeCANCommunication();
    return true;
}

//Method to enable the motors
bool CDPRController::enableMotors()
{
    bool enable_ok = true; 
    //Enable all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Enable the motor
        if (!CANOpen_handler_.enable_motor(MotorIDs[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Enabling motor %d.", MotorIDs[i]);
            enable_ok = false;
        }
    }
    return enable_ok;
}

//Method to disable the motors
bool CDPRController::disableMotors()
{
    //Bool variable to check if the motor is disabled
    bool motor_disabled = true;
    //Disable all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Disable the motor
        if (!CANOpen_handler_.disable_motor(MotorIDs[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Disabling motor %d.", MotorIDs[i]);
            motor_disabled = false;
        }
    }
    return motor_disabled;
}

//Method to set the operation mode to all motors
bool CDPRController::setOperationModeMotors(int8_t Mode)
{
    bool mode_set_ok = true;
    //verify that the operation mode is valid
    if (Mode == epos_can_utils::OperationModes::ProfilePosition || Mode == epos_can_utils::OperationModes::Position || Mode == epos_can_utils::OperationModes::Velocity || Mode == epos_can_utils::OperationModes::Current)
    {
        //Set the operation mode to all motors
        for (int i = 0; i < N_motors; i++)
        {
            //Check if the motor is in the same operation mode
            if (motor_modes[i] != Mode)
            {
                //Set the operation mode
                if (!CANOpen_handler_.set_operation_mode(MotorIDs[i], Mode))
                {
                    RCLCPP_ERROR(this->get_logger(), "Setting operation mode %d to motor %d.", Mode, MotorIDs[i]);
                    mode_set_ok = false;
                }else
                {
                    motor_modes[i] = Mode;
                }   
            }
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Invalid operation mode: %d", Mode);
        mode_set_ok = false;
    }
    
    return mode_set_ok;
}

//Method to get encoders and current from all motors
bool CDPRController::getEncodersAndCurrent()
{
    bool received_ok = true;

    //Iteration for all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Read encoder and current using PDOs
        if (!CANOpen_handler_.get_encoder_and_current(MotorIDs[i], Alpha_mea_epos[i], current_mea_epos[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Reading encoder and current PDO M. %d.", MotorIDs[i]);
            received_ok = false;
        }
    }
    
    return received_ok;
}

//Method to get the encoder count from all motors
bool CDPRController::getEncodersCount()
{
    bool encoder_ok = true;
    //Iteration for all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Read the encoder count
        if (!CANOpen_handler_.read_encoder(MotorIDs[i], Alpha_mea_epos[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Reading encoder M. %d.", MotorIDs[i]);
            encoder_ok = false;
        }
    }
    return encoder_ok;
}

//Method to get the current from all motors
bool CDPRController::getMotorsCurrent()
{
    bool current_ok = true;
    //Iteration for all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Read the current
        if (!CANOpen_handler_.get_current(MotorIDs[i], current_mea_epos[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Reading current M. %d.", MotorIDs[i]);
            current_ok = false;
        }
    }
    return current_ok;
}

//Method to set the current references for all motors
bool CDPRController::setCurrentReferences()
{
    //Pass u_mA_ref to an variable for EPOS2
    std::vector<short> u_mA_ref_epos = u_mA_ref;
    //Change the sign of the current reference for the motors 1 and 2
    u_mA_ref_epos[0] *= -1;
    u_mA_ref_epos[1] *= -1;

    bool current_ref_ok = true;
    //Iteration for all motors
    for (int i = 0; i < N_motors; i++)
    {
        //Check actual mode
        if (motor_modes[i] != epos_can_utils::OperationModes::Current)
        {
            //Set the operation mode to current
            if (!CANOpen_handler_.set_operation_mode(MotorIDs[i], epos_can_utils::OperationModes::Current))
            {
                RCLCPP_ERROR(this->get_logger(), "Set current Ref: Error setting operation mode to M %d.", MotorIDs[i]);
            }else
            {
                motor_modes[i] = epos_can_utils::OperationModes::Current;
            }
        }  
        
        //Saturation of current reference
        if (u_mA_ref_epos[i] < -Max_mA)
        {
            u_mA_ref_epos[i] = -Max_mA;
            //Info message
            RCLCPP_INFO(this->get_logger(), "Current Ref. saturated M. %d.", MotorIDs[i]);
        }else if (u_mA_ref_epos[i] > Max_mA)
        {
            u_mA_ref_epos[i] = Max_mA;
            //Info message
            RCLCPP_INFO(this->get_logger(), "Current Ref. saturated M. %d.", MotorIDs[i]);
        }

        //Set the current reference
        if (!CANOpen_handler_.set_current(MotorIDs[i], u_mA_ref_epos[i]))
        {
            RCLCPP_ERROR(this->get_logger(), "Setting Current Ref to M. %d.", MotorIDs[i]);
            current_ref_ok = false;
        }
    }
    return current_ref_ok;
}

//Methid for home setting
void CDPRController::homeSetting()
{
    //First calling of the method
    if (start_homing_flag){
        //Restart CDPR ready response
        cdpr_ready_resp_HMI = false;

        //Reajust the initial pose of motors if coming from STOP or STAND UP state
        if (MState == StatesMState::STOP || MState == StatesMState::STAND_UP)
        {
            //Initial reference for the motors equal to the encoder count
            for (int i = 0; i < N_motors; i++)
            {
                Alpha_ini_tens_qc[i] = Alpha_mea_qc[i];
                Alpha_ref_qc[i] = Alpha_ini_tens_qc[i];
            }
        }else{
            //Update all alpha reference for the motors according to the HMI
            for (int i = 0; i < N_motors; i++)
            {
                Alpha_ref_qc[i] = Alpha_ini_tens_qc[i];
            }
        }
        //Update memory of cables tension
        cables_init_tension_ant_HMI = cables_init_tension_HMI;    
        start_homing_flag = false;
    }else{
        //MODIFICAR ESTO CONFORME A LO QUE CAMBIE JAIME. Verificar si la parte de arriba sirve porque ya hay un delta tension definido
        for (int i = 0; i < N_motors; i++)
        {
            Alpha_ref_qc[i] = Alpha_ini_tens_qc[i]-cables_tension_HMI[i];
        }
        //Update memory of cables current
        cables_init_tension_ant_HMI = cables_init_tension_HMI;
    }
    /*Waiting home confirmed*/
    //Home of CDPR confirmed
    if (home_confirmed_HMI)
    {
        //Verify that Z_cart_state has a coherent value
        if (z_cart_state > 0.0)
        {
            //Initial pose of end-effector Q_ini = {y, z, psi};
            if (MState == StatesMState::STOP || MState == StatesMState::STAND_UP){
                //RCLCPP_INFO(this->get_logger(), "ADJ:Q_ini: %f %f %f", Q_ini(0), Q_ini(1), Q_ini(2));
                Q_ini = Q_ref;
                //RCLCPP_INFO(this->get_logger(), "ADJ:Q_ref: %f %f %f", Q_ini(0), Q_ini(1), Q_ini(2));
            }else{Q_ini << 0.0, (z_cart_state+Offset_hip-H_ground), 0.0;} //z_cart_state-z=H_ground;
            ///VER QUE ES z_cart_state Hground 1.2, y ve QIni
            //Calculate link lengths
            cdpr_model_.inverseKinematics(&L_ini, &Xee, &Yee, &y_ci, &y_cd, &vbeta, Q_ini, crossing_cables);
            //Motor's angles in radians
            Alpha_ini = L_ini/r;
            //Motor's angles in qc
            Alpha_ini_qc = (Alpha_ini * fc_rad2qc).array().round().cast<int>();
            //Calculate the offset for angles in qc
            Alpha_offset_qc = Alpha_ini_qc - Alpha_mea_qc;
            //Update initial position for Forward Kinematics
            Q_mea_calc = Q_ini;
            //Print the variables updated
            if (z_cart_state_ant != z_cart_state)
            {
                //Print Q_ini, Alpha_ini_qc, Alpha_mea_qc and Alpha_offset_qc FOR DEBBUGING
                RCLCPP_INFO(this->get_logger(), "HOME CONFIRMED: z_cart_state: %f ", z_cart_state);
                RCLCPP_INFO(this->get_logger(), "Q_ini: %f %f %f", Q_ini(0), Q_ini(1), Q_ini(2));
                /*
                RCLCPP_INFO(this->get_logger(), "Alpha_ini_qc: %d %d %d %d", Alpha_ini_qc(0), Alpha_ini_qc(1), Alpha_ini_qc(2), Alpha_ini_qc(3));
                RCLCPP_INFO(this->get_logger(), "Alpha_mea_qc: %d %d %d %d", Alpha_mea_qc(0), Alpha_mea_qc(1), Alpha_mea_qc(2), Alpha_mea_qc(3));
                RCLCPP_INFO(this->get_logger(), "Alpha_offset_qc: %d %d %d %d", Alpha_offset_qc(0), Alpha_offset_qc(1), Alpha_offset_qc(2), Alpha_offset_qc(3));
                */
                //Update the previous value fo z_carte_state
                z_cart_state_ant = z_cart_state;
            }
            
            //Update the CDPR ready response
            cdpr_ready_resp_HMI = true;
        }else{
            //Print error message
            RCLCPP_ERROR(this->get_logger(), "z_cart_state has a incoherent value: %f.", z_cart_state);
        }
        
    }
}

//Method to calculate the end-effector pose by means of forward kinematics
void CDPRController::calculateEFPose()
{
    //Motor's angles in radians after adding offset
    Alpha_mea = (Alpha_mea_qc+Alpha_offset_qc).cast<float>() * fc_qc2rad;
    //Calculate link lengths
    L_mea = r * Alpha_mea;
    //Calculate the forward kinematics for the end-effector
    Q_mea_calc = cdpr_model_.forwardKinematics(L_mea, Q_mea_calc, crossing_cables);

    // //Publish the end-effector pose reference
    // geometry_msgs::msg::Vector3 msg_ref;
    // msg_ref.x = Q_ref(0);
    // msg_ref.y = Q_ref(1);
    // msg_ref.z = Q_ref(2);
    // end_effector_ref_publisher_->publish(msg_ref);
    // //Publish the end-effector pose measured
    // geometry_msgs::msg::Vector3 msg_mea;
    // msg_mea.x = Q_mea_calc(0);
    // msg_mea.y = Q_mea_calc(1);
    // msg_mea.z = Q_mea_calc(2);  
    // end_effector_mea_publisher_->publish(msg_mea);
    //Publish the end-effector pose reference
    auto now = this->get_clock()->now();
    int64_t millis = now.nanoseconds() / 1'000'000;

    nimble_interfaces::msg::EndEffector msg_ref;
    msg_ref.time_ms = millis;
    msg_ref.y_pos = Q_ref(0);
    msg_ref.z_pos = Q_ref(1);
    msg_ref.alpha_pos = Q_ref(2);
    end_effector_ref_publisher_->publish(msg_ref);
    //Publish the end-effector pose measured
    nimble_interfaces::msg::EndEffector msg_mea;
    msg_mea.time_ms = millis;
    msg_mea.y_pos = Q_mea_calc(0);
    msg_mea.z_pos = Q_mea_calc(1);
    msg_mea.alpha_pos = Q_mea_calc(2);  
    end_effector_mea_publisher_->publish(msg_mea);
    
}

//Method to set initial cable tension
std::vector<short> CDPRController::initTension(const short cables_init_tension, double t_fin, double t)
{
    //Local variables
    std::vector<short> u_mA_cal(N_motors, 0);
    const double t_ini = 0.0;

    double current = cables_init_tension;

    if (t >= t_ini && t <= t_fin) {
        double s = (t - t_ini) / (t_fin - t_ini);
        s = std::clamp(s, 0.0, 1.0);
        double alpha = 1.0 / (1.0 + std::exp(-15.0 * (s - 0.5))); // Sigmoid
        current = alpha * cables_init_tension;
    }

    for (int i = 0; i < N_motors; ++i) {
        u_mA_cal[i] = static_cast<short>(std::round(current));
    }

    return u_mA_cal;
}
//Method to control the current of the motors
std::vector<short> CDPRController::currentPIDController(Eigen::Vector4i Alpha_ref_qc, Eigen::Vector4i Alpha_mea_qc)
{
    //Preallocate the current reference for the N motors
    std::vector<short> u_mA_cal(N_motors, 0);
    //Preallocate the current calculated for the N motors
    Eigen::Vector4d u_mA_mat = Eigen::Vector4d::Zero();
    //Variable for the error
    Eigen::Vector4d error = Alpha_ref_qc.cast<double>() - Alpha_mea_qc.cast<double>();
    //Print Refernce and measurement angles FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Alpha_ref_qc: %d %d %d %d", Alpha_ref_qc(0), Alpha_ref_qc(1), Alpha_ref_qc(2), Alpha_ref_qc(3));
    //RCLCPP_INFO(this->get_logger(), "Alpha_mea_qc: %d %d %d %d", Alpha_mea_qc(0), Alpha_mea_qc(1), Alpha_mea_qc(2), Alpha_mea_qc(3));
    //Publish the motor angles reference
    std_msgs::msg::Int32MultiArray msg_ref;
    msg_ref.data.resize(N_motors);

    std_msgs::msg::Int32MultiArray msg_mea;
    msg_mea.data.resize(N_motors);

    std_msgs::msg::Int32MultiArray msg_error;
    msg_error.data.resize(N_motors);
    for (int i = 0; i < N_motors; i++)
    {
        msg_ref.data[i] = Alpha_ref_qc(i);
        msg_mea.data[i] = Alpha_mea_qc(i);
        msg_error.data[i] = error(i);
    }
    motor_angle_ref_publisher_->publish(msg_ref);
    //Publish the motor angles measured
    motor_angle_mea_publisher_->publish(msg_mea);
    //Publish the motor angles error
    motor_angle_error_publisher_->publish(msg_error);
    
    //Print vector4d error FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Error: %f %f %f %f", error(0), error(1), error(2), error(3));
    
    if (first_iter_pid){
        pose_ant = Alpha_mea_qc.cast<double>();
        e_ant = error;
        first_iter_pid = false;
        integ_ant = Eigen::Vector4d::Zero();
    }

    //Calculate the integral error USING FORWARD EULER
    Eigen::Vector4d integ = integ_ant + error*Ts;
    //Print vector4d integ FOR DEBBUGING
    // RCLCPP_INFO(this->get_logger(), "Integ: %f %f %f %f", integ(0), integ(1), integ(2), integ(3));
    //std::this_thread::sleep_for(5000ms);
    //Calculate the actual velocity of PR
    //Eigen::Vector4d deriv = -(Alpha_mea_qc.cast<double>() - pose_ant)/Ts;
    //Calculate the derivative error
    Eigen::Vector4d deriv = (error - e_ant)/Ts;
    //Print vector4d deriv FOR DEBBUGING
    // RCLCPP_INFO(this->get_logger(), "Deriv: %f %f %f %f", deriv(0), deriv(1), deriv(2), deriv(3));
    //std::this_thread::sleep_for(5000ms);
    //Calculate the control signal *******INVERSION OF THE ERROR DUE THAT THE INVERSE LOGIC OF THE CONTROLLER********
    u_mA_mat = -(Kp_mat.cwiseProduct(error) + Kd_mat.cwiseProduct(deriv) + Ki_mat.cwiseProduct(integ)); 

    //Saturation of the control signal and anti-windup for the integral error
    for (int i = 0; i < N_motors; i++)
    {
        //Cast the control signal to short with death zone compensation
        if (std::abs(u_mA_mat[i]) < 0.5)
        {
            u_mA_cal[i] = 0;
        } else if (u_mA_mat[i] > 0)
        {
            u_mA_cal[i] = static_cast<short>(std::round(u_mA_mat[i]))+350;
        }
        else
        {
            u_mA_cal[i] = static_cast<short>(std::round(u_mA_mat[i]))-350;
        }

        //Maximum saturation
        if (u_mA_cal[i] > Max_output_mA) u_mA_cal[i] = Max_output_mA;
        //Minimum saturation 
        else if (u_mA_cal[i] < -Max_output_mA) u_mA_cal[i] = -Max_output_mA;
        //Update the previous integral error (anti-windup)
        else integ_ant[i] = integ[i];
    }

    //Update the previous error
    e_ant = error;
    //Update the previous pose
    pose_ant = Alpha_mea_qc.cast<double>();
    //PRINT u_mA_cal FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Intensidad salida PID: %d %d %d %d", u_mA_cal[0], u_mA_cal[1], u_mA_cal[2], u_mA_cal[3]);
    return u_mA_cal;
}

//METHOD to init the sigmoide
void CDPRController::initSigmoide()
{
    //Assig values to the vector Delta_inc in meters
    //Delta_inc = {0.02, 0.03, 0.04, -0.01, -0.03, -0.05, -0.02, -0.07, 0.09};
    Delta_inc = {0.02, 0.03, 0.04, -0.01, -0.03, -0.05, 0.02, 0.07, -0.09};

    //Maximum Amplitude for the fuction
    double A_max = 18.0/100.0;
    //(Frecuency in hz
    double F = 0.25;

    //Function period in s
    double T = 1.0/F;
    //Time to achieve maximum amplitude
    double t_max=T/2.0;
    
    //Total sections
    tot_sec = Delta_inc.size();

    //Resize the vectors for the time of increments and pauses
    //Time vector for increments
    vtime_inc.resize(tot_sec);
    //Pause vector at each increment
    vtime_pause.resize(tot_sec);

    for (size_t i = 0; i < tot_sec; i++)
    {
        double inc_time = std::abs(Delta_inc[i]) * (t_max / A_max);
        vtime_inc[i] = inc_time;
        vtime_pause[i] = 8.0 * inc_time;
        //Print displacement, in_time and pause time FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "Displacement: %f, in_time: %f, pause_time: %f", Delta_inc[i], vtime_inc[i], vtime_pause[i]);
    }

    //Iniciate secion 
    i_sec = 0;
    //Reset the initiial transition
    trans_complete = true;

    //ANGULAR MOVEMENT
    //For angula displacements
    //Delta_inc_ang = {-5.0, -10.0, 2.0, 4.0, 6.0, 8.0, 10.0, -15.0};
    //Delta_inc_ang = {-3.0, -5.0,-7.0, 2.0, 3.0, 6.0, 7.0, 12.0, -15.0}; //Sincronizados con up o left
    Delta_inc_ang = {-2.0, -3.0,-5.0, 1.0, 4.0, 6.0, 2.0, 7.0, -10.0}; //Sincronizados con up o left
    for (auto& value : Delta_inc_ang) {
        value *= fc_deg2rad;
    }
    //Maximum angular amplitud
    double A_max_ang = 30.0*fc_deg2rad;
    //Frecuency in hz
    double F_ang = 0.25; //0.125

    //Function period in s
    double T_ang = 1.0/F_ang;
    //Time to achieve maximum amplitude
    double t_max_ang=T_ang/2.0;
    
    //Total sections
    tot_sec_ang = Delta_inc_ang.size();

    //Resize the vectors for the time of increments and pauses
    //Time vector for increments
    vtime_inc_ang.resize(tot_sec_ang);
    //Pause vector at each increment
    vtime_pause_ang.resize(tot_sec_ang);

    for (size_t i = 0; i < tot_sec_ang; i++)
    {
        double inc_time = std::abs(Delta_inc_ang[i]) * (t_max_ang / A_max_ang);
        vtime_inc_ang[i] = inc_time;
        vtime_pause_ang[i] = 8.0 * 1.5 * inc_time;
        //Print displacement, in_time and pause time FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "Displacement: %f, in_time: %f, pause_time: %f", (Delta_inc_ang[i]*fc_rad2deg), vtime_inc_ang[i], vtime_pause_ang[i]);
    }

    //Iniciate secion 
    i_sec_ang = 0;
    //Reset the initiial transition
    trans_complete_ang = true;
    
    //Amplitude for the sinusoide
    //A_sin = 9.0/100.0;
    A_sin = 7.0/100.0;
    //Angular
    //A_sin_ang = 20.0*fc_deg2rad;
    A_sin_ang = 6.0*fc_deg2rad;
    //Frequency for the sinusoide
    F_sin = 1.0/6.0;
}

//Method to generate the sigmoide
double CDPRController::generateSigmoide(double t)
{
    double y;
    double alpha;

    // Initialisation of each section
    if (i_sec == 0 && trans_complete) 
    {
        t_sig_ini = 0.0;
        t_sig_fin = t_sig_ini + vtime_inc[i_sec];
        t_fin_pause = t_sig_fin + vtime_pause[i_sec];
        trans_complete = false;
    } else if (trans_complete) 
    {
        y_sig_ini += Delta_inc[i_sec - 1];
        t_sig_ini = t_fin_pause;
        t_sig_fin = t_sig_ini + vtime_inc[i_sec];
        t_fin_pause = t_sig_fin + vtime_pause[i_sec];
        trans_complete = false;
    }

    // Trajectory calculation
    if (t >= t_sig_ini && t <= t_sig_fin) {
        // Transition (sigmoid)
        double s = (t - t_sig_ini) / (t_sig_fin - t_sig_ini);
        s = std::clamp(s, 0.0, 1.0);
        alpha = 1.0 / (1.0 + std::exp(-15.0 * (s - 0.5)));
        // Calculate the sigmoide value
        y = y_sig_ini + alpha*Delta_inc[i_sec];
    } else if (t > t_sig_fin && t <= t_fin_pause) {
        // Pause
        y = y_sig_ini + Delta_inc[i_sec];
    } else {
        // Out of segment (prepare next)
        y = y_sig_ini + Delta_inc[i_sec];
        if (i_sec + 1 < Delta_inc.size()) {
            i_sec++;
            trans_complete = true;
        }
    }
    
    return y;
}

//Method to generate the sigmoide
double CDPRController::generateSigmoideAng(double t)
{
    double y;
    double alpha;

    // Initialisation of each section
    if (i_sec_ang == 0 && trans_complete_ang) 
    {
        t_sig_ini_ang = 0.0;
        t_sig_fin_ang = t_sig_ini_ang + vtime_inc_ang[i_sec_ang];
        t_fin_pause_ang = t_sig_fin_ang + vtime_pause_ang[i_sec_ang];
        trans_complete_ang = false;
    } else if (trans_complete_ang) 
    {
        y_sig_ini_ang += Delta_inc_ang[i_sec_ang - 1];
        t_sig_ini_ang = t_fin_pause_ang;
        t_sig_fin_ang = t_sig_ini_ang + vtime_inc_ang[i_sec_ang];
        t_fin_pause_ang = t_sig_fin_ang + vtime_pause_ang[i_sec_ang];
        trans_complete_ang = false;
    }

    // Trajectory calculation
    if (t >= t_sig_ini_ang && t <= t_sig_fin_ang) {
        // Transition (sigmoid)
        double s = (t - t_sig_ini_ang) / (t_sig_fin_ang - t_sig_ini_ang);
        s = std::clamp(s, 0.0, 1.0);
        alpha = 1.0 / (1.0 + std::exp(-15.0 * (s - 0.5)));
        // Calculate the sigmoide value
        y = y_sig_ini_ang + alpha*Delta_inc_ang[i_sec_ang];
    } else if (t > t_sig_fin_ang && t <= t_fin_pause_ang) {
        // Pause
        y = y_sig_ini_ang + Delta_inc_ang[i_sec_ang];
    } else {
        // Out of segment (prepare next)
        y = y_sig_ini_ang + Delta_inc_ang[i_sec_ang];
        if (i_sec_ang + 1 < Delta_inc_ang.size()) {
            i_sec_ang++;
            trans_complete_ang = true;
        }
    }
    
    return y;
}

//Method to generate sinusoidal trajectory
double CDPRController::generateSinusoidal(double t)
{
    double y{0.0};
    
    //Change frecuency after 10 seconds
    /*if (t > 16.0 && t<=24.0)
    {
        F_sin = 1.0/4.0;
    }else if (t > 24.0 && t<=28.0)
    {
        F_sin = 1.0/2.0;
    }else if (t > 28.0 && t<=30.0)
    {
        F_sin = 1.0/1.0;
    }*/
        
    // Calculate the sigmoide value
    if (t <= 24.0)
    {
        y = y_sin_ini + A_sin * std::sin(2 * M_PI * F_sin * t);
    }
    
    // TEST FERNANDO CASILLO
    //F_sin = (1.0/4.0)+t*0.025;
    //y = y_sin_ini - (A_sin) + A_sin* std::sin(2 * M_PI * F_sin * t + (M_PI/2.0));

    return y;
}

//Method to generate sinusoidal trajectory
double CDPRController::generateSinusoidalAng(double t)
{
    double y{0.0};
    //Change frecuency after 10 seconds
    /*if (t > 16.0 && t<=24.0)
    {
        F_sin = 1.0/4.0;
    }else if (t > 24.0 && t<=28.0)
    {
        F_sin = 1.0/2.0;
    }else if (t > 28.0 && t<=30.0)
    {
        F_sin = 1.0/1.0;
    }*/
        
    // Calculate the sigmoide value
    if (t <= 24.0)
    {
        y = y_sin_ini + A_sin_ang * std::sin(2 * M_PI * F_sin * t);

    }
    
    return y;
}

//CALLBACK for subscriber to machine state
void CDPRController::MStateCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    //Assign the machine state
    MState = msg->data;
    //Print the machine state FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "DEBUG: Machine state received: %d", MState);
}

// CALLBACK for subscriber to User control from HMI
void CDPRController::HMICablesCallback(const nimble_interfaces::msg::HmiCables::SharedPtr msg)
{
    //Update the cables tension from HMI
    if (msg->cables.data.size() == static_cast<size_t>(N_motors))
    {
        //Assign the cables tension
        for (int i = 0; i < N_motors; i++)
        {
            //Update only if the value is different
            if (msg->cables.data[i] != cables_tension_HMI[i])
            {
                cables_tension_HMI[i] = msg->cables.data[i];
            }
            //Print the cables tension FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "DEBUG: Cable %d: Tension received: %d", i, cables_tension_HMI[i]);
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Invalid size for HmiCables message.");
    }

    //Update the initial cables tension from HMI
    if (msg->corriente != cables_init_tension_HMI)
    {
        cables_init_tension_HMI = msg->corriente;
        //Print the cables tension FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Cables current received: %d", cables_init_tension_HMI);
    }

    //Update the home confirmed from HMI
    if (msg->cables_confirmed != home_confirmed_HMI)
    {
        home_confirmed_HMI = msg->cables_confirmed;
        //Print the home confirmed FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Home confirmed received: %d", home_confirmed_HMI);
    }

    //Update the adjust cables flag from HMI
    if (msg->adjust_cables != adjust_cables_HMI)
    {
        adjust_cables_HMI = msg->adjust_cables;
        //Print the ajust cables flag FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Ajust cables received: %d", adjust_cables_HMI);
    }

    //Update the offset y from HMI
    if (msg->offset_horizontal != offset_y_HMI)
    {
        offset_y_HMI = msg->offset_horizontal;
        //Print the offset y FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Offset y received: %d", offset_y_HMI);
    }
    //Update the offset z from HMI
    if (msg->offset_vertical != offset_z_HMI)
    {
        offset_z_HMI = msg->offset_vertical;
        //Print the offset z FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Offset z received: %d", offset_z_HMI);
    }

    //Update the offset psi from HMI
    if (msg->offset_alpha != offset_psi_HMI)
    {
        offset_psi_HMI = msg->offset_alpha;
        //Print the offset psi FOR DEBBUGING
        //RCLCPP_INFO(this->get_logger(), "DEBUG: Offset psi received: %d", offset_psi_HMI);
    }
    //Assign the offset to the Q_offset vector after the conversion to meters and radians
    Q_offset << static_cast<float>(offset_y_HMI) / 100, static_cast<float>(offset_z_HMI) / 100, static_cast<float>(offset_psi_HMI) * fc_deg2rad;
}

//CALLBACK for the cartesian target of the Exoskeleton
void CDPRController::cartesianTargetCallback(const nimble_interfaces::msg::CartesianTrajectory::SharedPtr msg)
{
    //Take the value of the pelvis
    if (!msg->base_pelvis.empty()) {
        z_cart_target = msg->base_pelvis[0].z;
    } else {
        RCLCPP_WARN(this->get_logger(), "base_pelvis from target array is empty.");
    }
}

//CALLBACK for the pelvis_SP from gait control
void CDPRController::pelvisSPCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    //RCLCPP_WARN(this->get_logger(), "LLEGA PElvis SP.");
    //Take the value of the pelvisSP
    if (!msg->position.empty()) {
        //RCLCPP_WARN(this->get_logger(), "REcibe PElvis SP.");
        auto x = msg->position[0];
        auto z = msg->position[1];
        auto psi = msg->position[2];
        //psi = 2*psi;
        //Move to Q_walk
        Q_ref_walk << x, z, -psi;
    } else {
        RCLCPP_WARN(this->get_logger(), "position from pelvis_SP is empty.");
    }
}

//CALLBACK for the cartesian state of the Exoskeleton
void CDPRController::cartesianStateCallback(const nimble_interfaces::msg::CartesianTrajectory::SharedPtr msg)
{   
    //Take the value of the pelvis
    if (!msg->base_pelvis.empty()) {
        z_cart_state = msg->base_pelvis[0].z;

    } else {
        RCLCPP_WARN(this->get_logger(), "base_pelvis from state array is empty.");
    }
}

//CALLBACk for timer control loop
void CDPRController::timer_callback()
{
    // Start measuring time
    auto start_time = std::chrono::high_resolution_clock::now();

    //Read Encoder and current from all motors
    getEncodersAndCurrent();

    //Pass the encoder count to eigen vector
    Alpha_mea_qc = Eigen::Map<Eigen::Vector4i>(Alpha_mea_epos.data());
    //Change the sign of the motors 3 and 4
    Alpha_mea_qc[2] *= -1;
    Alpha_mea_qc[3] *= -1;

    //Switch the machine state
    switch (MState)
    {
        case StatesMState::ON:
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                //Update the CDPR ready response    
                if (cdpr_ready_resp_HMI){cdpr_ready_resp_HMI = false;}
                //Update previous machine state
                MState_ant = MState;

                //Print state
                RCLCPP_INFO(this->get_logger(), "Machine state: ON");
                //RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ini: %f %f %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ini(0), Q_ini(1), Q_ini(2), Q_ref(0), Q_ref(1), Q_ref(2));
            }   

            break;

        case StatesMState::START:
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                if (!setOperationModeMotors(epos_can_utils::OperationModes::Current))
                {
                    RCLCPP_ERROR(this->get_logger(), "Error setting operation mode in START STATE 0.");
                    //break timer callback
                    return;
                }
                //Start homing flag to true
                start_homing_flag = true;
                //Update previous machine state
                MState_ant = MState;

                //Print state
                RCLCPP_INFO(this->get_logger(), "Machine state: START");
                //RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ini: %f %f %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ini(0), Q_ini(1), Q_ini(2), Q_ref(0), Q_ref(1), Q_ref(2));
            }else{
                /*After first cicle of the state*/
            }

            /*Common code in all cicle of the state*/
            homeSetting();
            
            //Print state FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "Machine state: START");
            break;

        case StatesMState::STAND_UP:
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                
                //Update previous machine state
                MState_ant = MState;
                //Print state
                RCLCPP_INFO(this->get_logger(), "Machine state: STAND_UP");
                RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ini: %f %f %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ini(0), Q_ini(1), Q_ini(2), Q_ref(0), Q_ref(1), Q_ref(2));
            }else{
                /*After first cicle of the state*/
                
            }

            /*Common code in all cicle of the state*/
            if (adjust_cables_HMI)
            {
                /*AJUST CABLES TENSION*/
                homeSetting();
            }else{
                /*FOLLOW THE GAIT TRAJECTORY*/
                //Verify that Z_cart_state has a coherent value
                if (Q_ref_walk[1] > 0.0){
                    //Take reference of the pelvis from cartesian state
                    Q_ref_raw << Q_ref_walk[0], (Q_ref_walk[1]+Offset_hip-H_ground), Q_ref_walk[2]; //z_cart_target-z=H_ground;
                    //Q_ref_raw << Q_ini;
                    //Reference of the end-effector pose with offset
                    Q_ref = Q_ref_raw + Q_offset;
                    //Saturate the end-effector pose
                    Q_ref = cdpr_model_.PoseSaturation(Q_ref);
                    //Calculate link lengths
                    cdpr_model_.inverseKinematics(&L_ref, &Xee, &Yee, &y_ci, &y_cd, &vbeta, Q_ref, crossing_cables);
                    //Motor's angles in radians
                    Alpha_ref = L_ref/r;
                    //Motor's angles in qc
                    Alpha_ref_qc = (Alpha_ref * fc_rad2qc).array().round().cast<int>();
                    Alpha_ref_qc = Alpha_ref_qc - Alpha_offset_qc;

                    //PRint Q_ref, Alpha_ref_qc, Alpha_mea_qc and Alpha_offset_qc FOR DEBBUGING
                    //RCLCPP_INFO(this->get_logger(), "STAND_UP: Q_ref: %f %f %f", Q_ref(0), Q_ref(1), Q_ref(2));
                }else{
                    //Print error message
                    RCLCPP_ERROR(this->get_logger(), "Q_ref_walk.z has a incoherent value: %f.", z_cart_state);
                }
                //Start homing flag to true
                if (!start_homing_flag){start_homing_flag = true;}
            }
            /* Improvements to do:
                - Hacer un watch dog para evitar que se pidan acciones de control con deriva alta
            */
            //Print state FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "Machine state: STAND UP");
            break;

        case StatesMState::WALK_NO_CYCLES:
        case StatesMState::WALK_CYCLES: //Shared case
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                //Flag for initial time for trayectory generator
                //try_gen_timer_init = true;
                
                //Update previous machine state
                MState_ant = MState;
                //Print state
                RCLCPP_INFO(this->get_logger(), "Machine state: WALK");
                RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ini: %f %f %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ini(0), Q_ini(1), Q_ini(2), Q_ref(0), Q_ref(1), Q_ref(2));
            }else{
                /*After first cicle of the state*/
                
            }

            /*Common code in all cicle of the state*/
            //Verify that Z_cart_state has a coherent value
            if (Q_ref_walk[1] > 0.0){
                /*
                //Start sigmoide initial time
                if (try_gen_timer_init)
                {
                    try_gen_start_time = std::chrono::high_resolution_clock::now();
                    try_gen_timer_init = false;
                }
                //Generate the sigmoide
                // Calculate elapsed time in seconds as a double
                auto sigmoide_time = std::chrono::high_resolution_clock::now();
                double t_sigmoide = std::chrono::duration<double>(sigmoide_time - try_gen_start_time).count();
                //calculate the sigmoide and pass to float
                float y_sigmoide = static_cast<float>(generateSigmoide(t_sigmoide));
                float y_sigmoide_ang = static_cast<float>(generateSigmoideAng(t_sigmoide));
                float y_sinusoide = static_cast<float>(generateSinusoidal(t_sigmoide));
                float y_sinusoide_ang = static_cast<float>(generateSinusoidalAng(t_sigmoide));    
                //Take reference of the pelvis from cartesian state
                //Q_ref_raw << y_sinusoide, (z_cart_state+Offset_hip-H_ground)+y_sigmoide, y_sigmoide_ang; //z_cart_target-z=H_ground;
                Q_ref_raw << y_sinusoide, Q_ini[1], y_sinusoide_ang; //z_cart_target-z=H_ground;
                */
                
                //Take reference of the pelvis from cartesian state
                //Q_ref_raw << 0.0, (z_cart_state+Offset_hip-H_ground), 0.0; //z_cart_target-z=H_ground;
                Q_ref_raw << Q_ref_walk[0], (Q_ref_walk[1]+Offset_hip-H_ground), Q_ref_walk[2]; //z_cart_target-z=H_ground;
                //Q_ref_raw << Q_ini[0], Q_ini[1], Q_ref_walk[2]; //z_cart_target-z=H_ground;
                //RCLCPP_INFO(this->get_logger(), "Q_ref_walk: %f %f %f", Q_ref_walk(0), Q_ref_walk(1), Q_ref_walk(2));
                //RCLCPP_INFO(this->get_logger(), "aux_Q_ref_walk: %f %f %f", aux_Q_ref(0), aux_Q_ref(1), aux_Q_ref(2));
                //Reference of the end-effector pose with offset
                Q_ref = Q_ref_raw + Q_offset;
                //Saturate the end-effector pose
                Q_ref = cdpr_model_.PoseSaturation(Q_ref);
                //Calculate link lengths
                cdpr_model_.inverseKinematics(&L_ref, &Xee, &Yee, &y_ci, &y_cd, &vbeta, Q_ref, crossing_cables);
                //Motor's angles in radians
                Alpha_ref = L_ref/r;
                //Motor's angles in qc
                Alpha_ref_qc = (Alpha_ref * fc_rad2qc).array().round().cast<int>();
                Alpha_ref_qc = Alpha_ref_qc - Alpha_offset_qc;
            }else{
                //Print error message
                RCLCPP_ERROR(this->get_logger(), "Q_ref_walk.z has a incoherent value: %f.", z_cart_state);
            }
            
            //Print state FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "Machine state: WALK");
            break;

        case StatesMState::STOP:
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                //Update previous machine state
                MState_ant = MState;
                RCLCPP_INFO(this->get_logger(), "Machine state: STOP");
                RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ref(0), Q_ref(1), Q_ref(2));
            }else{
                /*After first cicle of the state*/
                
            }

            /*Common code in all cicle of the state*/
            if (adjust_cables_HMI)
            {
                /*AJUST CABLES TENSION*/
                homeSetting();
            }else{
                /*FOLLOW THE GAIT TRAJECTORY*/
                //Verify that Z_cart_state has a coherent value
                if (Q_ref_walk[1] > 0.0)
                {    
                    //Take reference of the pelvis from cartesian state
                    Q_ref_raw << Q_ref_walk[0], (Q_ref_walk[1]+Offset_hip-H_ground), Q_ref_walk[2]; //z_cart_target-z=H_ground;
                    //Q_ref_raw << Q_ini[0], Q_ini[1], Q_ref_walk[2];
                    //Reference of the end-effector pose with offset
                    Q_ref = Q_ref_raw + Q_offset;
                    //Saturate the end-effector pose
                    Q_ref = cdpr_model_.PoseSaturation(Q_ref);
                    //Calculate link lengths
                    cdpr_model_.inverseKinematics(&L_ref, &Xee, &Yee, &y_ci, &y_cd, &vbeta, Q_ref, crossing_cables);
                    //Motor's angles in radians
                    Alpha_ref = L_ref/r;
                    //Motor's angles in qc
                    Alpha_ref_qc = (Alpha_ref * fc_rad2qc).array().round().cast<int>();
                    Alpha_ref_qc = Alpha_ref_qc - Alpha_offset_qc;
                }else{
                    //Print error message
                    RCLCPP_ERROR(this->get_logger(), "Q_ref_walk.z has a incoherent value: %f.", z_cart_state);
                }
                //Start homing flag to true
                if (!start_homing_flag){start_homing_flag = true;}
            }       
            //Print state FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "Machine state: STOP");
            break;
        
        case StatesMState::SIT_DOWN:
            if (MState_ant != MState)
            {
                /*First cicle of the state*/
                //Test JAIME with sigmoide
                // y_sig_ini = 0.0;
                // y_sig_ini_ang = 0.0;
                // try_gen_timer_init=true;
                
                //Update previous machine state
                MState_ant = MState;
                //Print state
                RCLCPP_INFO(this->get_logger(), "Machine state: SIT DOWN");
                RCLCPP_INFO(this->get_logger(), "z_cart_target: %f z_cart_state: %f Q_ini: %f %f %f Q_ref: %f %f %f", z_cart_target, z_cart_state, Q_ini(0), Q_ini(1), Q_ini(2), Q_ref(0), Q_ref(1), Q_ref(2));
            }else{
                /*After first cicle of the state*/
                
            }

            /*Common code in all cicle of the state*/
            //Verify that Z_cart_state has a coherent value
            if (Q_ref_walk[1] > 0.0)
            {   
                /*
                //Start sigmoide initial time
                if (try_gen_timer_init)
                {
                    try_gen_start_time = std::chrono::high_resolution_clock::now();
                    try_gen_timer_init = false;
                }
                //Generate the sigmoide
                // Calculate elapsed time in seconds as a double
                auto sigmoide_time = std::chrono::high_resolution_clock::now();
                double t_sigmoide = std::chrono::duration<double>(sigmoide_time - try_gen_start_time).count();
                //calculate the sigmoide and pass to float
                float y_sigmoide = static_cast<float>(generateSigmoide(t_sigmoide));
                float y_sigmoide_ang = static_cast<float>(generateSigmoideAng(t_sigmoide));
                float y_sinusoide = static_cast<float>(generateSinusoidal(t_sigmoide));
                float y_sinusoide_ang = static_cast<float>(generateSinusoidalAng(t_sigmoide));
                */    
                //Take reference of the pelvis from cartesian state
                Q_ref_raw << Q_ref_walk[0], (Q_ref_walk[1]+Offset_hip-H_ground), Q_ref_walk[2]; //z_cart_target-z=H_ground;
                //Q_ref_raw << y_sigmoide, (z_cart_state+Offset_hip-H_ground)+y_sigmoide, y_sigmoide_ang; //z_cart_target-z=H_ground;
                
                //Q_ref_raw << Q_ini;
                //Reference of the end-effector pose with offset
                Q_ref = Q_ref_raw + Q_offset;
                //Saturate the end-effector pose
                Q_ref = cdpr_model_.PoseSaturation(Q_ref);
                //Calculate link lengths
                cdpr_model_.inverseKinematics(&L_ref, &Xee, &Yee, &y_ci, &y_cd, &vbeta, Q_ref, crossing_cables);
                //Motor's angles in radians
                Alpha_ref = L_ref/r;
                //Motor's angles in qc
                Alpha_ref_qc = (Alpha_ref * fc_rad2qc).array().round().cast<int>();
                Alpha_ref_qc = Alpha_ref_qc - Alpha_offset_qc;
            }else{
                //Print error message
                RCLCPP_ERROR(this->get_logger(), "z_cart_state has a incoherent value: %f.", z_cart_state);
            }

            //Print state FOR DEBBUGING
            //RCLCPP_INFO(this->get_logger(), "Machine state: SIT DOWN");
            break;
    }

    //Calculate current references for the motors
    if (MState == StatesMState::ON)
    {
        //Initial reference for the motors equal to the encoder count
        for (int i = 0; i < N_motors; i++)
        {
            Alpha_ini_tens_qc[i] = Alpha_mea_qc[i];
        }
        //Start initial time for initial tension sigmoide
        if (try_gen_timer_init)
        {
            try_gen_start_time = std::chrono::high_resolution_clock::now();
            try_gen_timer_init = false;
        }
        //Generate smooth  transition from 0-800mA using sigmoide
        // Calculate elapsed time in seconds as a double
        auto sigmoide_time = std::chrono::high_resolution_clock::now();
        double t_sigmoide = std::chrono::duration<double>(sigmoide_time - try_gen_start_time).count();
        //Calculate smooth transition current
        u_mA_ref = initTension(600, 3.0, t_sigmoide);

    }else{
        u_mA_ref = currentPIDController(Alpha_ref_qc, Alpha_mea_qc);
    }

    //Calculate current references for the motors
    //u_mA_ref = currentPIDController(Alpha_ref_qc, Alpha_mea_qc);

    //Set current references required to follow cartesian state
    setCurrentReferences();
    
    //Calculate the end-effector pose
    if (cdpr_ready_resp_HMI)
    {
        //Calculate the forward kinematics for the end-effector and publish the reference and measured pose
        calculateEFPose();
    }
    
    //Update mesaage for CDPR ready
    cdpr_ready_msg_.data = cdpr_ready_resp_HMI;
    //Publish the CDPR ready response
    cdpr_ready_publisher_->publish(cdpr_ready_msg_);

    
    
    //Initial TEST Sigmoide
    /*
    //Start sigmoide initial time
    if (try_gen_timer_init)
    {
        try_gen_start_time = std::chrono::high_resolution_clock::now();
        try_gen_timer_init = false;
    }
    // Calculate elapsed time in seconds as a double
    auto sigmoide_time = std::chrono::high_resolution_clock::now();
    double t_sigmoide = std::chrono::duration<double>(sigmoide_time - try_gen_start_time).count();
    //calculate the sigmoide and pass to float
    float y_sigmoide = static_cast<float>(generateSigmoide(t_sigmoide));
    float y_sigmoide_ang = static_cast<float>(generateSigmoideAng(t_sigmoide));
    float y_sinusoide = static_cast<float>(generateSinusoidal(t_sigmoide));
    //RCLCPP_INFO(this->get_logger(), "Sigmoide: %f", y_sigmoide);
    //Publish the sigmoide calculated
    std_msgs::msg::Float32 y_sigmoide_msg;
    y_sigmoide_msg.data = y_sinusoide*100.0;
    std_msgs::msg::Float32 y_sigmoide_msg_ang;
    y_sigmoide_msg_ang.data = y_sigmoide_ang*fc_rad2deg;
    sigmoide_publisher_->publish(y_sigmoide_msg);
    sigmoide_ang_publisher_->publish(y_sigmoide_msg_ang);
    */
    // Stop measuring time and calculate the elapsed time
    auto end_time = std::chrono::high_resolution_clock::now();
    auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    //Publish the elapsed time
    elapsed_time_msg_.data = elapsed_time;
    elapsed_time_publisher_->publish(elapsed_time_msg_);

    //MState FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Machine state: %d", MState);
    // Encoder count FOR DEBUGGING
    //RCLCPP_INFO(this->get_logger(), "Alpha_mea_qc: %d %d %d %d", Alpha_mea_qc(0), Alpha_mea_qc(1), Alpha_mea_qc(2), Alpha_mea_qc(3));
    // Current FOR DEBUGGING
    //RCLCPP_INFO(this->get_logger(), "Current: %d %d %d %d", current_mea_epos[0], current_mea_epos[1], current_mea_epos[2], current_mea_epos[3]);
    //Reading time FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Reading time: %ld us", reading_time);
    //Elapsed time FOR DEBBUGING
    //RCLCPP_INFO(this->get_logger(), "Elapsed time: %ld ms", elapsed_time);
    //Print Q_ini FOR DEBBUGING. Habría que sumarle +0.15 a z para igualarlo.
}

// ***********Define the main function***********
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CDPRController>(rclcpp::NodeOptions());
    node->spin();
    rclcpp::shutdown();
    return 0;
}