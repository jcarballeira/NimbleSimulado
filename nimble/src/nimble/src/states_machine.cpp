#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <random>
#include "nimble_interfaces/srv/traj_generator_service.hpp"
#include "state_machine/stateMachine.hpp"


using namespace std::chrono_literals;
namespace stateMachine {

StatesMachineNode::StatesMachineNode() : Node("states_machine") {
  // Possible internal parameters
  this->declare_parameter("joints_target_ts", 10.0);
  this->declare_parameter("joints_trajectory_ts", 3000.0);
  this->get_parameter("joints_trajectory_ts",joints_trajectory_ts);
  this->get_parameter("joints_target_ts",joints_target_ts);
  
  th_req_received=false;
  meas_received=false;
   
  // Create all subscribers

  subscriber_executionMode = create_subscription<std_msgs::msg::Int32>(
      "executionMode", 10, [this](const std_msgs::msg::Int32 msg) { 
        call_back_execution_mode(msg);});

  subscriber_joints_state = create_subscription<sensor_msgs::msg::JointState>(
      "joints_state", 10, [this](const sensor_msgs::msg::JointState msg) { 
        call_back_joints_state(msg);});

  subscriber_cartesian_state =
      create_subscription<nimble_interfaces::msg::CartesianTrajectory>(
          "cartesian_state", 10, [this](const nimble_interfaces::msg::CartesianTrajectory msg) {
            call_back_cartesian_state(msg);});

  subscriber_state_cables = create_subscription<sensor_msgs::msg::JointState>(
      "cables_state", 10, [this](const sensor_msgs::msg::JointState msg) {
        call_back_state_cables(msg);});

  subscriber_therapy_requirements =
      create_subscription<nimble_interfaces::msg::TherapyRequirements>(
          "therapy_requirements", 10, [this](const nimble_interfaces::msg::TherapyRequirements msg) {
            call_back_therapy_requirements(msg); });

  subscriber_measurements =
      create_subscription<nimble_interfaces::msg::Measurements>(
          "measurements", 10, [this](const nimble_interfaces::msg::Measurements msg) {
            call_back_measurements(msg); });

  subscriber_interaction_torque =
      create_subscription<std_msgs::msg::Float32MultiArray>(
          "interactionTorque", 10, [this](const std_msgs::msg::Float32MultiArray msg) {
            call_back_interaction_torque(msg);});

  subscriber_FSR = create_subscription<std_msgs::msg::ByteMultiArray>(
      "FSR", 10,[this](const std_msgs::msg::ByteMultiArray msg) { 
        call_back_FSR(msg); });

  subscriber_Ciclos_Actuales = create_subscription<std_msgs::msg::Int32>(
      "Ciclos_Actuales", 10,[this](const std_msgs::msg::Int32 msg) { 
        call_back_ciclos_actuales(msg); });      

  subscriber_gaitcontrol_fb=
  create_subscription<std_msgs::msg::Bool>(
      "gait_control_fb", 10, [this](const std_msgs::msg::Bool msg) {
        callback_gait_control_fb(msg); });   
        
  subscriber_frame_data=
  create_subscription<nimble_interfaces::msg::FrameData>(
      "frame_data", 10, [this](const nimble_interfaces::msg::FrameData msg) {
        callback_frame_data(msg); });           

  // Create publisher for topics
  publisher_joints_trajectory = create_publisher<nimble_interfaces::msg::JointsTrajectory>("joints_trajectory", 10);
  publisher_cartesian_trajectory= create_publisher<nimble_interfaces::msg::CartesianTrajectory>("cartesian_trajectory", 10);
  publisher_step_target=create_publisher<nimble_interfaces::msg::TherapyRequirements>("step_target", 10);
  publisher_assistLevel = create_publisher<std_msgs::msg::Int32MultiArray>("assistLevel", 10);
  publisher_executionMode = create_publisher<std_msgs::msg::Int32>("executionMode", 10);
  publisher_ControlMode_Exo = create_publisher<std_msgs::msg::Int32MultiArray>("controlMode", 10);//modo para el exo
  publisher_ControlMode_Marco= create_publisher<std_msgs::msg::Float32>("ControlMode", 10); //Modo para el marco
  publisher_velReference=create_publisher<std_msgs::msg::Float32>("SpeedReference", 10);
  publisher_global_state = create_publisher<std_msgs::msg::Int32>("global_state", 10);
  publisher_jointsSP = create_publisher<sensor_msgs::msg::JointState>("jointsSP", 10);
  publisher_contact_sequence_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("contact_trajectory", 10);


  
  // Create callback groups to avoid multi-executor issues
  client_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // Create a client for your joint trajectory
  joints_client_ = this->create_client<nimble_interfaces::srv::TrajGeneratorService>("traj_generator_service", rmw_qos_profile_services_default, client_cb_group_);
  cart_client_= this->create_client<nimble_interfaces::srv::CartesianTrajService>("cartesian_traj_service", rmw_qos_profile_services_default, client_cb_group_);    

  // Create wall timer to publish periodically
  timer_joint_trajectory_ = this->create_wall_timer(std::chrono::duration<double>(joints_trajectory_ts/1000), std::bind(&StatesMachineNode::call_back_joints_trajectory_timer, this));
  
  
}

//Funcion que rige el control del estado global
void StatesMachineNode::state_machine(const nimble_interfaces::msg::TherapyRequirements & therapy_requirements_msg){

  //Estados
  //0: inicial
  //1: start
  //2: stand
  //3: walk without cycles
  //4: walk with number of cycles
  //5: stop
  //6: sit
  //7: manual
  //8: pause for therapy change

  //boton_hmi
  //1-start
  //2-walk
  //3-stop
  //4-stand
  //5-sit
  //7-manual

  int boton_hmi=therapy_requirements_msg.estado;
  int direccion_giro=therapy_requirements_msg.direccion_manual;
  //print variation 

  switch (shared_data_.global_state.data)
  {
  case 0: //inicial. esperando start
    //PULSA START
    if (boton_hmi==1){
      FILE* zenity = popen(
          "zenity --progress "
          "--title=\"Nimble: Inicializando EXO-H3 y MARCO MÓVIL\" "
          "--percentage=0 "
          "--auto-close "
          "--width=500",
          "w"
      );     
      fprintf(zenity, "10\n");
      fflush(zenity); 
      exo_ok=iniciar_EXOH3();
      if (!exo_ok){
        fprintf(zenity, "100\n");
        fflush(zenity);
        pclose(zenity);
        show_popup("ERROR",{"Problema con el Exo, es necesario reiniciar el sistema"},PopupType::ERROR);
        
      }
      fprintf(zenity, "50\n");
      fflush(zenity);
      marco_ok=iniciar_FRAME_ST();
      if (!marco_ok){
        fprintf(zenity, "100\n");
        fflush(zenity);
        pclose(zenity);
        show_popup("ERROR",{"Problema con el Marco Ambulatorio, es necesario reiniciar el sistema"},PopupType::ERROR);
        
      }
      fprintf(zenity, "100\n");
      fflush(zenity);

      pclose(zenity);
      if (exo_ok && marco_ok){
        shared_data_.global_state.data=1;
        show_popup("INFO",{"COMUNICACION CON EL EXO-H3 Y MARCO MÓVIL CORRECTA"},PopupType::INFO);
      }
    }
    if (boton_hmi==7){
      if (!marco_ok){
        marco_ok=iniciar_FRAME_ST();
        if (!marco_ok){
          show_popup("ERROR",{"Problema con el Marco Ambulatorio, es necesario reiniciar el sistema"},PopupType::ERROR);
        }else if (marco_ok){
          //show_popup("INFO",{"COMUNICACION CON EL MARCO MÓVIL CORRECTA"},PopupType::INFO);
          shared_data_.global_state.data=7;
        }
      }
    }
    if (boton_hmi!=1 && boton_hmi!=0 && boton_hmi!=7){
      show_popup("WARNING.",{"Es necesario inicializar el sistema previamente. PULSE START"},PopupType::WARNING);
    }
    
    break;

  case 1: //start. 
    //PULSA WALK
    if(boton_hmi==2){
      if(shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10){
        if (correct_params && !shared_data_.joints_trajectory.trajectory.points.empty()){ //Pasa a caminar si hay trayectoria y en f. de los ciclos
            if (shared_data_.execution_mode.data==4){
               authorize_walking();
            }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar la caminata. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
              }    
 
        }else{
          show_popup("WARNING.",{"No hay parámetros de caminata definidos."},PopupType::WARNING);
          RCLCPP_INFO(this->get_logger(), "Can't Walk, give me parameters BABY: no zeros\n");}
      }else{
        show_popup("WARNING.",{"El Exo no está erguido."},PopupType::WARNING);
        RCLCPP_INFO(this->get_logger(), "EL EXO NO ESTÁ SENTADO");}
    }
    //PULSA SIT
    if (boton_hmi==5){

      if (shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10){
        if (shared_data_.execution_mode.data==4){
               authorize_sitting();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
               
      }else{
          show_popup("WARNING.",{"El Exo no está erguido. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);
          RCLCPP_INFO(this->get_logger(), "EL EXO NO ESTÁ ERGUIDO");}
    }
    //PULSA STAND
    if (boton_hmi==4){
      if (shared_data_.joints_state.position[1]>=80 && shared_data_.joints_state.position[4]>=80){
        if (shared_data_.execution_mode.data==4){
               authorize_standing();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
      }else{
        show_popup("WARNING.",{"El Exo no está sentado. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);
      }
    }
    //PULSA MANUAL
    if (boton_hmi==7){
      RCLCPP_INFO(this->get_logger(), "MODO MANUAL");
      shared_data_.global_state.data=7;
      //MARCO VELOCIDAD 0
      std_msgs::msg::Float32 data1;
      data1.data=2; 
      publisher_ControlMode_Marco->publish(data1);
      std_msgs::msg::Float32 vel_X;
      vel_X.data=0;
      publisher_velReference->publish(vel_X);
      //SENSOR OFF
      data1.data=5; 
      publisher_ControlMode_Marco->publish(data1);
    } //Pasa a modo manual del marco en f. de los angulos de la rodilla
    
    break;

  case 2: //Stand
    //PULSA SIT
    if (boton_hmi==5){

      if (shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10){

        if (shared_data_.execution_mode.data==4){
               authorize_sitting();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
      }else{
          show_popup("WARNING.",{"El Exo no está erguido. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);
          RCLCPP_INFO(this->get_logger(), "EL EXO NO ESTÁ ERGUIDO");}
    }
    //PULSA WALK
    if (boton_hmi==2){ //Pasa a caminar si hay trayectoria y en f. de los ciclos
      if (correct_params && !shared_data_.joints_trajectory.trajectory.points.empty()){
          if (shared_data_.execution_mode.data==4){
               authorize_walking();
            }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar la caminata. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
              } 
      }else{
        show_popup("WARNING.",{"No hay parámetros de caminata definidos."},PopupType::WARNING);
        RCLCPP_INFO(this->get_logger(), "Can't Walk, give me parameters BABY: no zeros\n");}
    }
    //PULSA MANUAL
    if (boton_hmi==7){
      RCLCPP_INFO(this->get_logger(), "MODO MANUAL");
      shared_data_.global_state.data=7;} //Pasa a modo manual del marco en f. de los angulos de la rodilla
    
    break;  

  case 3: //walk without cycles
    //STOP POR CAMBIO DE TERAPIA
    if(boton_hmi!=3 && therapy_variation){shared_data_.global_state.data=8;}
    //PULSA STOP
    if (boton_hmi==3){
      RCLCPP_INFO(this->get_logger(), "STOPPING");
      shared_data_.global_state.data=5;}
    //CAMBIO A CICLOS INFINITOS
    if(shared_data_.therapy_requirements.ciclos!=0){
      RCLCPP_INFO(this->get_logger(), "(%i more cycles)",shared_data_.therapy_requirements.ciclos);
    shared_data_.global_state.data=4;}

    break;

  case 4: //walk with number of cycles
    //STOP POR CAMBIO DE TERAPIA
    if(boton_hmi!=3 && therapy_variation){shared_data_.global_state.data=8;}
    //CAMBIO A CICLOS LIMITADOS
    if(shared_data_.therapy_requirements.ciclos==0){
      RCLCPP_INFO(this->get_logger(), "Cycle limit disabled");
    shared_data_.global_state.data=3;}
    //PULSA STOP O FIN DE CICLOS
    if (boton_hmi==3 || (shared_data_.ciclos_actuales.data>=shared_data_.therapy_requirements.ciclos && shared_data_.global_state.data==4)){
      
      RCLCPP_INFO(this->get_logger(), "STOPPING");
      shared_data_.global_state.data=5;}
    
    break;  

  case 5: //STOP
    //PULSA WALK
    if(boton_hmi==2){
      if (correct_params && !shared_data_.joints_trajectory.trajectory.points.empty()){
        if (shared_data_.execution_mode.data==4){
               authorize_walking();
            }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar la caminata. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
              } 
      }else{
        show_popup("WARNING.",{"No hay parámetros de caminata definidos."},PopupType::WARNING);
        RCLCPP_INFO(this->get_logger(), "Can't Walk, give me parameters BABY: no zeros please\n");}
    }
    //PULSA SIT
    if (boton_hmi==5){

      if (shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10){

        if (shared_data_.execution_mode.data==4){
               authorize_sitting();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        }    
      }else{
          show_popup("WARNING.",{"El Exo no está erguido. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);
          RCLCPP_INFO(this->get_logger(), "EL EXO NO ESTÁ ERGUIDO");}
    }
    //PULSA MANUAL
    if (boton_hmi==7){
      RCLCPP_INFO(this->get_logger(), "MODO MANUAL");
      shared_data_.global_state.data=7;} //Pasa a modo manual del marco en f. de los angulos de la rodilla
    
    break;  

  case 6: //Sit
    //PULSA WALK
    if (boton_hmi==2){show_popup("WARNING.",{"El Exo no está erguido. PULSE STAND."},PopupType::WARNING);} 
    //PULSA STAND
    if (boton_hmi==4){
      if(shared_data_.joints_state.position[1]>=80 && shared_data_.joints_state.position[4]>=80){
        if (shared_data_.execution_mode.data==4){
               authorize_standing();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
      }
      else{show_popup("WARNING.",{"El Exo no está sentado. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);}
    } 
    //PULSA MANUAL
    if (boton_hmi==7){  
      RCLCPP_INFO(this->get_logger(), "MODO MANUAL");
      shared_data_.global_state.data=7;
      //MARCO VELOCIDAD 0
      std_msgs::msg::Float32 data1;
      data1.data=2; 
      publisher_ControlMode_Marco->publish(data1);
      std_msgs::msg::Float32 vel_X;
      vel_X.data=0;
      publisher_velReference->publish(vel_X);
      //SENSOR OFF
      data1.data=5; 
      publisher_ControlMode_Marco->publish(data1);
    } //Pasa a modo manual del marco en f. de los angulos de la rodilla 
    
    break;    
  
  case 8: //Pausa para cambio de terapia
    if(gait_control_fb){
        if (!shared_data_.therapy_requirements.ciclos==0){
          shared_data_.global_state.data=4;
        }else if (shared_data_.therapy_requirements.ciclos==0){
          shared_data_.global_state.data=3;
        }
        
      }
    
    break;

  case 7: //Manual
    //if (direccion_giro!=shared_data_.therapy_requirements.direccion_manual)
    std_msgs::msg::Float32 vel_X;
    std_msgs::msg::Float32 data1;
    switch (direccion_giro){
    case 0:
      data1.data=2; //Modo vel
      publisher_ControlMode_Marco->publish(data1);
      vel_X.data=0; //velocidad en rpm
      publisher_velReference->publish(vel_X);
      break; 

    // FORWARD
    case 1:
      data1.data=2; //Modo vel
      publisher_ControlMode_Marco->publish(data1);      
      vel_X.data=10; //velocidad en rpm
      publisher_velReference->publish(vel_X);
      break; 
    // BACKWARD
    case 2:
      data1.data=2; //Modo vel
      publisher_ControlMode_Marco->publish(data1);
      vel_X.data=-10; //velocidad en rpm
      publisher_velReference->publish(vel_X);
      break;
    // TURN LEFT
    case 3:
      data1.data=7; //Modo giro
      publisher_ControlMode_Marco->publish(data1);
      
      vel_X.data=10; //velocidad en rpm
      publisher_velReference->publish(vel_X);
      break;
    // TURN RIGHT
    case 4:
      data1.data=7; //Modo giro
      publisher_ControlMode_Marco->publish(data1);
      
      vel_X.data=-10; //velocidad en rpm
      publisher_velReference->publish(vel_X);
    break;
    }
    //PULSA START
    if (boton_hmi==1){
      //RCLCPP_INFO(this->get_logger(), "RESUMING FROM MANUAL TO START");
      FILE* zenity = popen(
          "zenity --progress "
          "--title=\"Nimble: Inicializando EXO-H3 y MARCO MÓVIL\" "
          "--percentage=0 "
          "--auto-close "
          "--width=500",
          "w"
      );     
      fprintf(zenity, "10\n");
      fflush(zenity);
      if (!exo_ok){ 
        exo_ok=iniciar_EXOH3();
        if (!exo_ok){
          fprintf(zenity, "100\n");
          fflush(zenity);
          pclose(zenity);
          show_popup("ERROR",{"Problema con el Exo, es necesario reiniciar el sistema"},PopupType::ERROR);
          
        }
      }  
      fprintf(zenity, "50\n");
      fflush(zenity);
      if (!marco_ok){
        marco_ok=iniciar_FRAME_ST();
        if (!marco_ok){
          fprintf(zenity, "100\n");
          fflush(zenity);
          pclose(zenity);
          show_popup("ERROR",{"Problema con el Marco Ambulatorio, es necesario reiniciar el sistema"},PopupType::ERROR);
          
        }
      }  
      fprintf(zenity, "100\n");
      fflush(zenity);

      pclose(zenity);
      if (exo_ok && marco_ok){
        shared_data_.global_state.data=1;
        show_popup("INFO",{"COMUNICACION CON EL EXO-H3 Y MARCO MÓVIL CORRECTA"},PopupType::INFO);
      }
      shared_data_.global_state.data=1;

    }  

    //PULSA SIT
    if (boton_hmi==5){
      if (shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10){

        if (shared_data_.execution_mode.data==4){
               authorize_sitting();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
                  
      }else{
              show_popup("WARNING.",{"El Exo no está erguido. Modifique el modo de actuación para erguirlo manualmente."},PopupType::WARNING);
              RCLCPP_INFO(this->get_logger(), "EL EXO NO ESTÁ ERGUIDO");}
    }
    //PULSA STAND
    if (boton_hmi==4){
      if(shared_data_.joints_state.position[1]>=80 && shared_data_.joints_state.position[4]>=80){
        if (shared_data_.execution_mode.data==4){
               authorize_standing();
        }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar el movimiento. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
        } 
      }else{show_popup("WARNING.",{"El Exo no está sentado. Pulse SIT o recoloque modificando el modo de actuación"},PopupType::WARNING);}
    } 
    //PULSA WALK
    if(boton_hmi==2){ //Pasa a caminar si hay trayectoria y en f. de los ciclos
      if (shared_data_.joints_state.position[1]<=10 && shared_data_.joints_state.position[4]<=10 && shared_data_.joints_state.position[0]<=10 && shared_data_.joints_state.position[3]<=10){
          if (correct_params && !shared_data_.joints_trajectory.trajectory.points.empty()){
            if (shared_data_.execution_mode.data==4){
               authorize_walking();
            }else{
              show_popup("WARNING.",{"El modo de actuación seleccionado no permite iniciar la caminata. Cambie a modo POSITION CONTROL."},PopupType::ERROR);
              }   
          }else{
            show_popup("WARNING.",{"No hay parámetros de caminata definidos."},PopupType::WARNING);
            RCLCPP_INFO(this->get_logger(), "Can't Walk, give me parameters BABY: no zeros\n");}
      }else{show_popup("WARNING.",{"El Exo no está erguido. Pulse STAND o recoloque modificando el modo de actuación"},PopupType::WARNING);}    

    }
  } 
   
  publisher_global_state->publish(shared_data_.global_state);
  
}

//FUNCIONES AUXILIARES
//funcion de espera a mensaje
template<typename T>
std::shared_ptr<T> wait_for_message(const std::string &topic, rclcpp::Node::SharedPtr temp_node, int timeout_ms = 3000) {
    std::shared_ptr<T> received_msg = nullptr;

    // Crear una variable compartida para almacenar el mensaje
    auto callback = [&](typename T::SharedPtr msg) {
        received_msg = msg;
    };

    // Crear una suscripción temporal
    auto sub = temp_node->create_subscription<T>(topic, 10, callback);

    // Esperar hasta recibir un mensaje o que el tiempo se agote
    auto start_time = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !received_msg && (std::chrono::steady_clock::now() - start_time) < std::chrono::milliseconds(timeout_ms)) {
        rclcpp::spin_some(temp_node);
    }

    return received_msg; // Retorna el mensaje si fue recibido, o nullptr si no lo recibió
}

//funcion de ventana emergente
void StatesMachineNode::show_popup(const std::string & title, const std::vector<std::string> & lines, PopupType type){
  std::string text;
  for (const auto & l : lines) {
    text += l + "\n";
  }

  std::string zenity_type;

  switch (type) {
    case PopupType::INFO:     zenity_type = "--info"; break;
    case PopupType::ERROR:    zenity_type = "--error"; break;
    case PopupType::WARNING:  zenity_type = "--warning"; break;
    case PopupType::QUESTION: zenity_type = "--question"; break;
  }

  std::string cmd =
    "zenity " + zenity_type +
    " --title=\"" + title + "\"" +
    " --text=\"" + text + "\"" +
    " --no-wrap";

  system(cmd.c_str());
}

//funciones a cambio de estado con movimiento seguro
void StatesMachineNode::authorize_walking(){
  int result = system(
      "zenity --question "
      "--title='DISPUESTO A CAMINAR-Checklist' "
      "--text='- SEGUROS MANUALES QUITADOS\\n"
      "- DESCARGA DE PESO ACTIVADA' "
      "--ok-label='DONE' "
      "--cancel-label='CANCEL'"
  );

  // Zenity devuelve:
  // 0 = usuario presionó "Sí" o "Aceptar"
  // 1 = usuario presionó "No" o cerró la ventana
  if (result == 0) {
    if (shared_data_.therapy_requirements.ciclos==0){
      RCLCPP_INFO(this->get_logger(), "WALKING");
      shared_data_.global_state.data=3;
      //MARCO VELOCIDAD 0
      std_msgs::msg::Float32 data1;
      data1.data=2; 
      publisher_ControlMode_Marco->publish(data1);
      std_msgs::msg::Float32 vel_X;
      vel_X.data=0;
      publisher_velReference->publish(vel_X);
      //SENSOR ON
      data1.data=4; 
      publisher_ControlMode_Marco->publish(data1);
    
    
    } 
    if (!shared_data_.therapy_requirements.ciclos==0){
      RCLCPP_INFO(this->get_logger(), "WALKING.(%i Cycles)",shared_data_.therapy_requirements.ciclos);
      shared_data_.global_state.data=4;
      //MARCO VELOCIDAD 0
      std_msgs::msg::Float32 data1;
      data1.data=2; 
      publisher_ControlMode_Marco->publish(data1);
      std_msgs::msg::Float32 vel_X;
      vel_X.data=0;
      publisher_velReference->publish(vel_X);
      //SENSOR ON
      data1.data=4; 
      publisher_ControlMode_Marco->publish(data1);
            
    } 
  } 
}

void StatesMachineNode::authorize_sitting(){
  int result = system(
      "zenity --question "
        "--title='DISPUESTO A SENTARSE-Checklist' "
      "--text='- DESCARGA DE PESO DESCONECTADA\\n"
      "- SEGUROS MANUALES QUITADOS' "
      "--ok-label='DONE' "
      "--cancel-label='CANCEL'"
  );

  // Zenity devuelve:
  // 0 = usuario presionó "Sí" o "Aceptar"
  // 1 = usuario presionó "No" o cerró la ventana
  if (result == 0) {
      //MARCO EN VELOCIDAD: seguimiento en x de la pelvis mediante encoders+modelo cinematico (cartesian_state)
      std_msgs::msg::Float32 data1;
      data1.data=2; //control en velocidad
      publisher_ControlMode_Marco->publish(data1);
      //SENSOR POSICION 
      data1.data=5; //control con sensor OFF
      publisher_ControlMode_Marco->publish(data1);
      RCLCPP_INFO(this->get_logger(), "SIT");
      shared_data_.global_state.data=6;
  }               
}

void StatesMachineNode::authorize_standing(){
    int result = system(
      "zenity --question "
      "--title='DISPUESTO A LEVANTARSE-Checklist' "
      "--text='- SEGUROS MANUALES QUITADOS' "
      "--ok-label='DONE' "
      "--cancel-label='CANCEL'"
  );

  // Zenity devuelve:
  // 0 = usuario presionó "Sí" o "Aceptar"
  // 1 = usuario presionó "No" o cerró la ventana
  if (result == 0) {
  
    //MARCO VELOCIDAD NULA
    std_msgs::msg::Float32 data1;
    data1.data=2; //control en velocidad
    publisher_ControlMode_Marco->publish(data1);
    std_msgs::msg::Float32 vel_X;
    vel_X.data=0; //velocidad en rpm
    publisher_velReference->publish(vel_X);

    //SEGUIMIENTO SENSOR ON
    data1.data=4; //control con sensor
    publisher_ControlMode_Marco->publish(data1);
          
    RCLCPP_INFO(this->get_logger(), "STAND");
    shared_data_.global_state.data=2; //Pasa a levantado
  }
}

//Rutina de inio de exo, control_mode y assist level inicial
bool StatesMachineNode::iniciar_EXOH3(){
  exo_ok=false;
	RCLCPP_INFO(this->get_logger(), "INITIALIZING H3........");
	std_msgs::msg::Int32 ex_mode;
	
	std::vector<int32_t> datos = {80, 80, 80, 80, 80, 80}; 
        std_msgs::msg::Int32MultiArray ass_level;
        ass_level.data = datos; 
	
	ex_mode.data=0;
 	publisher_executionMode->publish(ex_mode);
 	std::this_thread::sleep_for(std::chrono::seconds(1));	
 	ex_mode.data=1;
 	publisher_executionMode->publish(ex_mode);
 	std::this_thread::sleep_for(std::chrono::seconds(1));
 	ex_mode.data=2;
 	publisher_executionMode->publish(ex_mode);
 	std::this_thread::sleep_for(std::chrono::seconds(3));
 	ex_mode.data=3;
 	publisher_executionMode->publish(ex_mode);
 	std::this_thread::sleep_for(std::chrono::seconds(2));
 	
 	publisher_assistLevel->publish(ass_level);

  RCLCPP_INFO(this->get_logger(), "Esperando mensaje de joints_state...");

    // Crear un nodo temporal
    auto temp_node = std::make_shared<rclcpp::Node>("temp_listener");

    // Llamar a wait_for_message con el nodo temporal
    auto msg = wait_for_message<sensor_msgs::msg::JointState>("joints_state", temp_node, 3000);

    if (msg) {
      for (double p : msg->position) {
          if (std::isfinite(p) && (p < -0.1 || p > 0.1)) { //posible error del exo, comprobar que las articulaciones no estén practicamente a 0 todas
              exo_ok = true;
              break;
          }
      }
      RCLCPP_INFO(this->get_logger(), "Mensaje recibido correctamente.");
      // Imprimir las posiciones de los joints
      publisher_jointsSP->publish(*msg);
      RCLCPP_INFO(this->get_logger(), "JointState Positions:");
      for (size_t i = 0; i < msg->position.size(); ++i) {
          RCLCPP_INFO(this->get_logger(), "  [%lu] = %f", i, msg->position[i]);
      }
    } else {
        RCLCPP_WARN(this->get_logger(), "Tiempo de espera agotado sin recibir mensaje.");
        
    }

 	ex_mode.data=4;
 	publisher_executionMode->publish(ex_mode);
 	RCLCPP_INFO(this->get_logger(), "....H3 READY!!!");
  RCLCPP_INFO(this->get_logger(), "PLEASE SPECIFY THERAPY REQUIREMENTS");
  temp_node.reset();  // This destroys the temporary node
  return exo_ok;
}

//Preparar Marco, modo velocidad velocidad 0
bool StatesMachineNode::iniciar_FRAME_ST(){

  marco_ok=false;
  RCLCPP_INFO(this->get_logger(), "INITIALIZING FRAME ST");
	std_msgs::msg::Float32 data1;
  data1.data=2; //control en velocidad
  publisher_ControlMode_Marco->publish(data1);

  std_msgs::msg::Float32 vel_X;
  vel_X.data=0; //velocidad en rpm
  publisher_velReference->publish(vel_X);
  
  if (frame_data_received) {
    RCLCPP_INFO(this->get_logger(), "Mensaje Frame recibido correctamente.");
    marco_ok=true;
    
  } else {
      RCLCPP_WARN(this->get_logger(), "Tiempo de espera agotado sin recibir mensaje de Frame.");
      
  }
  //marco_ok=true;
 	RCLCPP_INFO(this->get_logger(), "....FRAME READY!!!");
  marco_ok=true;
  return marco_ok;
}

// Function to check for modifications in patient measurements or physiotherapist requirements 
// and request ideal trajectory (also executed with the first message)
bool StatesMachineNode::check_variations_in_therapy() {

  therapy_variation = false;
  
  if (shared_data_.measurements.height_ankle != shared_data_.measurements_previous.height_ankle) {
    therapy_variation = true;
    shared_data_.measurements_previous.height_ankle = shared_data_.measurements.height_ankle;

  }
  if (shared_data_.measurements.distance_to_heel != shared_data_.measurements_previous.distance_to_heel) {
    therapy_variation = true;
    shared_data_.measurements_previous.distance_to_heel = shared_data_.measurements.distance_to_heel;

  }
  if (shared_data_.measurements.distance_to_toe != shared_data_.measurements_previous.distance_to_toe) {
    therapy_variation = true;
    shared_data_.measurements_previous.distance_to_toe = shared_data_.measurements.distance_to_toe;

  }
  if (shared_data_.measurements.depth_pelvis != shared_data_.measurements_previous.depth_pelvis) {
    therapy_variation = true;
    shared_data_.measurements_previous.depth_pelvis = shared_data_.measurements.depth_pelvis;

  }
  if (shared_data_.measurements.width_pelvis !=  shared_data_.measurements_previous.width_pelvis) {
    therapy_variation = true;
    shared_data_.measurements_previous.width_pelvis = shared_data_.measurements.width_pelvis;

  }
  if (shared_data_.measurements.height != shared_data_.measurements_previous.height) {
    therapy_variation = true;
    shared_data_.measurements_previous.height = shared_data_.measurements.height;

  }
  if (shared_data_.measurements.tibia != shared_data_.measurements_previous.tibia) {
    therapy_variation = true;
    shared_data_.measurements_previous.tibia = shared_data_.measurements.tibia;

  }
  if (shared_data_.measurements.femur != shared_data_.measurements_previous.femur) {
    therapy_variation = true;
    shared_data_.measurements_previous.femur = shared_data_.measurements.femur;

  }
  if (shared_data_.therapy_requirements.step_length != shared_data_.therapy_requirements_previous.step_length) {
    therapy_variation = true;
    shared_data_.therapy_requirements_previous.step_length = shared_data_.therapy_requirements.step_length;

  }
  if (shared_data_.therapy_requirements.step_height != shared_data_.therapy_requirements_previous.step_height) {
    therapy_variation = true;
    shared_data_.therapy_requirements_previous.step_height = shared_data_.therapy_requirements.step_height;
  }
  /*if (shared_data_.therapy_requirements.speed != shared_data_.therapy_requirements_previous.speed) {
    therapy_variation = true;
    shared_data_.therapy_requirements_previous.speed = shared_data_.therapy_requirements.speed;
  }*/
   
  return therapy_variation;
}

// Function to request the joints trajectory calculation service
void StatesMachineNode::call_TrajGenerationService(const nimble_interfaces::msg::Measurements& measurements,
    const nimble_interfaces::msg::TherapyRequirements& base_requirements) {

  RCLCPP_INFO(this->get_logger(), "Sending trajectory request");
  FILE* zenity = popen(
      "zenity --progress "
      "--title=\"Nimble: Procesando\" "
      "--text=\"Calculando trayectoria...\" "
      "--pulsate "
      "--no-cancel "
      "--auto-close "
      "--width=400",
      "w"
  );
  while (!cart_client_->wait_for_service(3s) && !joints_client_->wait_for_service(3s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for trajectory services. Exiting.");
      return ;
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Trajectory services not available, waiting again...");
  }
  //for (int i = 0; i < 10; ++i) {
  int intentos=0;
  nimble_interfaces::msg::TherapyRequirements best_requirements = base_requirements;
  while (std::abs(shared_data_.step_target.step_length - base_requirements.step_length) > 0.02 || 
       std::abs(shared_data_.step_target.step_height - base_requirements.step_height) > 0.02)
    {
    // Prepare modified requirements
    nimble_interfaces::msg::TherapyRequirements requirements = base_requirements;

    float range = 0.05;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dist_len(base_requirements.step_length - range, base_requirements.step_length + range);
    std::uniform_real_distribution<> dist_ht(base_requirements.step_height - range, base_requirements.step_height + range);

    requirements.step_length = dist_len(gen);
    requirements.step_height = std::max(0.03f, static_cast<float>(dist_ht(gen)));
    //RCLCPP_INFO(this->get_logger(), "Iteration %d - Step Length: %.2f, Height: %.2f", intentos, requirements.step_length, requirements.step_height);
    // Create and send TrajGenerator request
    auto joints_request = std::make_shared<nimble_interfaces::srv::TrajGeneratorService::Request>();
    joints_request->measurements = measurements;
    joints_request->therapy_requirements = requirements;
      joints_request->graph = false;

    auto joint_future = joints_client_->async_send_request(joints_request);
    auto joint_result = joint_future.get();  // Wait for result

    if (!joint_result) {
      RCLCPP_ERROR(this->get_logger(), "Joint trajectory generation failed.");
      continue;
    }
    shared_data_.joints_trajectory.trajectory = joint_result->joints_trajectory;

    // Create resampled joint trajectory
    float num_steps = requirements.step_length * 1000 / requirements.speed / joints_target_ts;
    float delta_phase = 100.0 / num_steps;
    int num_samples = static_cast<int>(num_steps) + 1;

    trajectory_msgs::msg::JointTrajectory traj;
    std::vector<float> linspaced_phases;
    for (int i = 0; i < num_samples; ++i) {
      float phase = delta_phase * i;
      linspaced_phases.push_back(phase);
      traj.points.push_back(get_joint_target_from_index(phase));
    }   
    std_msgs::msg::Float32MultiArray phases_msg;
    phases_msg.data=linspaced_phases;
    shared_data_.joints_trajectory.phase=phases_msg;
    shared_data_.joints_trajectory.trajectory.points=traj.points;
    shared_data_.joints_trajectory.new_indicator=true; 

    // Create and send Cartesian request
    auto cart_request = std::make_shared<nimble_interfaces::srv::CartesianTrajService::Request>();
    cart_request->measurements = measurements;
    cart_request->joints_trajectory = traj;

    auto cart_future = cart_client_->async_send_request(cart_request);
    auto cart_result = cart_future.get();  // Wait for result

    if (!cart_result) {
      RCLCPP_ERROR(this->get_logger(), "Cartesian trajectory generation failed.");
      continue;
    }

    shared_data_.step_target = cart_result->step_target;
    shared_data_.cartesian_trajectory = cart_result->cartesian_trajectory;

    //RCLCPP_INFO(this->get_logger(), "Planned Step %i: Length = %.2f, Height = %.2f", intentos,shared_data_.step_target.step_length,shared_data_.step_target.step_height);
    
    if ((std::abs(shared_data_.step_target.step_length-base_requirements.step_length)+ std::abs(shared_data_.step_target.step_height-base_requirements.step_height))<prev_steperror)
    {
      best_requirements=requirements;
    }
    intentos++;
    if (intentos>=50){
      break;
    }
    prev_steperror=std::abs(shared_data_.step_target.step_length-base_requirements.step_length)+ std::abs(shared_data_.step_target.step_height-base_requirements.step_height);  
  } 

  // Create and send TrajGenerator request
  auto joints_request = std::make_shared<nimble_interfaces::srv::TrajGeneratorService::Request>();
  joints_request->measurements = measurements;
  joints_request->therapy_requirements = best_requirements;
  joints_request->graph = true;

  auto joint_future = joints_client_->async_send_request(joints_request);
  auto joint_result = joint_future.get();  // Wait for result

  shared_data_.joints_trajectory.trajectory = joint_result->joints_trajectory;

  // Create resampled joint trajectory
  float num_steps = best_requirements.step_length * 1000 / best_requirements.speed / joints_target_ts;
  float delta_phase = 100.0 / num_steps;
  int num_samples = static_cast<int>(num_steps) + 1;

  trajectory_msgs::msg::JointTrajectory traj;
  std::vector<float> linspaced_phases;
  for (int i = 0; i < num_samples; ++i) {
    float phase = delta_phase * i;
    linspaced_phases.push_back(phase);
    traj.points.push_back(get_joint_target_from_index(phase));
  }   
  std_msgs::msg::Float32MultiArray phases_msg;
  phases_msg.data=linspaced_phases;
  shared_data_.joints_trajectory.phase=phases_msg;
  shared_data_.joints_trajectory.trajectory.points=traj.points;
  shared_data_.joints_trajectory.new_indicator=true; 

  // Create and send Cartesian request
  auto cart_request = std::make_shared<nimble_interfaces::srv::CartesianTrajService::Request>();
  cart_request->measurements = measurements;
  cart_request->joints_trajectory = traj;

  auto cart_future = cart_client_->async_send_request(cart_request);
  auto cart_result = cart_future.get();  // Wait for result

  shared_data_.step_target = cart_result->step_target;
  shared_data_.cartesian_trajectory = cart_result->cartesian_trajectory;
  shared_data_.contact_sequence = cart_result->contact_sequence;
  RCLCPP_INFO(this->get_logger(), "Trajectory Response Received");
  RCLCPP_INFO(this->get_logger(), "Speed:%.2f m/s, Sampl.Period:%.0f ms, Num.Samples:%i, Delta Gait:%.2f %%",shared_data_.therapy_requirements.speed,joints_target_ts,num_samples,delta_phase);
  RCLCPP_INFO(this->get_logger(), "Planned Step: [Length = %.2f, Foot Clearance = %.2f]", 
              shared_data_.step_target.step_length,
              shared_data_.step_target.step_height);
    
  pclose(zenity);
}


//Funcion para obtener target concreto a partir de %gait
trajectory_msgs::msg::JointTrajectoryPoint StatesMachineNode::get_joint_target_from_index(float gait_percent) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    
    int num_joints = shared_data_.joints_trajectory.trajectory.points[0].positions.size();
    int num_points = shared_data_.joints_trajectory.trajectory.points.size();
    //RCLCPP_INFO(this->get_logger(), "Delta:%f,Points:%i, Joints:%i",gait_percent,num_points,num_joints);
    // Ensure floating-point division
    float index = (static_cast<float>(gait_percent) / 100.0f) * (num_points-1);
    //RCLCPP_INFO(this->get_logger(), "Raw Index:%f",index);
    // Check if its an integer within a small threshold
    if (std::abs(index - static_cast<int>(index)) < 0.001) {
        point = shared_data_.joints_trajectory.trajectory .points[int(index)];

    } 
    else {
        // Gets the floor and ceil index
        int floorIndex = static_cast<int>(std::floor(index));
        int ceilIndex = static_cast<int>(std::ceil(index));

        // Ensure that indices are within bounds
        floorIndex = std::max(0, std::min(floorIndex, num_points - 1));
        ceilIndex = std::max(0, std::min(ceilIndex, num_points - 1));

        // Interpolates for all values
        for (int i = 0; i < num_joints; i++){
            float floorPose = shared_data_.joints_trajectory.trajectory .points[floorIndex].positions[i];
            float ceilPose = shared_data_.joints_trajectory.trajectory .points[ceilIndex].positions[i];

            float m = ceilPose - floorPose;
            float jointPos = m*std::abs(index - static_cast<int>(index)) + floorPose;

            point.positions.push_back(jointPos);
        }
    }
    return point;
}

// **Callbacks** //
void StatesMachineNode::callback_frame_data(const nimble_interfaces::msg::FrameData & frame_data_msg){
  shared_data_.frame_data =frame_data_msg;
  frame_data_received=true;
  show_popup("INFO", {"frame data recibido"}, PopupType::INFO);

}
void StatesMachineNode::call_back_execution_mode(const std_msgs::msg::Int32 & execution_mode_msg) {
  shared_data_.execution_mode = execution_mode_msg;
  
}

void StatesMachineNode::call_back_joints_state(const sensor_msgs::msg::JointState& joint_state_msg) {
  shared_data_.joints_state =joint_state_msg;  
         
}

void StatesMachineNode::call_back_cartesian_state(const nimble_interfaces::msg::CartesianTrajectory& cartesian_state_msg) {
  shared_data_.cartesian_state = cartesian_state_msg;
  
}

void StatesMachineNode::call_back_state_cables(const sensor_msgs::msg::JointState& joint_state_cables_msg) {
  shared_data_.cables_state = joint_state_cables_msg;
  
}

//callback therapy requirements, comprueba variaciones para solicitar nuevo servicio
void StatesMachineNode::call_back_therapy_requirements(const nimble_interfaces::msg::TherapyRequirements& therapy_requirements_msg) {
  //Check if all fields exist
  shared_data_.therapy_requirements = therapy_requirements_msg;
  therapy_variation = check_variations_in_therapy();
  correct_params=!therapy_requirements_msg.step_length==0 && !therapy_requirements_msg.speed==0 && !therapy_requirements_msg.step_height==0;
  state_machine(therapy_requirements_msg);
  if(therapy_variation && correct_params ){
    
    th_req_received=true;
    if (meas_received) {
      //request ideal trajectory calculation
      if(therapy_variation){
        //RCLCPP_INFO(this->get_logger(), "THER. VARIATION\n");
      }
      call_TrajGenerationService(shared_data_.measurements,shared_data_.therapy_requirements);
      auto joints_trajectory_msg = nimble_interfaces::msg::JointsTrajectory();  
      joints_trajectory_msg = shared_data_.joints_trajectory; // Fill in with the corresponding information
      joints_trajectory_msg.header.stamp = now();  // Header with the publication timestamp
      //joints_trajectory_msg.trajectory.joint_names={"hipR", "kneeR","ankleR","hipL", "kneeL","ankleL"};
      publisher_joints_trajectory->publish(joints_trajectory_msg);  // publish
    }
    
  }else if (therapy_variation && !correct_params){
        //RCLCPP_INFO(this->get_logger(), "PLEASE specify ALL fields\n");
        show_popup("Gestion Trayectorias", {"Es necesario especificar todos los campos"}, PopupType::WARNING);
        
  }
}

//callback measurements, comprueba variaciones para solicitar nuevo servicio
void StatesMachineNode::call_back_measurements(const nimble_interfaces::msg::Measurements& measurements_msg) {
  
      shared_data_.measurements = measurements_msg;
      meas_received=true;
      therapy_variation = check_variations_in_therapy();
      if (th_req_received && therapy_variation){  
        //request ideal trajectory calculation
        call_TrajGenerationService(shared_data_.measurements,shared_data_.therapy_requirements);
        auto joints_trajectory_msg = nimble_interfaces::msg::JointsTrajectory();  
        joints_trajectory_msg = shared_data_.joints_trajectory; // Fill in with the corresponding information
        joints_trajectory_msg.header.stamp = now();  // Header with the publication timestamp
        //joints_trajectory_msg.trajectory.joint_names={"hipR", "kneeR","ankleR","hipL", "kneeL","ankleL"};
        publisher_joints_trajectory->publish(joints_trajectory_msg);  // publish
            
      }
  
}

void StatesMachineNode::call_back_interaction_torque(const std_msgs::msg::Float32MultiArray& interaction_torque_msg) {
  shared_data_.interaction_torque = interaction_torque_msg;
  
}

void StatesMachineNode::call_back_FSR(const std_msgs::msg::ByteMultiArray& FSR_msg) {
  shared_data_.FSR = FSR_msg;
  
}
void StatesMachineNode::callback_gait_control_fb(const std_msgs::msg::Bool & gait_control_fb_msg){

  gait_control_fb=gait_control_fb_msg.data;
 
}
void StatesMachineNode::call_back_ciclos_actuales(const std_msgs::msg::Int32& ciclos_actuales_msg) {
  shared_data_.ciclos_actuales = ciclos_actuales_msg;
  
}

//callback periodico para publicar trayectorias completas (cart y artic) y step_target resultante de esa trayectoria
void StatesMachineNode::call_back_joints_trajectory_timer() {
  if (!shared_data_.joints_trajectory.trajectory.points.empty()) { 
    auto joints_trajectory_msg = nimble_interfaces::msg::JointsTrajectory();  
    joints_trajectory_msg = shared_data_.joints_trajectory; // Fill in with the corresponding information
    joints_trajectory_msg.header.stamp = now();  // Header with the publication timestamp
    //joints_trajectory_msg.trajectory.joint_names={"hipR", "kneeR","ankleR","hipL", "kneeL","ankleL"};
    publisher_joints_trajectory->publish(joints_trajectory_msg);  // publish
    //RCLCPP_INFO(this->get_logger(), "Indicator Send: %s", joints_trajectory_msg.new_indicator ? "true" : "false");
    if (shared_data_.joints_trajectory.new_indicator==true){
      shared_data_.joints_trajectory.new_indicator=false;
    }  

    shared_data_.cartesian_trajectory.header.stamp = now();
    publisher_cartesian_trajectory->publish(shared_data_.cartesian_trajectory);  // publish
    shared_data_.step_target.header.stamp = now();
    publisher_step_target->publish(shared_data_.step_target);
  }
  if (!shared_data_.contact_sequence.points.empty()) {
      shared_data_.contact_sequence.header.stamp = now();
      publisher_contact_sequence_->publish(shared_data_.contact_sequence);
  }

}

};  // namespace stateMachine


int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<stateMachine::StatesMachineNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  // RCLCPP_INFO(node->get_logger(), "Starting states machine node, shut down
  // with CTRL-C");
  executor.spin();
  
  // RCLCPP_INFO(node->get_logger(), "Keyboard interrupt, shutting down.\n");

  rclcpp::shutdown();
  return 0;
}
