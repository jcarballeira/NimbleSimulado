#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cstdlib>
#include "gait_control/gaitControl.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <boost/tokenizer.hpp>
#include "ament_index_cpp/get_package_share_directory.hpp"


using namespace std::chrono_literals;

namespace gaitControl {

gaitControlNode::gaitControlNode() : Node("gait_control") {
  
  	
  // Create a subscribers 
  subscriber_cartesian_trajectory = create_subscription<nimble_interfaces::msg::CartesianTrajectory>(
  "cartesian_trajectory", 10, [this](const nimble_interfaces::msg::CartesianTrajectory msg) {
  callback_cartesian_trajectory(msg);});

  subscriber_cartesian_state = create_subscription<nimble_interfaces::msg::CartesianTrajectory>(
    "cartesian_state", 10, [this](const nimble_interfaces::msg::CartesianTrajectory msg) {
    callback_cartesian_state(msg);});

  subscriber_joints_trajectory = create_subscription<nimble_interfaces::msg::JointsTrajectory>(
  "joints_trajectory", 10, [this](const nimble_interfaces::msg::JointsTrajectory msg) {
  callback_joints_trajectory(msg);}); 

  subscriber_therapy_requirements =
      create_subscription<nimble_interfaces::msg::TherapyRequirements>(
          "therapy_requirements", 10, [this](const nimble_interfaces::msg::TherapyRequirements msg) {
            callback_therapy_requirements(msg); });  

  subscriber_joints_state =
      create_subscription<sensor_msgs::msg::JointState>(
          "joints_state", 10, [this](const sensor_msgs::msg::JointState msg) {
            callback_joints_state(msg); });  
  
  subscriber_global_state =
      create_subscription<std_msgs::msg::Int32>(
          "global_state", 10, [this](const std_msgs::msg::Int32 msg) {
            callback_global_state(msg); });

  subscriber_executionMode = create_subscription<std_msgs::msg::Int32>(
    "executionMode", 10, [this](const std_msgs::msg::Int32 msg) { 
      callback_execution_mode(msg);});
  
  subscriber_pelvic_assist_level = create_subscription<std_msgs::msg::Int32>(
    "pelvic_assist_level", 10, [this](const std_msgs::msg::Int32 msg) { 
      callback_pelvic_assist_level(msg);});
      
  subscriber_frame_assist_level = create_subscription<std_msgs::msg::Int32>(
  "frame_assist_level", 10, [this](const std_msgs::msg::Int32 msg) { 
    callback_frame_assist_level(msg);});    

  subscriber_contact_sequence_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
  "contact_trajectory", 10, [this](const trajectory_msgs::msg::JointTrajectory msg) { 
    callback_contact_sequence(msg);});  
  

  // Create publishers
  publisher_joints_target = create_publisher<nimble_interfaces::msg::JointsTrajectory>("joints_target", 10);
  publisher_pelvis_SP=create_publisher<sensor_msgs::msg::JointState> ("pelvisSP", 10);
  publisher_cartesian_target = create_publisher<nimble_interfaces::msg::CartesianTrajectory>("cartesian_target", 10);
  publisher_velReference = create_publisher<std_msgs::msg::Float32>("SpeedReference", 10);
  publisher_posReference = create_publisher<std_msgs::msg::Float32>("PositionReference", 10);
  publisher_ControlMode_Marco= create_publisher<std_msgs::msg::Float32>("ControlMode", 10);
  publisher_Ciclos_Actuales= create_publisher<std_msgs::msg::Int32>("Ciclos_Actuales", 10);
  publisher_Ciclos_Acumulados= create_publisher<std_msgs::msg::Int32>("Ciclos_Acumulados", 10);
  publisher_gaitcontrol_fb= create_publisher<std_msgs::msg::Bool>("gait_control_fb", 10);
  publisher_step_length_medido=create_publisher<std_msgs::msg::Float32>("step_length_real",10);
  publisher_contact_target=create_publisher<trajectory_msgs::msg::JointTrajectory>("contact_target",10);
  //Timer a frecuencia de muestreo joints_target_ts (10ms)
  timer_joint_target_= this->create_wall_timer(std::chrono::duration<double>(joints_target_ts/1000), std::bind(&gaitControlNode::callback_current_target, this));
  
  
}

//Funcion para obtener target concreto a partir de %gait
trajectory_msgs::msg::JointTrajectoryPoint gaitControlNode::get_joint_target_from_index(float gait_percent,trajectory_msgs::msg::JointTrajectory trajectory) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    
    int num_joints = trajectory.points[0].positions.size();
    int num_points = trajectory.points.size();
    //RCLCPP_INFO(this->get_logger(), "Delta:%f,Points:%i, Joints:%i",gait_percent,num_points,num_joints);
    // Ensure floating-point division
    float index = (static_cast<float>(gait_percent) / 100.0f) * (num_points-1);
    //RCLCPP_INFO(this->get_logger(), "Raw Index:%f",index);
    // Check if its an integer within a small threshold
    if (std::abs(index - static_cast<int>(index)) < 0.001) {
        point = trajectory .points[int(index)];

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
            float floorPose = trajectory .points[floorIndex].positions[i];
            float ceilPose = trajectory .points[ceilIndex].positions[i];

            float m = ceilPose - floorPose;
            float jointPos = m*std::abs(index - static_cast<int>(index)) + floorPose;

            point.positions.push_back(jointPos);
        }
    }
    return point;
}

// Funcion para obtener el %marcha en funcion del tiempo transcurrido desde el inicio de la trayectoria. Reinicia ese tiempo si se supera el 100%, reiniciando el paso
float gaitControlNode::get_step_percent() {

    float step_percent = 0;
    size_t num_points = shared_data_.joints_trajectory.trajectory.points.size();

    // joints_target not received
    if (num_points != 0) {
        // Gets  linux clock to avoid resets
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - time_jt_received_);
        int time_act = static_cast<int>(elapsed.count());

        float step_speed = shared_data_.therapy_requirements.speed; // m/s

        // (m/s * m) * 1000 (ms)    
        float time_step = (shared_data_.therapy_requirements.step_length/step_speed) * 1000;  

        // Restarts timer if its in other step
        if (time_act >= time_step) {
            time_jt_received_ = std::chrono::steady_clock::now();
            time_act = time_act - time_step;
        } 
            
        step_percent = time_act / time_step * 100;
    }

    return step_percent;
}

// Obtener punto de la trayectoria cartesianacompleta a partir de un indice de %marcha
std::vector<geometry_msgs::msg::Point> gaitControlNode::get_cartesian_target_from_index(float gait_percent, std::vector<geometry_msgs::msg::Point> points ){

  std::vector<geometry_msgs::msg::Point> curr_point;
  int num_points = points.size();
  float index = (static_cast<float>(gait_percent) / 100.0f) * (num_points-1);
  if (std::abs(index - static_cast<int>(index)) < 0.001) {
        curr_point.push_back(points[int(index)]); 

    } 
  else{
      // Gets the floor and ceil index
      int floorIndex = static_cast<int>(std::floor(index));
      int ceilIndex = static_cast<int>(std::ceil(index));

      // Ensure that indices are within bounds
      floorIndex = std::max(0, std::min(floorIndex, num_points - 1));
      ceilIndex = std::max(0, std::min(ceilIndex, num_points - 1));
      
      geometry_msgs::msg::Point point;
      float floor_X = points[floorIndex].x;
      float ceil_X = points[ceilIndex].x;

      point.x= (ceil_X - floor_X)*std::abs(index - static_cast<int>(index)) + floor_X;

      float floor_Y = points[floorIndex].y;
      float ceil_Y = points[ceilIndex].y;

      point.y = (ceil_Y - floor_Y)*std::abs(index - static_cast<int>(index)) + floor_Y;

      float floor_Z = points[floorIndex].z;
      float ceil_Z = points[ceilIndex].z;

      point.z = (ceil_Z - floor_Z)*std::abs(index - static_cast<int>(index)) + floor_Z;

      curr_point.push_back(point); 
  }   
  return curr_point;
}


//Funcion para reescalar las trayectorias precargadas en csv en funcion de la velocidad de avance (1/2 pasos) en la interfaz
// o una velocidad angular máxima para (sit y stand)
trajectory_msgs::msg::JointTrajectory gaitControlNode::rescale_csv_trajectory(int traj_case,std::string csv_file_path){

  std::ifstream file(csv_file_path);
  std::cout << "Attempting to open file: " << csv_file_path << std::endl;
    
  // Create a JointTrajectory message
  trajectory_msgs::msg::JointTrajectory file_trajectory;
  
  // Initialize JointTrajectory message
  //trajectory_msgs::msg::JointTrajectory joint_trajectory;
  file_trajectory.joint_names = {"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};

  // Read and process each line of the CSV file
  std::string line;
  while (std::getline(file, line)) {
      // Use a boost tokenizer to split the line into tokens
      boost::tokenizer<boost::escaped_list_separator<char>> tokens(line);
      
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.reserve(10);

      // Process the tokens and convert to double
      for (const auto& token : tokens) {
          point.positions.push_back(std::stod(token));
      }
      // Add the point to the trajectory
      file_trajectory.points.push_back(point);
  }
   
  // Close the file
  file.close();
  float num_steps;
  float delta_phase;
  float num_samples;
  trajectory_msgs::msg::JointTrajectoryPoint firstposition = get_joint_target_from_index(0,file_trajectory);
  
  
  //trayectorias de medio paso inicial y final. El numero de muestras varía en f. de la velocidad 
  if  (traj_case==2 || traj_case==3 || traj_case==6){
    num_steps=std::floor(shared_data_.next_therapy_requirements.step_length/1.5*1000/shared_data_.next_therapy_requirements.speed/joints_target_ts);
    delta_phase=100/num_steps;
    num_samples=num_steps+1;
    
  //trayectorias de sit y stand en funcion de velocidad máxima (max_vel_ang) indicada en gait_control.hpp  
  }else if(traj_case==4 || traj_case==5){
    float dif;
    size_t last_index = file_trajectory.points.size() - 1;
    trajectory_msgs::msg::JointTrajectoryPoint endposition = get_joint_target_from_index(last_index,file_trajectory);
    for (int j = 0; j < static_cast<int>(file_trajectory.joint_names.size()); j++){
      //Opcion sofisticada si el exo no sigue cada comando, 
      dif=(firstposition.positions[j]-endposition.positions[j]);
      if (std::abs(dif)>max_dif){max_dif=std::abs(dif);}
    }
    //num_steps=static_cast<int>(std::floor(1.5*file_trajectory.points.size()));
    num_steps = std::floor(max_dif/max_vel_ang/joints_target_ts*1000);
    delta_phase=100/num_steps;
    num_samples=num_steps+1;
    
        
  }

  auto traj=trajectory_msgs::msg::JointTrajectory();
    std::vector<float> linspaced_phases;
    for (int i = 0; i < num_samples; ++i) {
        linspaced_phases.push_back(delta_phase * i);
        //RCLCPP_INFO(this->get_logger(), "Deltas:%f",delta_phase * i); 
        trajectory_msgs::msg::JointTrajectoryPoint target = get_joint_target_from_index(delta_phase * i,file_trajectory);
        traj.points.push_back(target);
    }
  file_trajectory=traj; 
  //RCLCPP_INFO(this->get_logger(), "File:%i, Size=%li",traj_case,file_trajectory.points.size());    
  
  return file_trajectory;
}  

bool gaitControlNode::is_node_active(const std::string & target_node_name)
{
    auto node_names = this->get_node_names();
    return std::find(node_names.begin(), node_names.end(), target_node_name) != node_names.end();
}


//Ejecucion de movimientos desde ficheros csv para medios pasos inicial y final, sentadilla y levantamiento. 
//Tambien se interpola linealmente con una velocidad angular máxima desde la posicion en el instante de ejecutar al primer punto del csv para evitar cambios bruscos
bool gaitControlNode::execute_jointmovement_from_csvfile(int traj_case){
  std_msgs::msg::Bool gait_control;
  gait_control.data=false;
  if (!initial_position.position.empty()) {
   
    //Seleccion de fichero csv en funcion de la trayectoria a ejecutar  
    trajectory_msgs::msg::JointTrajectory file_trajectory;
    switch (traj_case){
        case 5:  //sit
            file_trajectory=sit_trajectory;
            break;
        case 4:  // stand
            file_trajectory=stand_trajectory;
            break;
        case 2:  // first step (right)
            file_trajectory=first_step_trajectory;
            break;
        case 3:  // last step100 (right)
            file_trajectory=last_step_trajectoryL;
            break; 
        case 6:  // last step50 (left)
            file_trajectory=last_step_trajectoryR;
        break;        
      } 
     
    traj_samples= file_trajectory.points.size(); //muestras de la trayectoria del csv. Ya vienen escaladas en f. de velocidades
    
    //Creacion del cuerpo del mensaje a enviar como joints_target
    auto curr_joint_target_message = nimble_interfaces::msg::JointsTrajectory();
    std::vector<float> phases;
    curr_joint_target_message.trajectory.joint_names={"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.resize(curr_joint_target_message.trajectory.joint_names.size()); 

    //Trayectorias lineales de aproximacion al primer punto del fichero CSV para evitar saltos del EXO
    trajectory_msgs::msg::JointTrajectoryPoint firstposition = get_joint_target_from_index(0,file_trajectory);//Primera posicion del csv concreto
        
    //Para la rotacion de la pelvis buscamos el primer punto en la direccion de rotacion del ultimo paso, evitando cargar más el peso en el pie apoyado
    /*trajectory_msgs::msg::JointTrajectoryPoint next_position=firstposition;
    int index=0;
    if  (traj_case==3 || traj_case==6){
      while (std::abs(next_position.positions[6]) > std::abs(initial_position.position[6])){
          next_position = get_joint_target_from_index(index,file_trajectory);
          index=index+1;
      }
      firstposition.positions[6]=next_position.positions[6];
      
      
    }  */
    float dif;
    float maxim_dif=0;
    std::vector<double> Deltas;

    
    //Calculo de la máxima diferencia angular entre posicion al iniciar la trayectoria y primera posicion del csv       
    for (int j = 0; j < 7; j++){

        dif=(firstposition.positions[j]-initial_position.position[j]);
        Deltas.push_back(dif);
        
        if (std::abs(dif)>maxim_dif){maxim_dif=std::abs(dif);}
    }
    
    //Numero de muestras para la aproximacion, a ritmo de publicacion ts=10 ms y en f. de una velocidad máxima especificada por nosotros en gait_control.hpp
    int aprox_samples = static_cast<int>(std::floor(maxim_dif/max_vel_ang/joints_target_ts*1000)); //muestras aproximacion al csv
    int end_samples; //muestras de salida del primer paso para fluir hasta el primer punto de la trayectoria cíclica de caminata
    int total_samples; //muestras totales aprox+trajCSV+aprox_salida
    std::vector<double> Deltas_end;//vector con las diferencias desde el final del primer paso al primer punto de la tray ciclica

    //En caso de trayectoria de primer paso, una vez ejecutada hay una aproximacion lineal al primer punto de la trayectoria de caminata, analoga a la anterior
    //extraccion de punto final del primer medio paso
    auto end_position = file_trajectory.points.back();
    
    //Extraccion de diferencias angulares con el primer punto de la trayectoria ciclica
    if (traj_case==2){ //primer paso
      trajectory_msgs::msg::JointTrajectoryPoint first_traj = get_joint_target_from_index(0,shared_data_.next_joints_trajectory.trajectory);//
      trajectory_msgs::msg::JointTrajectoryPoint first_traj_adelanto = get_joint_target_from_index(adelanto,shared_data_.next_joints_trajectory.trajectory);//
      maxim_dif=0;
      for (int j = 0; j < 7; j++){
        
        if (j==6 ){dif=(first_traj_adelanto.positions[j]-end_position.positions[j]);}
        else{dif=(first_traj.positions[j]-end_position.positions[j]);}
        Deltas_end.push_back(dif);
        
        if (std::abs(dif)>maxim_dif){maxim_dif=std::abs(dif);}
      }
      end_samples=static_cast<int>(std::floor(maxim_dif/max_vel_ang/joints_target_ts*1000));//muestras de la aproximacion de salida saturadas a vel ang maxima
      total_samples=traj_samples+aprox_samples+end_samples;
            
    }
    else{total_samples=traj_samples+aprox_samples;}
    
    //Se modifican los Deltas para pasar de diferencias absolutas en grados a grados/muestras
    std::transform(Deltas.begin(), Deltas.end(), Deltas.begin(),
                    [aprox_samples](double x) { return x / aprox_samples; });
    std::transform(Deltas_end.begin(), Deltas_end.end(), Deltas_end.begin(),
    [end_samples](double x) { return x / end_samples; });


    //Ejecucion de cada parte:aprox+trayCSV+aprox_salida
    if (samples_curr<aprox_samples){//interpolacion al primer punto de csv desde punto actual
      for (int j = 0; j < 7; j++){
        point.positions[j]=static_cast<double>(initial_position.position[j]+(samples_curr+1)*Deltas[j]);
        //evitamos variar el angulo de la pelvis si es en el sentido del pie apoyado
        if (traj_case==6 && j==6){
            if (point.positions[j]< initial_position.position[6]){ 
              point.positions[j]=initial_position.position[6];
            }

        }else if (traj_case==3 && j==6){
            if (point.positions[j]> initial_position.position[6]){ 
              point.positions[j]=initial_position.position[6];
            }
        }
        //para el caso del primer paso, se añade la fase de la trayectoria
        if(traj_case==2){
          std::vector<float> phases;
          phases.push_back((samples_curr+50)*100/aprox_samples);
          curr_joint_target_message.phase.data = phases;
          
        }  
      }
      //plot point.positions
    }else if(samples_curr>=aprox_samples && samples_curr<aprox_samples+traj_samples){ //ejecución del csv

      for (int j=0; j < static_cast<int>(file_trajectory.points[0].positions.size()); j++){
          point.positions[j]=file_trajectory.points[samples_curr-aprox_samples].positions[j];
          
          //evitamos variar el angulo de la pelvis si es en el sentido del pie apoyado
          if (traj_case==6 && j==6){
              if (point.positions[j]< initial_position.position[6]){ 
                point.positions[j]=initial_position.position[6];
              }

          }else if (traj_case==3 && j==6){
              if (point.positions[j]> initial_position.position[6]){ 
                point.positions[j]=initial_position.position[6];
              }
          }
      }
    }else if(samples_curr>=aprox_samples+traj_samples && samples_curr<total_samples){ //aproximacion lineal al 1er punto de caminata continua
      for (int j = 0; j < 7; j++){
        point.positions[j]=static_cast<double>(end_position.positions[j]+(samples_curr-aprox_samples-traj_samples)*Deltas_end[j]);
      }  

    }
    
    //Publicacion de joint_target (cada 10 ms)
    curr_joint_target_message.trajectory.points.push_back(point); 
    curr_joint_target_message.header.stamp=now();
    publisher_joints_target->publish(curr_joint_target_message);
    shared_data_.joint_target=curr_joint_target_message; //se guarda el target actual

    //Publicacion SP cables: setpoint en y,z y pelvisList
    auto pelvis_SP_msg = sensor_msgs::msg::JointState(); 
    pelvis_SP_msg.header.stamp=now();
    pelvis_SP_msg.name = {"pelvis_y","pelvis_z","pelvisList"};// [metros, metros, radianes]
    trajectory_msgs::msg::JointTrajectoryPoint new_point;

    if (samples_curr==0 && !future_cartesian_target.base_pelvis.empty() && (shared_data_.global_state.data==5 || shared_data_.global_state.data==8)){
       deriva_Y=future_cartesian_target.base_pelvis[0].y - shared_data_.cartesian_state.base_pelvis[0].y;
       RCLCPP_INFO(this->get_logger(), "Deriva acumulada Y: %f", deriva_Y);
    }
    new_point.positions.push_back(shared_data_.cartesian_state.base_pelvis[0].y+ deriva_Y); //se añade la deriva acumulada en Y
    new_point.positions.push_back(shared_data_.cartesian_state.base_pelvis[0].z);
    new_point.positions.push_back(curr_joint_target_message.trajectory.points[0].positions[6]*3.14159/180);
    pelvis_SP_msg.position = new_point.positions;
    publisher_pelvis_SP->publish(pelvis_SP_msg);

    //Publicacion Cartesian target con el estado actual + pelvis para seguimiento

    //Target cartesiano para todos los puntos (PARA REPRESENTACION HMI,SOLO SE USA BASE_PELVIS PARA EL FUNCIONAMIENTO)
    curr_cartesian_target.left_pelvis=shared_data_.cartesian_state.left_pelvis;
    curr_cartesian_target.right_pelvis=shared_data_.cartesian_state.right_pelvis;
    curr_cartesian_target.base_pelvis=shared_data_.cartesian_state.base_pelvis;
    curr_cartesian_target.left_hip=shared_data_.cartesian_state.left_hip;
    curr_cartesian_target.right_hip=shared_data_.cartesian_state.right_hip;
    curr_cartesian_target.left_knee=shared_data_.cartesian_state.left_knee;
    curr_cartesian_target.right_knee=shared_data_.cartesian_state.right_knee;
    curr_cartesian_target.left_ankle=shared_data_.cartesian_state.left_ankle;
    curr_cartesian_target.right_ankle=shared_data_.cartesian_state.right_ankle;
    curr_cartesian_target.left_heel=shared_data_.cartesian_state.left_heel;
    curr_cartesian_target.right_heel=shared_data_.cartesian_state.right_heel;
    curr_cartesian_target.left_toe=shared_data_.cartesian_state.left_toe;
    curr_cartesian_target.right_toe=shared_data_.cartesian_state.right_toe;
    curr_cartesian_target.header.stamp=now();
    publisher_cartesian_target->publish(curr_cartesian_target); 

    samples_curr=samples_curr+1;
    //Ejecucion final de cada csv una vez cumplidas todas las muestras totales
    // modificacion de modos marco y flags necesarias para seguir la maquina de estados    
    if (samples_curr>=total_samples){
      if(first_step==true){
        gait_control.data=true;
      }
      
      publisher_gaitcontrol_fb->publish(gait_control);
      samples_curr=0;
      std_msgs::msg::Float32 vel_X; 
      std_msgs::msg::Float32 pos_X; 
      std_msgs::msg::Float32 data1;
      std_msgs::msg::Int32 data;
      switch (traj_case){
        case 5:  //sit
          sit=true;
          //Marco velocidad cero
          data1.data=2; //control en velocidad
          publisher_ControlMode_Marco->publish(data1);
          vel_X.data=0; //velocidad 0
          publisher_velReference->publish(vel_X);
          //SENSOR POS OFF
          data1.data=5; //sensor OFF
          publisher_ControlMode_Marco->publish(data1);
          break;
        case 4:  // stand
          sit=false;
          //Marco velocidad cero
          data1.data=2; //control en velocidad
          publisher_ControlMode_Marco->publish(data1);
          vel_X.data=0; //velocidad 0
          publisher_velReference->publish(vel_X);
          //SENSOR POS OFF
          data1.data=5; //sensor OFF
          publisher_ControlMode_Marco->publish(data1);
          break;
        case 2:  // first step
          time_jt_received_ = std::chrono::steady_clock::now(); //se inicia el timer que permite obtener el %gait durante la trayectoria
          first_step=true;
          Xpelvis_prev=shared_data_.cartesian_state.base_pelvis[0].x; //se guarda la posicion inicial de la pelvis al empezar los pasos
          break;
        case 3:  // last stepR
          end=false; //flag de haber parado
          gait_control.data=true;         
          end100=false; //flag de haber parado
          end50=false; //flag de haber parado
          first_step=false;
          ciclos=0; //reinicio de contador de ciclos actual
          data.data=ciclos; 
          publisher_Ciclos_Actuales->publish(data); 
          //RCLCPP_INFO(this->get_logger(), "STOPPED");

          //Marco velocidad cero
          data1.data=2; //control en velocidad
          publisher_ControlMode_Marco->publish(data1);
          vel_X.data=0; //velocidad 0
          publisher_velReference->publish(vel_X);
          //SENSOR POS OFF
          data1.data=5; //sensor OFF
          publisher_ControlMode_Marco->publish(data1);
          break;    
        case 6:  // last stepL
          end=false; //flag de haber parado
          end100=false; //flag de haber parado
          end50=false; //flag de haber parado
          first_step=false;
          ciclos=0;
          data.data=ciclos; 
          publisher_Ciclos_Actuales->publish(data); 
          RCLCPP_INFO(this->get_logger(), "STOPPED");
          //Marco velocidad cero
          data1.data=2; //control en velocidad
          publisher_ControlMode_Marco->publish(data1);
          vel_X.data=0; //velocidad 0
          publisher_velReference->publish(vel_X);
          //SENSOR POS OFF
          data1.data=5; //sensor OFF
          publisher_ControlMode_Marco->publish(data1);
        break;  
        

      } 
    }
  }  
  return gait_control.data;
}

//CALLBACKS
//Para joints_trajectory, cartesian_trajectory y therapy requirements existen 2 variables de memoria diferentes. shared_data.XXX y shared_data.next_XXX
//De este modo las diferentes funciones como son el reescalado de las trayectorias de los CSV, la extraccion de los targets cada 10ms para enviar los setpoints
//pueden hacerse online u offline. Si existe algun cambio en alguno de estos topics se almacenan en shared_data.next_XXX, el reescalado en funcion de la velocidad
//por ejemplo se hace sobre esa memoria pero no se carga a shared_data.XXX hasta el momento deseado. Los cambios se hacen en los estados parados (STOP,SIT,STAND) o 
//o en los de caminata únicamente cuando se entra en un nuevo ciclo (heelstrike izquierdo)

//callback recepcion trayectoria cartesiana
void gaitControlNode::callback_cartesian_trajectory(const nimble_interfaces::msg::CartesianTrajectory& cartesian_trajectory_msg) {
  shared_data_.next_cartesian_trajectory = cartesian_trajectory_msg;
  if (shared_data_.cartesian_trajectory.base_pelvis.empty()){shared_data_.cartesian_trajectory=shared_data_.next_cartesian_trajectory;}
  
}

//callback recepcion estado actual exo cartesiano
void gaitControlNode::callback_cartesian_state(const nimble_interfaces::msg::CartesianTrajectory& cartesian_state_msg) {
  shared_data_.cartesian_state = cartesian_state_msg;
 
}


//callback recepcion trayectoria articular
void gaitControlNode::callback_joints_trajectory(const nimble_interfaces::msg::JointsTrajectory& joints_trajectory_msg) {
 
  if(!joints_trajectory_msg.trajectory.points.empty()){
    if(shared_data_.joints_trajectory.trajectory.points.empty()){
      shared_data_.joints_trajectory = joints_trajectory_msg;
    } 
    if (joints_trajectory_msg.new_indicator==true)// 
    { 
      shared_data_.next_joints_trajectory = joints_trajectory_msg;
      //En estados parados se carga directamente
      if(shared_data_.global_state.data!=3 && shared_data_.global_state.data!=4){
        shared_data_.joints_trajectory = joints_trajectory_msg;
      }  
    }
  }  
}

//callback estado articulaciones exo
void gaitControlNode::callback_joints_state(const sensor_msgs::msg::JointState & joints_state_msg) {
  shared_data_.joints_state = joints_state_msg;
     
}

void gaitControlNode::callback_execution_mode(const std_msgs::msg::Int32 & execution_mode_msg) {
  shared_data_.execution_mode = execution_mode_msg;
  
}

//callback contacto secuencia
void gaitControlNode::callback_contact_sequence(const trajectory_msgs::msg::JointTrajectory & contact_sequence_msg) {
  shared_data_.contact_sequence = contact_sequence_msg;
}

//callback requisitos de terapia (incluye Nºciclos y estado de interfaz)
void gaitControlNode::callback_therapy_requirements(const nimble_interfaces::msg::TherapyRequirements& therapy_requirements_msg) {

  //Therapy_requirements son los parametros que se usan realmente
  //Next_therapy requirements almacena el mensaje y lo carga a therapy_requirements cuando se inicie el siguiente ciclo durante la caminata 
  //o en el resto de estados directamente al estar parados

  //Comprobacion de que los parámetros son correctos
  bool correct_params_next=!therapy_requirements_msg.step_length==0 && !therapy_requirements_msg.speed==0 && !therapy_requirements_msg.step_height==0;
  
  if(correct_params_next){
    
    //Se compara con el mensaje anterior para no recalcular innecesariamente (tambien cuando no hay datos almacenados para primer mensaje)
    if (therapy_requirements_msg.speed!=shared_data_.next_therapy_requirements.speed || (shared_data_.therapy_requirements.step_length==0 && shared_data_.therapy_requirements.speed==0))// && th_req_received==false)
    { 
      //se almacena el mensaje para el siguiente ciclo y para el reescalado
      shared_data_.next_therapy_requirements = therapy_requirements_msg; 
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "______________________________________________________");	
 
      RCLCPP_INFO(this->get_logger(), "TRAJ. RESCALING (%2fm/s)",therapy_requirements_msg.speed);
      std::string package_path = ament_index_cpp::get_package_share_directory("nimble"); 
      package_path = package_path + "/csvs/";  
      
      int traj_case=2;
      std::string csv_file_path = package_path+"First_step_cantoso_R.csv";
      first_step_trajectory =rescale_csv_trajectory(traj_case, csv_file_path); 

      traj_case=3;
      csv_file_path = package_path+"Last_step_cantoso_R.csv";
      last_step_trajectoryR =rescale_csv_trajectory(traj_case, csv_file_path);
      
      traj_case=6;
      csv_file_path = package_path+"Last_step_cantoso_L.csv";
      last_step_trajectoryL =rescale_csv_trajectory(traj_case, csv_file_path);

      //En estados parados se carga directamente
      if(shared_data_.global_state.data!=3 && shared_data_.global_state.data!=4){
        shared_data_.therapy_requirements=shared_data_.next_therapy_requirements;
      }
    }  
    //En el primer mensaje se cargan directamente
    if( shared_data_.therapy_requirements.step_length==0 && shared_data_.therapy_requirements.speed==0){
      shared_data_.therapy_requirements=shared_data_.next_therapy_requirements;

    }
    
  }
    
}

//Recepcion de informacion del estado actual (maquina de estados)
void gaitControlNode::callback_global_state(const std_msgs::msg::Int32& global_state_msg){
  //ESTADOS:
  //  0-INICIO
  //  1-READY
  //  2-STAND
  //  3-CAMINATA CONTINUA
  //  4-CAMINATA CON LIMITE DE CICLOS
  //  5-STOP
  //  6-SIT
  //  7-MANUAL MODE

  if (global_state_msg.data==1){ //en modo start se cargan las trayectorias de sit y stand, que no dependen de ningun parametro de velocidad o paso (solo de velocidad angular maxima en el .hpp)
    int traj_case=4;
    std::string package_path = ament_index_cpp::get_package_share_directory("nimble"); 
    package_path = package_path + "/csvs/";  
    std::string csv_file_path = package_path+"Stand.csv";
    stand_trajectory =rescale_csv_trajectory(traj_case, csv_file_path);    

    traj_case=5;
    csv_file_path = package_path+"Sit.csv";
    sit_trajectory =rescale_csv_trajectory(traj_case, csv_file_path); 

  }     
  //si hay cambio de estado pero no es a STOP se carga la posicion actual del EXO en initial position. A partir de esta se ejecutan las trayectorias CSV
  //acercandose progresivamente antes para evitar saltos del EXO
  if (global_state_msg.data!=shared_data_.global_state.data && global_state_msg.data!=5 && global_state_msg.data!=7 && global_state_msg.data!=8){  
    //record initial position and add current pelvisList target
    initial_position = shared_data_.joints_state;
    // Ensure there is at least one point and at least 7 positions in the trajectory
    if (!shared_data_.joint_target.trajectory.points.empty() &&
    shared_data_.joint_target.trajectory.points[0].positions.size() >= 7)
    {
        double pelvis_position = shared_data_.joint_target.trajectory.points[0].positions[6];
        initial_position.position.push_back(pelvis_position);
    }

    //si pasamos de caminata sin ciclos a con limite de ciclos se reinicia el contador de ciclos
    if (shared_data_.global_state.data==3 && global_state_msg.data==4){
      ciclos=0;
      std_msgs::msg::Int32 data;
      data.data=ciclos; 
      publisher_Ciclos_Actuales->publish(data); } 
  }
  //Pasos a STOP. 
  if ((global_state_msg.data==5||global_state_msg.data==8) && shared_data_.global_state.data!=global_state_msg.data){
    //STOP por boton en la interfaz.La parada real (ultimo medio paso) se hace en el apoyo del siguiente pie
    //esto se distingue con las flags end50 y end100 en funcion del %gait al pulsar el boton. Se registra pero initial_position para la aproximacion progresiva
    //no se registrará hasta que se detecte el apoyo real (por % de gait no por sensor). Esto se hace en el callback_current_target.
    float curr_percent = get_step_percent();
    
    if (curr_percent<50){
      end50=true;
      end100=false;
      end=false;
    }
    else{
      end100=true;
      end50=false;
      end=false;
    }
    //STOP desde caminata con pasos limitados. Se fuerza el final al 100% de la marcha al cumplirse el ultimo ciclo y se registra la posicion para interpolar 
    if(shared_data_.global_state.data==4 && ciclos>=shared_data_.therapy_requirements.ciclos){
      end100=true;
      end=true;
      end50=false;
      //record initial position and add current pelvisList target
      initial_position = shared_data_.joints_state;
      // Ensure there is at least one point and at least 7 positions in the trajectory
      if (!shared_data_.joint_target.trajectory.points.empty() &&
      shared_data_.joint_target.trajectory.points[0].positions.size() >= 7)
      {
          double pelvis_position = shared_data_.joint_target.trajectory.points[0].positions[6];
          initial_position.position.push_back(pelvis_position);
      }
    }  
  }
  //memoria de estado actual
  shared_data_.global_state=global_state_msg;
}

void gaitControlNode::callback_pelvic_assist_level(const std_msgs::msg::Int32& pelvic_assist_level_msg){
  shared_data_.pelvic_assist_level=pelvic_assist_level_msg;
}

void gaitControlNode::callback_frame_assist_level(const std_msgs::msg::Int32& frame_assist_level_msg){
  shared_data_.frame_assist_level=frame_assist_level_msg;
}

//CALLBACK CLAVE, se ejecuta periodicamente segun Ts y publica el target actual del exo, cartesiano, set point para el robot por cables 
//y de velX para el marco. Segun los estados recurre a las trayectorias pregrabadas o a la ciclica en shared_data_.joints_trajectory
void gaitControlNode::callback_current_target() {

  // Si no estamos en execution_mode 4 Position Control, se rellena directamente el target con el valor actual de las articulaciones
  if (shared_data_.execution_mode.data != 4) {
    auto curr_joint_target_message = nimble_interfaces::msg::JointsTrajectory();
    curr_joint_target_message.trajectory.joint_names = {"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};
    curr_joint_target_message.header.stamp = now();
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.reserve(10);
    for (size_t i = 0; i < 6; ++i) {
      point.positions.push_back(shared_data_.joints_state.position[i]);
    }
    for (size_t i = 0; i < 4; ++i) {
      point.positions.push_back(0.0);
    }
    curr_joint_target_message.trajectory.points.push_back(point);   
    publisher_joints_target->publish(curr_joint_target_message); 
    shared_data_.joint_target = curr_joint_target_message; //se guarda el target actual       
    return;
  }
  //MODO START
  if (shared_data_.global_state.data==1){
    if (shared_data_.joints_state.position[1]>=80 && shared_data_.joints_state.position[4]>=80){sit=true;}
    else{sit=false;}

  }
  
   //_________MODO SIT______________________________________________
  if (shared_data_.global_state.data==6 &&sit==false){
    
    std_msgs::msg::Float32 vel_X;
    //si hay info cartesian_state de la pelvis
    if (!shared_data_.cartesian_state.base_pelvis.empty()){
      vel_X.data=(shared_data_.cartesian_state.base_pelvis[0].x-prev_state_X)/(joints_target_ts/1000)*60/(2*3.14159*0.065);
      prev_state_X=shared_data_.cartesian_state.base_pelvis[0].x;
      /*float alfa=0.2;
      prev_V = (alfa*vel_X.data) + ((1-alfa)*prev_V);
      vel_X.data=prev_V;*/
      publisher_velReference->publish(vel_X);
    }
    

    //Ejecutar CSV con aproximacion
    int traj_case=5;//indicador trayectoria CSV
    std_msgs::msg::Bool gait_control;
    gait_control.data=execute_jointmovement_from_csvfile(traj_case); 
    publisher_gaitcontrol_fb->publish(gait_control);
        
    
  } 

  //___________MODO STAND__________________________________________________ 
  if (shared_data_.global_state.data==2 && sit==true){
      
      //Ejecutar CSV con aproximacion
      int traj_case=4;//indicador trayectoria CSV
      std_msgs::msg::Bool gait_control;
      gait_control.data= execute_jointmovement_from_csvfile(traj_case);
      publisher_gaitcontrol_fb->publish(gait_control);
    
  } 

   //MODO STOP 
  if ((shared_data_.global_state.data==5 || shared_data_.global_state.data==8) && first_step== true && end==true){
   
    
    //MARCO VELOCIDAD NULA
    std_msgs::msg::Float32 data1;
    data1.data=2; //control en velocidad
    publisher_ControlMode_Marco->publish(data1);
    std_msgs::msg::Float32 vel_X;
    vel_X.data=(shared_data_.cartesian_state.base_pelvis[0].x-prev_state_X)/(joints_target_ts/1000)*60/(2*3.14159*0.065);
    prev_state_X=shared_data_.cartesian_state.base_pelvis[0].x;
    publisher_velReference->publish(vel_X);

    //SEGUIMIENTO SENSOR ON: Aquí se está ejecutando todavía el último paso
    //Se parará dentro de execute_CVS al completarlo
    data1.data=4; //control con sensor ON
    publisher_ControlMode_Marco->publish(data1);

    //Ejecutar CSV con aproximacion
    int traj_case;//indicador de tray. CSV dependiente del pie para ultimo paso
    if (end100==true){traj_case=3;} //pie derecho
    if (end50==true){traj_case=6;}//pie izquierdo
    std_msgs::msg::Bool gait_control;
    gait_control.data=execute_jointmovement_from_csvfile(traj_case);
    publisher_gaitcontrol_fb->publish(gait_control);
   
  }  
  
  //______________________MODO CAMINAR_________________________
  //Incluye primero la ejecucion del CSV de paso inicial con su aproximacion antes y despues
  
      //PRIMER PASO
    if ((shared_data_.global_state.data==3 || shared_data_.global_state.data==4) && first_step==false){
      end50=false;
      end100=false;
      /*//MARCO VELOCIDAD NULA
      std_msgs::msg::Float32 data1;
      std_msgs::msg::Float32 vel_X;
      vel_X.data=0;
      publisher_velReference->publish(vel_X);

      //SEGUIMIENTO SENSOR ON
      data1.data=4; //sensor optico
      publisher_ControlMode_Marco->publish(data1);*/
      
      //Ejecutar primer paso
      int traj_case=2;
      std_msgs::msg::Bool gait_control;
      gait_control.data=execute_jointmovement_from_csvfile(traj_case);
      publisher_gaitcontrol_fb->publish(gait_control);
     
    }

      //TRAYECTORIA CICLICA
      //Una vez en modo caminata se publican periodicamente (10ms): joints_target, SpeedReference y pelvis_SP (EXO, MARCO y CABLES). 
      //Además cartesian_target con toda la info cartesiana.
      //Se entra en este modo tambien en MODO STOP mientras se ejecuta el ultimo paso

    if ((shared_data_.global_state.data==3 || shared_data_.global_state.data==4 || ((shared_data_.global_state.data==5 || shared_data_.global_state.data==8) && end==false)) && first_step==true){
      
      //Variables para el topics a publicar
      auto curr_joint_target_message = nimble_interfaces::msg::JointsTrajectory();
      std::vector<float> phases;
      curr_joint_target_message.trajectory.joint_names={"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};
      
      //extraccion del porcentaje de marcha actual en funcion del tiempo transcurrido desde el final del primer paso.
      float curr_percent = get_step_percent();
      
      //Si MODO STOP solicitado antes del 50% (apoyo pie derecho). Se registra la posicion articular al apoyar el pie
      if ((shared_data_.global_state.data==5||shared_data_.global_state.data==8) && end50==true){
        if (curr_percent>50){
          //record initial position and add current pelvisList target
          initial_position = shared_data_.joints_state;
          // Ensure there is at least one point and at least 7 positions in the trajectory
          if (!shared_data_.joint_target.trajectory.points.empty() &&
          shared_data_.joint_target.trajectory.points[0].positions.size() >= 7)
          {
              double pelvis_position = future_joint_target.positions[6];
              initial_position.position.push_back(pelvis_position);
          }
          end=true;
          end100=false;}
      }
      //Se comprueba que existen las trayectorias para que no dé segmentation fault 
      if (!shared_data_.joints_trajectory.trajectory.points.empty() && !shared_data_.cartesian_trajectory.base_pelvis.empty()){ 

          //Condicion de fin de un ciclo. Se aumentan los contadores de ciclos y se permite la parada si estamos en MODO STOP.
          if (prev_index>curr_percent+90){
            ciclos=ciclos+1;
            ciclos_acumulados=ciclos_acumulados+1;
            //Muestra de ciclos por pantalla y publicacion
            if (shared_data_.global_state.data==4){RCLCPP_INFO(this->get_logger(), "Ciclo:%i",ciclos);}
            std_msgs::msg::Int32 data;
            data.data=ciclos; 
            publisher_Ciclos_Actuales->publish(data);
            data.data=ciclos_acumulados; 
            publisher_Ciclos_Acumulados->publish(data);
            //publicar avance 

            //CALCULO DE LA LONGITUD DEL PASO REAL
            float step_length=shared_data_.cartesian_state.base_pelvis[0].x-Xpelvis_prev; //se guarda la posicion de la pelvis al final del ciclo
            if (std::abs(step_length-shared_data_.step_length_medido.data)>0.005){
              RCLCPP_INFO(this->get_logger(), "Actual Step Length: %.2f m", step_length);
              shared_data_.step_length_medido.data=step_length;
            }  
            Xpelvis_prev=shared_data_.cartesian_state.base_pelvis[0].x;

            //Publicar datos paso real en funcion del joint_state y KM
            publisher_step_length_medido->publish(shared_data_.step_length_medido); //publicacion de la longitud del paso real            
            //avance en este ciclo
            //se permite la entrada de nuevavelocidad solo al reiniciar ciclos de marcha
            shared_data_.therapy_requirements=shared_data_.next_therapy_requirements;

            //Si MODO STOP solicitado entre 50%-100% (apoyo pie izquierdo) ó por fin de ciclos. Se registra la posicion articular al apoyar el pie 
            if (end100==true){
              //record initial position and add current pelvisList target
              initial_position = shared_data_.joints_state;
              // Ensure there is at least one point and at least 7 positions in the trajectory
              if (!shared_data_.joint_target.trajectory.points.empty() &&
              shared_data_.joint_target.trajectory.points[0].positions.size() >= 7)
              {
                  double pelvis_position = future_joint_target.positions[6];
                  initial_position.position.push_back(pelvis_position);
              }
              end=true;
              end50=false;
            }

            //IMPORTANTE:aquí se permite la entrada de nuevas trayecorias y/o velocidades, para solo modificar al reiniciar ciclos de marcha
            shared_data_.joints_trajectory=shared_data_.next_joints_trajectory;
            shared_data_.cartesian_trajectory=shared_data_.next_cartesian_trajectory;  


          }
            
          //Generacion de targets cartesianos, a través del modelo cinemático pasado por la trayectoria completa. 
          //El calcuclo DK se hace por servicio si se registra un cambio en los requisitos (step length,step_height o alguna medida del paciente)

          trajectory_msgs::msg::JointTrajectoryPoint curr_joint_target = get_joint_target_from_index(curr_percent,shared_data_.joints_trajectory.trajectory);

          //Target cartesiano para todos los puntos (PARA REPRESENTACION HMI,SOLO SE USA BASE_PELVIS PARA EL FUNCIONAMIENTO)
          curr_cartesian_target.left_pelvis=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_pelvis); 
          curr_cartesian_target.left_pelvis[0].x =curr_cartesian_target.left_pelvis[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_pelvis=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_pelvis); 
          curr_cartesian_target.right_pelvis[0].x =curr_cartesian_target.right_pelvis[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.base_pelvis =get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.base_pelvis);
          curr_cartesian_target.base_pelvis[0].x =curr_cartesian_target.base_pelvis[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.left_hip=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_hip); 
          curr_cartesian_target.left_hip[0].x =curr_cartesian_target.left_hip[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_hip=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_hip); 
          curr_cartesian_target.right_hip[0].x =curr_cartesian_target.right_hip[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.left_knee=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_knee); 
          curr_cartesian_target.left_knee[0].x =curr_cartesian_target.left_knee[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_knee=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_knee); 
          curr_cartesian_target.right_knee[0].x =curr_cartesian_target.right_knee[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.left_ankle=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_ankle); 
          curr_cartesian_target.left_ankle[0].x =curr_cartesian_target.left_ankle[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_ankle=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_ankle); 
          curr_cartesian_target.right_ankle[0].x =curr_cartesian_target.right_ankle[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.left_heel=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_heel); 
          curr_cartesian_target.left_heel[0].x =curr_cartesian_target.left_heel[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_heel=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_heel); 
          curr_cartesian_target.right_heel[0].x =curr_cartesian_target.right_heel[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.left_toe=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.left_toe); 
          curr_cartesian_target.left_toe[0].x =curr_cartesian_target.left_toe[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 

          curr_cartesian_target.right_toe=get_cartesian_target_from_index(curr_percent, shared_data_.cartesian_trajectory.right_toe); 
          curr_cartesian_target.right_toe[0].x =curr_cartesian_target.right_toe[0].x+ciclos*shared_data_.cartesian_trajectory.base_pelvis.back().x; 
          publisher_cartesian_target->publish(curr_cartesian_target);  


          //PUBLICACION SET POINTS      

          //JOINT TARGET EXO
          //Publicacion objetivo articular actual {"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};
          phases.push_back(curr_percent);
          curr_joint_target_message.phase.data = phases;
          curr_joint_target_message.header.stamp=now();
          curr_joint_target_message.trajectory.points.push_back(curr_joint_target);
          publisher_joints_target->publish(curr_joint_target_message);
          shared_data_.joint_target=curr_joint_target_message; //se guarda el target actual

          //Publicación de apoyos teóricos actuales
          if (!shared_data_.contact_sequence.points.empty()) {
              trajectory_msgs::msg::JointTrajectoryPoint curr_contact = get_joint_target_from_index(curr_percent,shared_data_.contact_sequence);
              auto curr_contact_msg = trajectory_msgs::msg::JointTrajectory();
              curr_contact_msg.header.stamp=now();
              curr_contact_msg.joint_names={"leftHeel","leftToe", "rightHeel", "rightToe"};
              curr_contact_msg.points.push_back(curr_contact);
              publisher_contact_target->publish(curr_contact_msg);
          }

          //CABLES: setpoint en y,z y pelvisList
          auto pelvis_SP_msg = sensor_msgs::msg::JointState(); 
          pelvis_SP_msg.header.stamp=now();
          pelvis_SP_msg.name = {"pelvis_y","pelvis_z","pelvisList"};// [metros, metros, radianes]
          trajectory_msgs::msg::JointTrajectoryPoint new_point;
          //Adelanto en porcentaje para actuar los cables antes de que se ejecute el paso (para Y y list)
                             
          float future_index= curr_percent+adelanto;
          if (future_index>100){future_index=future_index-100;} //no se puede superar el
          //RCLCPP_INFO(this->get_logger(), "percentaje:%f",future_index);
          future_cartesian_target.base_pelvis =get_cartesian_target_from_index(future_index, shared_data_.cartesian_trajectory.base_pelvis);
          future_joint_target = get_joint_target_from_index(future_index,shared_data_.joints_trajectory.trajectory);

          new_point.positions.push_back(future_cartesian_target.base_pelvis[0].y*shared_data_.pelvic_assist_level.data/100); //se escala segun nivel de asistencia
          new_point.positions.push_back(curr_cartesian_target.base_pelvis[0].z*shared_data_.pelvic_assist_level.data/100);
          new_point.positions.push_back(future_joint_target.positions[6]*3.14159/180);
          pelvis_SP_msg.position = new_point.positions;
          publisher_pelvis_SP->publish(pelvis_SP_msg);

          //MARCO 
          //Modo Velocidad:: seguimiento de cartesian_trajectory para la pelvis segun % de marcha actual
          std_msgs::msg::Float32 data1;
          /*data1.data=2; //control en velocidad
          publisher_ControlMode_Marco->publish(data1);*/
          //diferencial de avance en x filtrado
          std_msgs::msg::Float32 vel_X;
          vel_X.data=(curr_cartesian_target.base_pelvis[0].x-prev_X)/(joints_target_ts/1000)*60/(2*3.14159*0.065);
          float alfa=0.2;
          prev_V = (alfa*vel_X.data) + ((1-alfa)*prev_V);
          vel_X.data=prev_V*shared_data_.frame_assist_level.data/100; //se escala segun nivel de asistencia
          publisher_velReference->publish(vel_X);
          prev_X=curr_cartesian_target.base_pelvis[0].x;

          //sensor optico ON
          /*data1.data=4; 
          publisher_ControlMode_Marco->publish(data1);*/

          //actualizar indice previo de % marcha
          prev_index=curr_percent;
        }  
      }  
    }

}; //Name space

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<gaitControl::gaitControlNode>();
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}




