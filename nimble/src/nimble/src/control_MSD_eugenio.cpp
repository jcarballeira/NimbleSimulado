#include <chrono>
#include <functional>
#include <memory>
#include <string>


#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "nimble_interfaces/msg/joints_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "mainwindow.h"
#include "articulaciones.h"
#include <QApplication>
#include <QTimer>
#include <QDebug>


extern Articulaciones Caderaderecha;
extern Articulaciones Caderaizquierda;
extern Articulaciones Rodilladerecha;
extern Articulaciones Rodillaizquierda;
extern Articulaciones Tobilloderecho;
extern Articulaciones Tobilloizquierdo;


using namespace std::chrono_literals;


//Estructura compartida para almacenar datos al recibir cada topic
struct SharedData {

    nimble_interfaces::msg::JointsTrajectory joints_target;
    sensor_msgs::msg::JointState joints_state;
    std_msgs::msg::Int32MultiArray assist_level;
    std_msgs::msg::Float32MultiArray interaction_torque;
    std_msgs::msg::ByteMultiArray FSR;
    // Add more fields as needed
    
};

//Nodo
class MSDControlNode : public rclcpp::Node
{
public:
    MSDControlNode() : Node("control_MSD")
    {	
    	//Possible internal parameters
        this->declare_parameter("contact_point", 1);
    	this->declare_parameter("param2", 2);
    	
        // Create a subscribers 
        subscriber_jointsTarget = create_subscription<nimble_interfaces::msg::JointsTrajectory>(
            "joints_target", 10,
            [this](const nimble_interfaces::msg::JointsTrajectory msg) {
                // Callback function that publishes the received Int64 message
                call_back_jointsTarget(msg);
            });
            
        subscriber_jointsState = create_subscription<sensor_msgs::msg::JointState>(
            "joints_state", 10,
            [this](const sensor_msgs::msg::JointState msg) {
                // Callback function that publishes the received Int64 message
                call_back_jointsState(msg);
            }); 

        subscriber_assist_level = create_subscription<std_msgs::msg::Int32MultiArray>(
            "assistLevel", 10,
            [this](const std_msgs::msg::Int32MultiArray msg) {
                
                call_back_assist_level(msg);
            });
            
         suscriber_interaction_torque = create_subscription<std_msgs::msg::Float32MultiArray>(
            "interactionTorque", 10,
            [this](const std_msgs::msg::Float32MultiArray msg) {
                
                call_back_interaction_torque(msg);
            });
            
         suscriber_FSR = create_subscription<std_msgs::msg::ByteMultiArray>(
            "FSR", 10,
            [this](const std_msgs::msg::ByteMultiArray msg) {
                
                call_back_FSR(msg);
            });  
            
                
        // Create a publisher
        publisher_jointsSP = create_publisher<sensor_msgs::msg::JointState>("jointsSP", 10);
        
        //Create wall timer to publish periodically (eliminar si no se usa)
        timer_ = this->create_wall_timer(100ms, std::bind(&MSDControlNode::timer_callback, this)); 
        
    }

private:

    //Instancias
    SharedData	shared_data_; //esteuctura de datos
    rclcpp::Subscription<nimble_interfaces::msg::JointsTrajectory>::SharedPtr subscriber_jointsTarget; //Subscriptores
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_jointsState;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscriber_assist_level;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr suscriber_interaction_torque;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr suscriber_FSR;
        
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_jointsSP;//publishers
    rclcpp::TimerBase::SharedPtr timer_; //timer (eliminar si no se usa)
   
    //Callbacks, funciones asociadas a la recepcion de cada topic   

    void call_back_jointsTarget(const nimble_interfaces::msg::JointsTrajectory & joints_target_msg) 
    {
        shared_data_.joints_target = joints_target_msg; //almacenamiento del mensaje en la estructira de datos

        // Asocia los datos recibidos a la variable trajectory de Articulaciones
        if (joints_target_msg.trajectory.points.size() > 0 &&
            joints_target_msg.trajectory.points[0].positions.size() >= 6)
        {

            Caderaderecha.trajectory = joints_target_msg.trajectory.points[0].positions[0];
            Rodilladerecha.trajectory = joints_target_msg.trajectory.points[0].positions[1];
            Tobilloderecho.trajectory = joints_target_msg.trajectory.points[0].positions[2];
            Caderaizquierda.trajectory = joints_target_msg.trajectory.points[0].positions[3];
            Rodillaizquierda.trajectory = joints_target_msg.trajectory.points[0].positions[4];
            Tobilloizquierdo.trajectory = joints_target_msg.trajectory.points[0].positions[5];

        }

        processData(); //llamada a la funcion de procesameinto
        
    }
    
    void call_back_jointsState(const sensor_msgs::msg::JointState & joints_state_msg) 
    {
        shared_data_.joints_state = joints_state_msg;

        if (joints_state_msg.name.size() != joints_state_msg.position.size()) {
                RCLCPP_ERROR(this->get_logger(), "El tamaño de name y position no coincide.");
                return;
            }

            // Recorrer todas las articulaciones y asignar posiciones a las variables correspondientes
            for (size_t i = 0; i < joints_state_msg.name.size(); ++i) {
                const std::string& joint_name = joints_state_msg.name[i];
                double position = joints_state_msg.position[i];

                if (joint_name == "hipR") {
                    Caderaderecha.position = position; // Asigna posición a Caderaderecha
                } else if (joint_name == "kneeR") {
                    Rodilladerecha.position = position; // Asigna posición a Rodilladerecha
                } else if (joint_name == "ankleR") {
                    Tobilloderecho.position = position; // Asigna posición a Tobilloderecho
                } else if (joint_name == "hipL") {
                    Caderaizquierda.position = position; // Asigna posición a Caderaizquierda
                } else if (joint_name == "kneeL") {
                    Rodillaizquierda.position = position; // Asigna posición a Rodillaizquierda
                } else if (joint_name == "ankleL") {
                    Tobilloizquierdo.position = position; // Asigna posición a Tobilloizquierdo
                }
            }

        processData();
    }
    
    void call_back_assist_level(const std_msgs::msg::Int32MultiArray & assist_level_msg)
    {
        if (assist_level_msg.data.size() >= 3) {  // Reemplaza 3 por el número de articulaciones que tengas
            Caderaderecha.assist_joint = assist_level_msg.data[0];
            Rodilladerecha.assist_joint = assist_level_msg.data[1];
            Tobilloderecho.assist_joint = assist_level_msg.data[2];
            Caderaizquierda.assist_joint = assist_level_msg.data[3];
            Rodillaizquierda.assist_joint = assist_level_msg.data[4];
            Tobilloizquierdo.assist_joint = assist_level_msg.data[5];
        } else {
            RCLCPP_WARN(this->get_logger(), "El mensaje assistLevel no tiene suficientes datos");
        }

        shared_data_.assist_level = assist_level_msg;
        processData();
    }

    
    void call_back_interaction_torque(const std_msgs::msg::Float32MultiArray & interaction_torque_msg) 
    {
        shared_data_.interaction_torque = interaction_torque_msg;
        processData();
    }
    
    void call_back_FSR(const std_msgs::msg::ByteMultiArray & FSR_msg) 
    {
        shared_data_.FSR = FSR_msg;
        processData();
    }
    
    //Funcion para procesamiento  
    void processData() {
        // Crea un mensaje de tipo JointState
        auto jointsSP_msg = sensor_msgs::msg::JointState();
        jointsSP_msg.header.stamp = this->now(); // Marca de tiempo

        // Nombres de las articulaciones
        jointsSP_msg.name = {"hipR", "kneeR", "ankleR", "hipL", "kneeL", "ankleL"};

        // Obtiene las posiciones desde los objetos Articulaciones
        jointsSP_msg.position = {
            Caderaderecha.nextposition,   // hipR
            Rodilladerecha.nextposition, // kneeR
            Tobilloderecho.nextposition, // ankleR
            Caderaizquierda.nextposition, // hipL
            Rodillaizquierda.nextposition, // kneeL
            Tobilloizquierdo.nextposition  // ankleL
        };

        //qDebug() << Rodilladerecha.position;
        //qDebug() << Rodilladerecha.trajectory;
        //qDebug() << jointsSP_msg.nextposition;

        // Publica el mensaje
        publisher_jointsSP->publish(jointsSP_msg);


        //RCLCPP_INFO(this->get_logger(), "Mensaje publicado con posiciones de las articulaciones.");
    }

    
    // Callback ejecutado cada cierto tiempo (eliminar si no se usa)
      void timer_callback()
  {
     	 
  } 
    
};

int main(int argc, char *argv[])
{
    try {
        rclcpp::init(argc, argv);
        auto node = std::make_shared<MSDControlNode>();

        QApplication a(argc, argv);
        MainWindow w;
        w.show();

        QTimer timer;
        QObject::connect(&timer, &QTimer::timeout, [node]() {
            rclcpp::spin_some(node);
        });
        timer.start(10);

        int ret = a.exec();

        rclcpp::shutdown();

        return ret;
    } catch (const std::exception &e) {
        std::cerr << "Exception caught: " << e.what() << std::endl;
        return -1;
    }
}

