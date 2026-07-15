#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <boost/tokenizer.hpp>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nimble_interfaces/msg/measurements.hpp"
#include "nimble_interfaces/msg/therapy_requirements.hpp"
#include "nimble_interfaces/srv/traj_generator_service.hpp"

#include <memory>

void generate_trajectory(const std::shared_ptr<nimble_interfaces::srv::TrajGeneratorService::Request> request,
          std::shared_ptr<nimble_interfaces::srv::TrajGeneratorService::Response>      response)
{   float step_length=request->therapy_requirements.step_length;
    float step_height=request->therapy_requirements.step_height;
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "______________________________________________________");	
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Incoming request");
    std::string package_path = ament_index_cpp::get_package_share_directory("nimble"); 
    package_path= package_path + "/csvs/";
    std::string csv_file_path;          
    if (step_length<0.42){
       RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Height:%f",step_height);
      if (step_height<=0.051){csv_file_path=package_path+"40_05.csv"; }
      if (step_height>0.051 && step_height<0.10){csv_file_path = package_path+"40_08.csv"; }
      if (step_height>=0.10 && step_height<0.125){csv_file_path = package_path+"40_10.csv";}
      if (step_height>=0.125 && step_height<0.15){csv_file_path = package_path+"40_12.csv";}
      if (step_height>=0.15 && step_height<0.175){csv_file_path = package_path+"40_15.csv";}
      if (step_height>=0.175 && step_height<0.20){csv_file_path = package_path+"40_17.csv";}
      if (step_height>=0.20 && step_height<0.225){csv_file_path = package_path+"40_20.csv";}
      if (step_height>=0.225 && step_height<0.25){csv_file_path = package_path+"40_22.csv";}
      if (step_height>=0.25 && step_height<0.275){csv_file_path = package_path+"40_25.csv";}
      if (step_height>=0.275 && step_height<0.30){csv_file_path = package_path+"40_27.csv";}
      if (step_height>=0.30 && step_height<0.325){csv_file_path = package_path+"40_30.csv";}
      if (step_height>=0.325 && step_height<0.35){csv_file_path = package_path+"40_32.csv";}
      if (step_height>=0.35 && step_height<0.375){csv_file_path = package_path+"40_35.csv";}
      if (step_height>=0.375 && step_height<0.40){csv_file_path = package_path+"40_37.csv";}
      if (step_height>=0.40 && step_height<0.425){csv_file_path = package_path+"40_40.csv";}
      if (step_height>=0.425){csv_file_path = package_path+"40_45.csv";}

    }else if (step_length>0.42 && step_length<0.48){
      if (step_height<=0.051){csv_file_path=package_path+"45_05.csv"; }
      if (step_height>0.051 && step_height<0.10){csv_file_path = package_path+"45_08.csv"; }
      if (step_height>=0.10 && step_height<0.125){csv_file_path = package_path+"45_10.csv";}
      if (step_height>=0.125 && step_height<0.15){csv_file_path = package_path+"45_12.csv";}
      if (step_height>=0.15 && step_height<0.175){csv_file_path = package_path+"45_15.csv";}
      if (step_height>=0.175 && step_height<0.20){csv_file_path = package_path+"45_17.csv";}
      if (step_height>=0.20 && step_height<0.225){csv_file_path = package_path+"45_20.csv";}
      if (step_height>=0.225 && step_height<0.25){csv_file_path = package_path+"45_22.csv";}
      if (step_height>=0.25 && step_height<0.275){csv_file_path = package_path+"45_25.csv";}
      if (step_height>=0.275 && step_height<0.30){csv_file_path = package_path+"45_27.csv";}
      if (step_height>=0.30 && step_height<0.325){csv_file_path = package_path+"45_30.csv";}
      if (step_height>=0.325 && step_height<0.35){csv_file_path = package_path+"45_32.csv";}
      if (step_height>=0.35 && step_height<0.375){csv_file_path = package_path+"45_35.csv";}
      if (step_height>=0.375 && step_height<0.40){csv_file_path = package_path+"45_37.csv";}
      if (step_height>=0.40 && step_height<0.425){csv_file_path = package_path+"45_40.csv";}
      if (step_height>=0.425){csv_file_path = package_path+"45_45.csv";}

    }else if (step_length>0.48) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Height:%f",step_height);
      if (step_height<=0.051){csv_file_path=package_path+"50_05.csv"; }
      if (step_height>0.051 && step_height<0.10){csv_file_path = package_path+"50_08.csv"; }
      if (step_height>=0.10 && step_height<0.125){csv_file_path = package_path+"50_10.csv";}
      if (step_height>=0.125 && step_height<0.15){csv_file_path = package_path+"50_12.csv";}
      if (step_height>=0.15 && step_height<0.175){csv_file_path = package_path+"50_15.csv";}
      if (step_height>=0.175 && step_height<0.201){csv_file_path = package_path+"50_17.csv";}
      if (step_height>=0.20 && step_height<0.225){csv_file_path = package_path+"50_20.csv";}
      if (step_height>=0.225 && step_height<0.25){csv_file_path = package_path+"50_22.csv";}
      if (step_height>=0.25 && step_height<0.275){csv_file_path = package_path+"50_25.csv";}
      if (step_height>=0.275 && step_height<0.30){csv_file_path = package_path+"50_27.csv";}
      if (step_height>=0.30 && step_height<0.325){csv_file_path = package_path+"50_30.csv";}
      if (step_height>=0.325 && step_height<0.35){csv_file_path = package_path+"50_32.csv";}
      if (step_height>=0.35 && step_height<0.375){csv_file_path = package_path+"50_35.csv";}
      if (step_height>=0.375 && step_height<0.40){csv_file_path = package_path+"50_37.csv";}
      if (step_height>=0.40 && step_height<0.425){csv_file_path = package_path+"50_40.csv";}
      if (step_height>=0.425){csv_file_path = package_path+"50_45.csv";}
    } 
    std::string text=csv_file_path;
    size_t pos = text.find(package_path);
    if (pos != std::string::npos) {
        text.erase(pos, package_path.length());
    } 
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loaded Traj.: %s", text.c_str());
    std::ifstream file(csv_file_path);
    std::cout << "Attempting to open file: " << text << std::endl;


    // Check if the file is opened successfully
    if (!file.is_open()) {
            RCLCPP_ERROR(rclcpp::get_logger("joint_trajectory_publisher"), "Error opening the file.");
    throw std::runtime_error("Error opening the file.");
        }
        
        // Create a JointTrajectory message
        auto joint_trajectory = std::make_shared<trajectory_msgs::msg::JointTrajectory>();

        // Initialize JointTrajectory message
        //trajectory_msgs::msg::JointTrajectory joint_trajectory;
        joint_trajectory->joint_names = {"hipR","kneeR", "ankleR", "hipL", "kneeL", "ankleL", "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"};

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
            joint_trajectory->points.push_back(point);
        }

        // Close the file
        file.close();
        
    response->joints_trajectory = *joint_trajectory;                 
  
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("traj_generator_service");

  rclcpp::Service<nimble_interfaces::srv::TrajGeneratorService>::SharedPtr service =
    node->create_service<nimble_interfaces::srv::TrajGeneratorService>("traj_generator_service", &generate_trajectory);

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Trajectory Generator Service: Ready.");

  rclcpp::spin(node);
  rclcpp::shutdown();
}

