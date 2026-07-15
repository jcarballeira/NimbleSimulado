#ifndef EPOS_CAN_UTILS_H
#define EPOS_CAN_UTILS_H

#include <memory>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <chrono>

#include <atomic>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <functional>
#include <unordered_map>

namespace epos_can_utils {

    //Class for CANOpen communication with EPOS2 devices
    class CANOpenEpos2 {
        public:
            CANOpenEpos2();
            ~CANOpenEpos2();
            // Initialize CAN communication
            bool openCANCommunication(char can[], bool use_pdo = false, canid_t pdo_cob = 0x180);
            //Stop the reading thread and close CAN communication
            void closeCANCommunication();
            //NMT command
            bool send_nmt_command(uint8_t id, uint8_t command);
            //Wait for an specific COB-ID
            bool wait_until_COB_ID(uint8_t id, canid_t COB_ID, struct can_frame *frame_out = nullptr);
            //Get statusword
            bool get_statusword(uint8_t id, uint8_t& statusword_LowByte, uint8_t& statusword_HighByte);
            //Get controlword
            bool get_controlword(uint8_t id, uint8_t& controlword_LowByte, uint8_t& controlword_HighByte);
            //Set controlword
            bool set_controlword(uint8_t id, uint8_t controlword);
            //Check controlword
            bool check_controlword(uint8_t id, uint8_t& controlword, uint8_t mask1, uint8_t mask2);

            //Start NMT remote node
            bool start_nmt_remote_node(uint8_t id);
            //Enable motor sequence
            bool enable_motor(uint8_t id);
            //Disable motor sequence
            bool disable_motor(uint8_t id);

            //SDO commands
            bool read_encoder(uint8_t id, int& encoder_value);
            bool get_current(uint8_t id, short& current_value);
            bool get_operation_mode(uint8_t id, int8_t& operation_mode);
            bool set_operation_mode(uint8_t id, int8_t operation_mode);
            bool set_current(uint8_t id, short current_value);
            bool set_velocity(uint8_t id, long velocity_value);

            //PDO handling
            bool get_encoder_and_current(uint8_t node_id, int& encoder_value, short& current_value);
            
            //Initialization of predifined CAN frames
            void init_predefined_frames();

        private:
            //Read CAN messages continuously
            void readCANcontinuously();
            
            int can_socket_;  // CAN socket file descriptor
            struct sockaddr_can addr_;  // CAN address structure
            struct ifreq ifr_;  // Interface request structure
            canid_t frame_id;  // CAN ID for frames
            std::thread read_thread_; // Thread for reading CAN messages
            std::atomic<bool> read_th_running_; // Flag to control the reading thread
            int64_t timeout_ms; // Timeout for waiting for a specific COB-ID

            // For SDO handling
            std::mutex sdo_mutex_;
            std::condition_variable sdo_cv_;
            struct can_frame last_sdo_frame_;
            std::atomic<bool> sdo_received_;
            canid_t expected_sdo_cob_id_;

            // For PDO handling
            bool use_pdo_;
            canid_t pdo_cob_;
            std::mutex pdo_data_mutex_;
            std::unordered_map<uint8_t, std::pair<int, short>> pdo_data_;

            //CAN predefined frames
            struct can_frame frame_set_current;
            struct can_frame frame_set_velocity;
    };

    //EPOS2 - Mode operation states
    namespace OperationModes{
        static const int8_t InterpolatePosition = 7;
        static const int8_t HomingMode = 6;
        static const int8_t ProfileVelocity = 3;
        static const int8_t ProfilePosition = 1;
        static const int8_t Position = -1;
        static const int8_t Velocity = -2;
        static const int8_t Current = -3;
    }

}

#endif // EPOS_CAN_UTILS_H