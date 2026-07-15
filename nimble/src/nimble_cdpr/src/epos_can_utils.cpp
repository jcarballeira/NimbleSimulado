#include "Epos2_can_utils/epos_can_utils.h"

namespace epos_can_utils {
    //Constructor for CANOpen Class
    CANOpenEpos2::CANOpenEpos2() {
        // Initialize CAN socket
        frame_id = 0x600; // Default frame ID for SDO requests
        init_predefined_frames(); // Initialize predefined CAN frames
        read_th_running_ = false; // Initialize flags and mutex
        // Timeout for waiting for a specific COB-ID
        timeout_ms = 5; // Default timeout in milliseconds
        
        sdo_received_ = false; // Flag to indicate if an SDO response has been received 
        expected_sdo_cob_id_ = 0; // Expected COB-ID for SDO responses
    }
    //Destructor for CANOpen Class
    CANOpenEpos2::~CANOpenEpos2() {
        if (read_th_running_) {
            // Close CAN communication
            closeCANCommunication();
        }
    }
    // Initialize CAN communication
    bool CANOpenEpos2::openCANCommunication(char can[], bool use_pdo, canid_t pdo_cob) {

        // Setup CAN socket
        can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_socket_ < 0) {
            //print fail message
            std::cout << "Error opening CAN socket." << std::endl;
            return false;
        }
        // Setup CAN socket interface
        std::strcpy(ifr_.ifr_name, can);
        if (ioctl(can_socket_, SIOCGIFINDEX, &ifr_) < 0) {
            close(can_socket_);
            //print fail message
            std::cout << "Error getting CAN interface index." << std::endl;
            return false;
        }
        // Bind CAN socket to the interface
        addr_.can_family = AF_CAN;
        addr_.can_ifindex = ifr_.ifr_ifindex;
        if (bind(can_socket_, (struct sockaddr *)&addr_, sizeof(addr_)) < 0) {
            //print fail message
            std::cout << "Error binding CAN socket." << std::endl;
            return false;
        }

        // Set the flag for using PDOs
        use_pdo_ = use_pdo;
        if (use_pdo_) {
            // Set the CAN ID for PDOs
            pdo_cob_ = pdo_cob; // Default frame ID for PDO requests
        } 
        

        // Set the flag to indicate that the reading thread is running
        read_th_running_ = true;
        //Start the reading thread
        read_thread_ = std::thread(&CANOpenEpos2::readCANcontinuously, this);
    
        return true;
    }

    //Read CAN messages continuously
    void CANOpenEpos2::readCANcontinuously() {
        struct can_frame frame;
        while (read_th_running_) {
            // Read CAN frame
            int bytes_read = read(can_socket_, &frame, sizeof(frame));
            if ( bytes_read > 0) {
                // Handle SDO response
                {
                    std::lock_guard<std::mutex> lock(sdo_mutex_);
                    if (frame.can_id == expected_sdo_cob_id_) {
                        last_sdo_frame_ = frame;
                        sdo_received_ = true;
                        sdo_cv_.notify_one();
                        continue;
                    }
                }

                // Handle PDO data
                if (use_pdo_) {
                    std::lock_guard<std::mutex> lock(pdo_data_mutex_);
                    // Check if the frame ID matches the PDO COB-ID
                    if ((frame.can_id & ~0x7F) == pdo_cob_) {
                        // Extract data from the PDO frame
                        uint8_t node_id = frame.can_id & 0x7F; // Node ID is in the lower 7 bits
                        int encoder_value = (frame.data[0] | (frame.data[1] << 8) |
                                             (frame.data[2] << 16) | (frame.data[3] << 24));
                        short current_value = (frame.data[4] | (frame.data[5] << 8));
                        // Store the data in the map
                        pdo_data_[node_id] = std::make_pair(encoder_value, current_value);
                    }
                }
            }
        }
    }

    // Stop the reading thread and close CAN communication
    void CANOpenEpos2::closeCANCommunication() {
        // Stop the reading thread
        read_th_running_ = false;
        if (read_thread_.joinable()) {
            read_thread_.join();
        }
        // Close CAN socket
        close(can_socket_);
    }

    //NMT command
    bool CANOpenEpos2::send_nmt_command(uint8_t id, uint8_t command) {
        struct can_frame frame;
        frame.can_id = 0x000;  // NMT command
        frame.can_dlc = 2;
        frame.data[0] = command;  // NMT command
        frame.data[1] = id;     // Node ID, 0 to all nodes
    
        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            //print fail message
            //std::cout << "Failed to send NMT command." << std::endl;
            return false;
        } 
        return true;
    }

    //Wait for an specific COB-ID
    bool CANOpenEpos2::wait_until_COB_ID(uint8_t id, canid_t COB_ID, struct can_frame *frame_out) {
        std::unique_lock<std::mutex> lock(sdo_mutex_);
        expected_sdo_cob_id_ = COB_ID + id;
        sdo_received_ = false;

        bool received = sdo_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this]() {
            return sdo_received_.load();
        });

        if (received && frame_out) {
            *frame_out = last_sdo_frame_;
        }

        return received;
        
    }

    //Get statusword
    bool CANOpenEpos2::get_statusword(uint8_t id, uint8_t& statusword_LowByte, uint8_t& statusword_HighByte){
        struct can_frame frame;
        struct can_frame frame_statusword;

        // Request Statusword
        frame_statusword.can_id = frame_id + id;  // CANopen ID
        frame_statusword.can_dlc = 8;
        frame_statusword.data[0] = 0x40; // SDO Read command
        frame_statusword.data[1] = 0x41; // Index LowByte: Object 0x6041 (Statusword)
        frame_statusword.data[2] = 0x60; // Index HighByte: Object 0x6041 (Statusword)
        frame_statusword.data[3] = 0x00; // Sub-index 0
        frame_statusword.data[4] = 0x00; //Reserved
        frame_statusword.data[5] = 0x00; //Reserved
        frame_statusword.data[6] = 0x00; //Reserved
        frame_statusword.data[7] = 0x00; //Reserved

        if (write(can_socket_, &frame_statusword, sizeof(frame_statusword)) != sizeof(frame_statusword)) {
            //print fail message
            std::cout << "Failed to request Statusword." << std::endl;
            return false;
        }

        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            statusword_LowByte= frame.data[4];
            statusword_HighByte= frame.data[5];
        } else {
            //print fail message
            std::cout << "Failed to receive Statusword." << std::endl;
            return false;
        }
        return true;
    }

    //Get controlword
    bool CANOpenEpos2::get_controlword(uint8_t id, uint8_t& controlword_LowByte, uint8_t& controlword_HighByte){
        struct can_frame frame;
        struct can_frame frame_controlword;

        // Request Controlword
        frame_controlword.can_id = frame_id + id;  // CANopen ID
        frame_controlword.can_dlc = 8;
        frame_controlword.data[0] = 0x40; // SDO Read command
        frame_controlword.data[1] = 0x40; // Index LowByte: Object 0x6040 (Control word)
        frame_controlword.data[2] = 0x60; // Index HighByte: Object 0x6040 (Control word)
        frame_controlword.data[3] = 0x00; // Sub-index 0
        frame_controlword.data[4] = 0x00; //Reserved
        frame_controlword.data[5] = 0x00; //Reserved
        frame_controlword.data[6] = 0x00; //Reserved
        frame_controlword.data[7] = 0x00; //Reserved

        if (write(can_socket_, &frame_controlword, sizeof(frame_controlword)) != sizeof(frame_controlword)) {
            //print fail message
            std::cout << "Failed to request Controlword." << std::endl;
            return false;
        }

        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            controlword_LowByte= frame.data[4];
            controlword_HighByte= frame.data[5];
        } else {
            //print fail message
            std::cout << "Failed to receive Controlword." << std::endl;
            return false;
        }
        return true;
    }

    //Set controlword
    bool CANOpenEpos2::set_controlword(uint8_t id, uint8_t controlword) {
        struct can_frame frame;
        frame.can_id = frame_id + id;  // CANopen ID
        frame.can_dlc = 8;
        frame.data[0] = 0x2B;        // SDO command: Write 2-byte
        frame.data[1] = 0x40;        // Index LowByte: Control word (0x6040)
        frame.data[2] = 0x60;        // Index HighByte: Control word (0x6040)
        frame.data[3] = 0x00;        // Sub-index
        frame.data[4] = controlword; // LowByte Controlword: Value to control motor
        frame.data[5] = 0x00;        // HighByte Controlword: Reserved
        frame.data[6] = 0x00;        //Reserved
        frame.data[7] = 0x00;        //Reserved
        
        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            //print fail message
            std::cout << "Failed to send control word." << std::endl;
            return false;
        }

        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            //std::cout << "can_id " << std::hex << frame.can_id << " Data[0] " << std::hex << static_cast<int>(frame.data[0]) << std::endl;
        } else {
            //print fail message
            std::cout << "Failed to set controlword." << std::endl;
            return false;
        }
        return true;
    }

    //Check controlword
    bool CANOpenEpos2::check_controlword(uint8_t id, uint8_t& controlword, uint8_t mask1, uint8_t mask2) {
        // force the control word's bits we want to change and leave the rest
        // mask1: bits que queremos forzar a un valor los ponemos en 1, el resto en 0
        // mask2: bits que queremos a 0 y a 1 los dejamos con esos valores, el resto los ponemos a 0 
        uint8_t controlword_HighByte;
        if (!get_controlword(id, controlword, controlword_HighByte)) {
            return false;
        }

        controlword = (controlword & ~mask1) | mask2;

        return true;
    }

    //Start NMT remote node
    bool CANOpenEpos2::start_nmt_remote_node(uint8_t id) {
        //Reset comunications with NMT remote node (0x82), reset node (0x81)
        if (!send_nmt_command(id, 0x82)) {
            //print fail message
            std::cout << "Failed to send NMT reset command." << std::endl;
            return false;
        }
        //Wait boot up message 0x700
        if (!wait_until_COB_ID(id, 0x700)) {
            //print fail message
            std::cout << "Failed to wait for boot up message." << std::endl;
            return false;
        }
        //Start NMT remote node
        if (!send_nmt_command(id, 0x01)) {
            //print fail message
            std::cout << "Failed to send NMT start command." << std::endl;
            return false;
        }
        return true;
    }
    // Enable motor sequence
    bool CANOpenEpos2::enable_motor(uint8_t id) {
        //status word Low Byte
        uint8_t statusword_LowByte;
        //status word High Byte
        uint8_t statusword_HighByte;

        //control word
        uint8_t controlword;

        //Get Initial statusword
        if (!get_statusword(id, statusword_LowByte, statusword_HighByte)) {
            return false;
            //print fail message
            std::cout << "Failed to get initial statusword." << std::endl;
        }


        //Check if motor is in fault (bit 3 of statusword_LowByte is 1)
        if (statusword_LowByte & 0b00001000) {
            // Request fault reset
            if (!check_controlword(id, controlword, 0b10000000, 0b10000000)) {
                //print fail message
                std::cout << "Failed to check control word." << std::endl;
                return false;
            }
            if (!set_controlword(id, controlword)) {
                return false;
            }
        }

        // Init controlword
        //Print message--- DEBUGGING PURPOSES-- DELETE LATER
        //std::cout << "Init controlword" << std::endl;
        if (!check_controlword(id, controlword, 0b10000010, 0b00000000)) {
            //print fail message
            std::cout << "Failed to check control word." << std::endl;
            return false;
        }
        if (!set_controlword(id, controlword)) {
            //print fail message
            std::cout << "Failed to send init control word." << std::endl;
            return false;
        }
    
        // Controlword: Value to Shutdown
        //Print message--- DEBUGGING PURPOSES-- DELETE LATER
        //std::cout << "Shutdown controlword" << std::endl;
        if (!check_controlword(id, controlword, 0b10000111, 0b00000110)) {
            //print fail message
            std::cout << "Failed to check control word." << std::endl;
            return false;
        }
        if (!set_controlword(id, 0x06)) {
            //print fail message
            std::cout << "Failed to send shutdown control word." << std::endl;
            return false;
        }
    
        // Controlword: Value to Switch On
        //Print message--- DEBUGGING PURPOSES-- DELETE LATER
        //std::cout << "Switch on controlword" << std::endl;
        if (!check_controlword(id, controlword, 0b10000111, 0b00000111)) {
            //print fail message
            std::cout << "Failed to check control word." << std::endl;
            return false;
        }
        if (!set_controlword(id, 0x07)) {
            //print fail message
            std::cout << "Failed to send switch on control word." << std::endl;
            return false;
        }

        // Controlword: Value to Switch On & Enable Operation
        //Print message--- DEBUGGING PURPOSES-- DELETE LATER
        //std::cout << "Switch on & enable controlword" << std::endl;
        if (!check_controlword(id, controlword, 0b10001111, 0b00001111)) {
            //print fail message
            std::cout << "Failed to check control word." << std::endl;
            return false;
        }
        if (!set_controlword(id, 0x0F)) {
            //print fail message
            std::cout << "Failed to send switch on & enable control word." << std::endl;
            return false;
        }
        return true;
    }

    // Disable motor sequence
    bool CANOpenEpos2::disable_motor(uint8_t id) {
        //status word Low Byte
        uint8_t statusword_LowByte;
        //status word High Byte
        uint8_t statusword_HighByte;
        //control word
        uint8_t controlword;
        
        //verify that the motor is enabled
        if (!get_statusword(id, statusword_LowByte, statusword_HighByte)) {
            //print fail message
            std::cout << "Failed to get statusword." << std::endl;
            return false;
        }

        //Check if motor is enabled (bit 2 of statusword_LowByte is 1)
        if (statusword_LowByte & 0b00000100) {
            // Controlword: Value to Disable Operation
            if (!check_controlword(id, controlword, 0b10001111, 0b00000111)) {
                //print fail message
                std::cout << "Failed to check control word." << std::endl;
                return false;
            }
            if (!set_controlword(id, controlword)) {
                //print fail message
                std::cout << "Failed to send disable operation control word." << std::endl;
                return false;
            }

            //Controlword: Value to disable voltage
            if (!check_controlword(id, controlword, 0b10000010, 0b00000000)) {
                //print fail message
                std::cout << "Failed to check control word." << std::endl;
                return false;
            }
            if (!set_controlword(id, controlword)) {
                //print fail message
                std::cout << "Failed to send disable voltage control word." << std::endl;
                return false;
            }
        }

        return true;
    }

    //SDO command - Read encoder position
    bool CANOpenEpos2::read_encoder(uint8_t id, int& encoder_value) {
        struct can_frame frame;
    
        // Request encoder position
        frame.can_id = frame_id + id;  // CANopen ID
        frame.can_dlc = 8;
        frame.data[0] = 0x40; // SDO Read command
        frame.data[1] = 0x64; // Index LowByte: Object 0x6064 (Position actual value)
        frame.data[2] = 0x60; // Index HighByte: Object 0x6064 (Position actual value)
        frame.data[3] = 0x00; // Sub-index 0
        frame.data[4] = 0x00; //Reserved
        frame.data[5] = 0x00; //Reserved
        frame.data[6] = 0x00; //Reserved
        frame.data[7] = 0x00; //Reserved
    
        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            //print fail message
            //std::cout << "Failed to request encoder position." << std::endl;
            return false;
        }
    
        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            encoder_value = frame.data[4] | (frame.data[5] << 8) |
                            (frame.data[6] << 16) | (frame.data[7] << 24);
        } else {
            //print fail message
            //std::cout << "Failed to receive encoder position." << std::endl;
            return false;
        }

        return true;
    }
    //SDO command - Read Actual Current
    bool CANOpenEpos2::get_current(uint8_t id, short& current_value) {
        struct can_frame frame;
    
        frame.can_id = frame_id + id;  // CANopen ID
        frame.can_dlc = 8;
        frame.data[0] = 0x40; // SDO Read command
        frame.data[1] = 0x78; // Index LowByte: Object 0x6078 (Current actual value)
        frame.data[2] = 0x60; // Index HighByte: Object 0x6078 (Current actual value)
        frame.data[3] = 0x00; // Sub-index 0
        frame.data[4] = 0x00; //Reserved
        frame.data[5] = 0x00; //Reserved
        frame.data[6] = 0x00; //Reserved
        frame.data[7] = 0x00; //Reserved
    
        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            return false;
        }
    
        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            current_value = frame.data[4] | (frame.data[5] << 8);
        } else {
            //print fail message
            //std::cout << "Failed to receive current." << std::endl;
            return false;
        }

        return true;
    }
    //SDO command - Read actual operation mode
    bool CANOpenEpos2::get_operation_mode(uint8_t id, int8_t& operation_mode) {
        struct can_frame frame;
    
        frame.can_id = frame_id + id;  // CANopen ID
        frame.can_dlc = 8;
        frame.data[0] = 0x40; // SDO Read command
        frame.data[1] = 0x60; // Index LowByte: Object 0x6060 (Modes of operation)
        frame.data[2] = 0x60; // Index HighByte: Object 0x6060 (Modes of operation)
        frame.data[3] = 0x00; // Sub-index 0
        frame.data[4] = 0x00; //Reserved
        frame.data[5] = 0x00; //Reserved
        frame.data[6] = 0x00; //Reserved
        frame.data[7] = 0x00; //Reserved

        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            //print fail message
            //std::cout << "Failed to request operation mode." << std::endl;
            return false;
        }

        // Wait for response
        if (wait_until_COB_ID(id, 0x580, &frame)) {
            operation_mode = frame.data[4];
        } else {
            //print fail message
            std::cout << "Failed to receive operation mode." << std::endl;
            return false;
        }
        return true;
    }
    //SDO command - Write operation mode
    bool CANOpenEpos2::set_operation_mode(uint8_t id, int8_t operation_mode) {
        struct can_frame frame;
    
        // Configurar el frame CAN
        frame.can_id = frame_id + id;   // CANopen ID para SDO Write (0x600 + Node ID)
        frame.can_dlc = 8;              // Longitud de los datos (8 bytes)
        frame.data[0] = 0x2F;           // SDO Write command (0x2F para escribir 1 byte, 0x2B para 2 bytes, 0x23 para 4 bytes)
        frame.data[1] = 0x60;           // Index LowByte: Object 0x6060 (Modes of operation)
        frame.data[2] = 0x60;           // Index HighByte: Object 0x6060 (Modes of operation)
        frame.data[3] = 0x00;           // Sub-index 0
        frame.data[4] = operation_mode; // Dato a escribir (1 byte)
        frame.data[5] = 0x00;           // Reservado
        frame.data[6] = 0x00;           // Reservado
        frame.data[7] = 0x00;           // Reservado
    
        // Enviar el frame CAN
        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            //print fail message
            //std::cout << "Failed to send operation mode." << std::endl;
            return false;  // Error al enviar el frame
        }
    
        // Esperar la respuesta del dispositivo
        if (!wait_until_COB_ID(id, 0x580)) {
            //print fail message
            //std::cout << "Failed to set operation mode." << std::endl;
            return false;
        }
        return true;
    }
    //SDO command - Write current reference in mA (THE MOTOR MUST BE IN CURRENT MODE)
    bool CANOpenEpos2::set_current(uint8_t id, short current_value) {
        // Configurar el frame CAN
        frame_set_current.can_id = frame_id + id;                // CANopen ID para SDO Write (0x600 + Node ID)
        frame_set_current.data[4] = current_value & 0xFF;        // Dato a escribir (primer byte)
        frame_set_current.data[5] = (current_value >> 8) & 0xFF; // Dato a escribir (segundo byte)
    
        // Enviar el frame CAN
        if (write(can_socket_, &frame_set_current, sizeof(frame_set_current)) != sizeof(frame_set_current)) {
            return false;  // Error al enviar el frame
        }
    
        // Esperar la respuesta del dispositivo
        if (!wait_until_COB_ID(id, 0x580)) {
            //print fail message
            //std::cout << "Failed to set current." << std::endl;
            return false;
        }
        return true;
    }
    //SDO command - Write velocity reference in RPM (THE MOTOR MUST BE IN VELOCITY MODE)
    bool CANOpenEpos2::set_velocity(uint8_t id, long velocity_value) {
        // Configurar el frame CAN
        frame_set_velocity.can_id = frame_id + id;                     // CANopen ID para SDO Write (0x600 + Node ID)
        frame_set_velocity.data[4] = velocity_value & 0xFF;         // Dato a escribir (primer byte)
        frame_set_velocity.data[5] = (velocity_value >> 8) & 0xFF;  // Dato a escribir (segundo byte)
        frame_set_velocity.data[6] = (velocity_value >> 16) & 0xFF; // Dato a escribir (tercer byte)
        frame_set_velocity.data[7] = (velocity_value >> 24) & 0xFF; // Dato a escribir (cuarto byte)
    
        // Enviar el frame CAN
        if (write(can_socket_, &frame_set_velocity, sizeof(frame_set_velocity)) != sizeof(frame_set_velocity)) {
            return false;  // Error al enviar el frame
        }
    
        // Esperar la respuesta del dispositivo
        if (!wait_until_COB_ID(id, 0x580)) {
            //print fail message
            //std::cout << "Failed to set velocity." << std::endl;
            return false;
        }
        return true;
    }
    // Get encoder and current values using PDO
    bool CANOpenEpos2::get_encoder_and_current(uint8_t node_id, int& encoder_value, short& current_value) {
        std::lock_guard<std::mutex> lock(pdo_data_mutex_);
        auto it = pdo_data_.find(node_id);
        if (it != pdo_data_.end()) {
            encoder_value = it->second.first;
            current_value = it->second.second;
            return true;
        }
        //print fail message
        //std::cout << "PDO data not available for node ID: " << static_cast<int>(node_id) << std::endl;
        return false;
    }
    //Initialization of predifined CAN frames
    void CANOpenEpos2::init_predefined_frames() {
        // Set current frame
        frame_set_current.can_id = frame_id;   // CANopen ID para SDO Write (0x600 + Node ID)
        frame_set_current.can_dlc = 8;         // Longitud de los datos (8 bytes)
        frame_set_current.data[0] = 0x2B;      // SDO Write command (0x2F para escribir 1 byte, 0x2B para 2 bytes, 0x23 para 4 bytes)
        frame_set_current.data[1] = 0x30;      // Index LowByte: Object 0x2030 (Current Mode Setting Value)
        frame_set_current.data[2] = 0x20;      // Index HighByte: Object 0x2030 (Current Mode Setting Value)
        frame_set_current.data[3] = 0x00;      // Sub-index 0
        frame_set_current.data[4] = 0x00;      // Dato a escribir (primer byte)
        frame_set_current.data[5] = 0x00;      // Dato a escribir (segundo byte)
        frame_set_current.data[6] = 0x00;      // Reservado
        frame_set_current.data[7] = 0x00; 
        //Set velocity frame
        frame_set_velocity.can_id = frame_id;  // CANopen ID para SDO Write (0x600 + Node ID)
        frame_set_velocity.can_dlc = 8;        // Longitud de los datos (8 bytes)
        frame_set_velocity.data[0] = 0x23;     // SDO Write command (0x2F para escribir 1 byte, 0x2B para 2 bytes, 0x23 para 4 bytes)
        frame_set_velocity.data[1] = 0x6B;     // Index LowByte: Object 0x206B (Velocity Mode Setting Value)
        frame_set_velocity.data[2] = 0x20;     // Index HighByte: Object 0x206B (Velocity Mode Setting Value)
        frame_set_velocity.data[3] = 0x00;     // Sub-index 0
        frame_set_velocity.data[4] = 0x00;     // Dato a escribir (primer byte)
        frame_set_velocity.data[5] = 0x00;     // Dato a escribir (segundo byte)
        frame_set_velocity.data[6] = 0x00;     // Dato a escribir (tercer byte)
        frame_set_velocity.data[7] = 0x00;     // Dato a escribir (cuarto byte)  
    }
}