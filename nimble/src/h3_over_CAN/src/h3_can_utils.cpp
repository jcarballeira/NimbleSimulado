#include "h3_can_utils/h3_can_utils.h"

namespace h3_can_utils
{
    int can_socket_;
    struct sockaddr_can addr_;
    struct ifreq ifr_;
    canid_t frame_id = 0x600;

    std::queue<struct can_frame> send_buffer;
    std::queue<struct can_frame> receive_buffer;
    std::mutex send_mutex;
    std::mutex receive_mutex;

    // Method to setup the desired CAN socket
    bool setup_can_socket(char can[])
    {
        can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_socket_ < 0)
        {
            std::cout << "Error opening CAN socket." << std::endl;
            return false;
        }

        std::strcpy(ifr_.ifr_name, can);
        if (ioctl(can_socket_, SIOCGIFINDEX, &ifr_) < 0)
        {
            close(can_socket_);
            std::cout << "Error getting CAN interface index." << std::endl;
            return false;
        }

        addr_.can_family = AF_CAN;
        addr_.can_ifindex = ifr_.ifr_ifindex;

        if (bind(can_socket_, (struct sockaddr *)&addr_, sizeof(addr_)) < 0)
        {
            std::cout << "Error binding CAN socket." << std::endl;
            return false;
        }

        return true;
    }

    // Method to close the CAN communication
    void close_can_communication()
    {
        close(can_socket_);
    }

    // Method to send the desired CAN frame
    bool send_frame(const struct can_frame &frame)
    {

        if (write(can_socket_, &frame, sizeof(frame)) != sizeof(frame))
        {
            // std::cout << "Failed to send." << std::endl;
            return false;
        }
        return true;
    }

    bool send_startReception()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 85; // CAN ID
        frame.can_dlc = 6;
        frame.data[0] = 0x03; // External can mode
        frame.data[1] = 0x00; // trigger output
        frame.data[2] = 0x00; // reserved1
        frame.data[3] = 0x00; // reserved2
        frame.data[4] = 0x00; // reserved3
        frame.data[5] = 0x00; // reserved4

        return send_frame(frame);
    }

    bool send_transparent()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 81; // CAN ID
        frame.can_dlc = 8;
        frame.data[0] = 0x00; // controlInterface
        frame.data[1] = 0x0C; // exoCommand
        frame.data[2] = 0x03; // rightHip_controlType
        frame.data[3] = 0x03; // rightKnee_controlType
        frame.data[4] = 0x03; // rightAnkle_controlType
        frame.data[5] = 0x03; // leftHip_controlType
        frame.data[6] = 0x03; // leftKnee_controlType
        frame.data[7] = 0x03; // leftAnkle_controlType

        return send_frame(frame);
    }

    bool send_release()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 81; // CAN ID
        frame.can_dlc = 8;
        frame.data[0] = 0x00; // controlInterface
        frame.data[1] = 0x0B; // exoCommand
        frame.data[2] = 0x04; // rightHip_controlType
        frame.data[3] = 0x04; // rightKnee_controlType
        frame.data[4] = 0x04; // rightAnkle_controlType
        frame.data[5] = 0x04; // leftHip_controlType
        frame.data[6] = 0x04; // leftKnee_controlType
        frame.data[7] = 0x04; // leftAnkle_controlType

        return send_frame(frame);
    }

    bool send_motorsOn()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 81; // CAN ID
        frame.can_dlc = 8;
        frame.data[0] = 0x00; // controlInterface
        frame.data[1] = 0x19; // exoCommand
        frame.data[2] = 0x01; // rightHip_controlType
        frame.data[3] = 0x01; // rightKnee_controlType
        frame.data[4] = 0x01; // rightAnkle_controlType
        frame.data[5] = 0x01; // leftHip_controlType
        frame.data[6] = 0x01; // leftKnee_controlType
        frame.data[7] = 0x01; // leftAnkle_controlType

        return send_frame(frame);
    }

    bool send_trunkAngle()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 81; // CAN ID
        frame.can_dlc = 8;
        frame.data[0] = 0x00; // controlInterface
        frame.data[1] = 0x47; // exoCommand
        frame.data[2] = 0x01; // rightHip_controlType
        frame.data[3] = 0x01; // rightKnee_controlType
        frame.data[4] = 0x01; // rightAnkle_controlType
        frame.data[5] = 0x01; // leftHip_controlType
        frame.data[6] = 0x01; // leftKnee_controlType
        frame.data[7] = 0x01; // leftAnkle_controlType

        return send_frame(frame);
    }

    bool send_SPTransmission(std::vector<double> jointSP)
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 72; // CAN ID
        frame.can_dlc = 6;
        frame.data[0] = int8_t(jointSP[0]); // rightHip_SP
        frame.data[1] = int8_t(jointSP[1]); // rightKnee_SP
        frame.data[2] = int8_t(jointSP[2]); // rightAnkle_SP
        frame.data[3] = int8_t(jointSP[3]); // leftHip_SP
        frame.data[4] = int8_t(jointSP[4]); // leftKnee_SP
        frame.data[5] = int8_t(jointSP[5]); // leftAnkle_SP

        return send_frame(frame);
    }

    bool send_assistanceLevel(std::vector<int> assistanceLevel)
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 76; // CAN ID
        frame.can_dlc = 6;
        frame.data[0] = int8_t(assistanceLevel[0]); // rightHip_assistancePerct
        frame.data[1] = int8_t(assistanceLevel[1]); // rightKnee_assistancePerct
        frame.data[2] = int8_t(assistanceLevel[2]); // rightAnkle_assistancePerct
        frame.data[3] = int8_t(assistanceLevel[3]); // leftHip_assistancePerct
        frame.data[4] = int8_t(assistanceLevel[4]); // leftKnee_assistancePerct
        frame.data[5] = int8_t(assistanceLevel[5]); // leftAnkle_assistancePerct

        return send_frame(frame);
    }

    bool send_sitdown()
    {
        // Create CAN frame and fill it
        struct can_frame frame;
        frame.can_id = 81; // CAN ID
        frame.can_dlc = 8;
        frame.data[0] = 0x00; // controlInterface
        frame.data[1] = 0x16; // exoCommand
        frame.data[2] = 0x01; // rightHip_controlType
        frame.data[3] = 0x01; // rightKnee_controlType
        frame.data[4] = 0x01; // rightAnkle_controlType
        frame.data[5] = 0x01; // leftHip_controlType
        frame.data[6] = 0x01; // leftKnee_controlType
        frame.data[7] = 0x01; // leftAnkle_controlType

        return send_frame(frame);
    }

    // Method to read an incoming frame
    bool read_can(struct can_frame &frame)
    {
        if (read(can_socket_, &frame, sizeof(frame)) > 0)
        {
            return true;
        }
        return false;
    }
}