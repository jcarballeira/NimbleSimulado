#ifndef H3_CAN_UTILS_H
#define H3_CAN_UTILS_H

#include <memory>
#include <thread>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <chrono>
#include <iostream>
#include <poll.h>
#include <vector>
#include <queue>
#include <mutex>

namespace h3_can_utils
{
    bool setup_can_socket(char can[]);
    void close_can_communication();
    bool send_frame(const struct can_frame &frame);
    bool send_startReception();
    bool send_transparent();
    bool send_release();
    bool send_motorsOn();
    bool send_trunkAngle();
    bool send_SPTransmission(std::vector<double> jointSP);
    bool send_assistanceLevel(std::vector<int> assistanceLevel);
    bool send_sitdown();
    bool read_can(struct can_frame &frame);
}

#endif // H3_CAN_UTILS_H