#ifndef UDPINTERFACE_H
#define UDPINTERFACE_H

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/logging.hpp"

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <vector>
#include <linux/can.h>
#include <linux/can/raw.h>
#include "radar_type.hpp"
#include "xtool.hpp"

// #include "CanMsgsPubSubTypes.h"
namespace udp
{
    const int32_t MAX_UDP_RECV_FRAME_LEN = 13;
#define CAN_FRAME_SIZE 16
    class SocketUDP
    {
    public:
        SocketUDP();
        ~SocketUDP();
        void Shutdown();
        // void init(const rclcpp::Node::SharedPtr &node);
        void InitNode(const std::shared_ptr<rclcpp::Node> &node);
        rclcpp::Logger logger_ = rclcpp::get_logger("SocketUDP");
        rclcpp::Node::SharedPtr node_;

        int Init1(const char *recv_ip, int recv_port, const char *send_ip, int send_port);
        int Init2(const char *recv_ip, int recv_port, const char *send_ip, int send_port);
        int Init3(const char *recv_ip, int recv_port, const char *send_ip, int send_port);
        int Init4(const char *recv_ip, int recv_port, const char *send_ip, int send_port);
        int Start();
        void Stop();
        int Receive(std::vector<can_frame> *const frame, int32_t *const frame_num, int socket_fd);
        int Send(const CanFrameHasco &frame, int socket_fd, struct sockaddr_in &address);

        template <typename T>
        int Receive(T *const data, int socket_fd)
        {
            if (!is_started_1)
            {
                RCLCPP_INFO(logger_, "is_started_1 is false");

                return -1;
            }
            // else
            // {
            //     RCLCPP_INFO(logger_, "is_started_1 is true");
            // }

            struct sockaddr_in sender_address;
            socklen_t sender_address_len = sizeof(sender_address);

            int nbytes = recvfrom(socket_fd, data, sizeof(T), 0, (struct sockaddr *)&sender_address, &sender_address_len);

            if (nbytes < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    // 没有数据可读，退出循环
                    return -1;
                }
                else
                {
                    perror("Receive");
                    return -1;
                }
            }
            else if (nbytes == 0)
            {
                return -1;
            }
            else
            {
                // if (DataConfig::GetInstance().params_->alone_mcu.is_print_log)
                // {
                //     std::cout << "socket_fd:" << socket_fd << " , ~~~len = " << nbytes << ":size(T) = " << sizeof(T) << std::endl;
                // }

                return nbytes;
            }
        }

        template <typename T>
        int SendToMCU(T *const data)
        {
            int nbytes = sendto(socket_fd_1, data, sizeof(T), 0, (struct sockaddr *)&send_address_1, sizeof(send_address_1));
            if (nbytes < 0)
            {
                perror("Send");
                return -1;
            }
            return nbytes;
        }

    public:
        int test = 123;
        int socket_fd_1;
        int socket_fd_2;
        int socket_fd_3;
        int socket_fd_4;
        struct sockaddr_in recv_address_1;
        struct sockaddr_in recv_address_2;
        struct sockaddr_in recv_address_3;
        struct sockaddr_in recv_address_4;
        struct sockaddr_in send_address_1;
        struct sockaddr_in send_address_2;
        struct sockaddr_in send_address_3;
        struct sockaddr_in send_address_4;
        bool is_started_1;
        bool is_started_2;
        bool is_started_3;
        bool is_started_4;
        char buffer[1300];
    };

}

#endif
