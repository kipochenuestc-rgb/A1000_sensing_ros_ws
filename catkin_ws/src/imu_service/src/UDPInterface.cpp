#include "UDPInterface.hpp"
#include <fcntl.h>
// #include "hlog.hpp"

namespace udp
{

    SocketUDP::SocketUDP()
    {
        socket_fd_1 = -1;
        is_started_1 = false;
    }

    SocketUDP::~SocketUDP()
    {
        Stop();
    }

    
    int SocketUDP::Init1(const char *recv_ip, int recv_port, const char *send_ip, int send_port)
    {
        RCLCPP_INFO(logger_, "Init1 recv_ip:%s,recv_port:%d,send_ip:%s,send_port:%d",
                    recv_ip, recv_port, send_ip, send_port);

        socket_fd_1 = socket(AF_INET, SOCK_DGRAM, 0);
        if (socket_fd_1 < 0)
        {
            // LOG(ERROR) << "create socket_fd_1 failed" << std::endl;
            RCLCPP_ERROR(logger_, "create socket_fd_1 failed~");
            return -1;
        }else{
            RCLCPP_INFO(logger_, "create socket_fd_1 success socket_fd_1:%d ",socket_fd_1);
        }

        // 限制阻塞接收的等待时间，拔掉网线或底盘停发后也能正常退出。
        struct timeval receive_timeout {0, 200000};
        if (setsockopt(socket_fd_1, SOL_SOCKET, SO_RCVTIMEO,
                       &receive_timeout, sizeof(receive_timeout)) != 0) {
            close(socket_fd_1);
            socket_fd_1 = -1;
            return -1;
        }
        recv_address_1.sin_family = AF_INET;
        recv_address_1.sin_port = htons(recv_port);
        recv_address_1.sin_addr.s_addr = inet_addr(recv_ip);

        send_address_1.sin_family = AF_INET;
        send_address_1.sin_port = htons(send_port);
        send_address_1.sin_addr.s_addr = inet_addr(send_ip);
#if 0
    int flags = fcntl(socket_fd_1, F_GETFL, 0);
    if (flags < 0) return -1;
    if (fcntl(socket_fd_1, F_SETFL, flags | O_NONBLOCK) < 0) return -1;
#endif
        return 0;
    }

  

    int SocketUDP::Start()
    {
        RCLCPP_INFO(logger_, " SocketUDP Start");

        if (bind(socket_fd_1, (struct sockaddr *)&recv_address_1, sizeof(recv_address_1)) < 0)
        {
            RCLCPP_ERROR(logger_, "socket_fd_1 bind failed : %s", strerror(errno)  );
            return -1;
        }
        else{
            RCLCPP_INFO(logger_, "socket_fd_1 bind success!");
        }
        is_started_1 = true;

        return 0;
    }

    void SocketUDP::Stop()
    {
        RCLCPP_INFO(logger_, "SocketUDP Stop");
        if (socket_fd_1 >= 0) {
            close(socket_fd_1);
            socket_fd_1 = -1;
        }
        is_started_1 = false;
       
    }

    int SocketUDP::Send(const CanFrameHasco &frame, int socket_fd, struct sockaddr_in &address)
    {
        uint8_t buffer[CAN_FRAME_SIZE];
        std::memcpy(buffer, &frame, sizeof(can_frame));
        int nbytes = sendto(socket_fd, buffer, sizeof(buffer), 0, (struct sockaddr *)&address, sizeof(address));
        if (nbytes < 0)
        {
            perror("Send");
            return -1;
        }
        return nbytes;
    }
   
}
