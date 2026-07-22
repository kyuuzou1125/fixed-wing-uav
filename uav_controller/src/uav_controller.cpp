#include "uav_controller/uav_controller.hpp"

#include "sys/socket.h"
#include "netinet/in.h"
#include "arpa/inet.h"
#include <unistd.h>
#include <cstring>
#include <cmath>

namespace uav_controller
{

UavController::UavController():Node("uav_controller")
{
    _sub_control = this->create_subscription<uav_control_msgs::msg::UavControlMessage>("/uav_control",10,
                    [this](const uav_control_msgs::msg::UavControlMessage::SharedPtr msg){
                        controlCallback(msg);
                    });

    _pub_info = this->create_publisher<uav_info_msgs::msg::UavInfoMessages>("/uav_info",10);
    _pub_path = this->create_publisher<nav_msgs::msg::Path>("/uav_path",10);

    _timer = this->create_wall_timer(std::chrono::milliseconds(500),[this](){
                                                                        timerCallback();
                                                                    });

    _tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    RCLCPP_INFO(this->get_logger(),"UAV Controller Node is started");

    _send_thread = std::thread(&UavController::sendDataThread,this);
    _recv_thread = std::thread(&UavController::getDataThread,this);
}

UavController::~UavController()
{
    _running = false;
    if(_send_thread.joinable())
    {
        _send_thread.join();
    }
    if(_recv_thread.joinable())
    {
        _recv_thread.join();
    }
}

void UavController::controlCallback(const uav_control_msgs::msg::UavControlMessage::SharedPtr msg)
{
    std::lock_guard<std::mutex>lock(_data_mutex);
    _data_send_str = std::to_string(msg->roll) + ","
                        + std::to_string(msg->pitch) + ","
                        + std::to_string(msg->yaw) + ","
                        + std::to_string(msg->target_speed) + ","
                        + std::to_string(msg->flap) + ","
                        + std::to_string(msg->brakes_torque);
}

void UavController::timerCallback()
{
    double x_pose,y_pose,altitude,euler_x,euler_y,euler_z,speed_info;
    {
        std::lock_guard<std::mutex>lock(_data_mutex);
        x_pose = _xpose;
        y_pose = _ypose;
        altitude = _altitude;
        euler_x = _x_euler;
        euler_y = _y_euler;
        euler_z = _z_euler;
        speed_info = _speed_info;
    }

    auto info_msg = uav_info_msgs::msg::UavInfoMessages();
    info_msg.x_pose = x_pose;
    info_msg.y_pose = y_pose;
    info_msg.altitude = altitude;
    info_msg.euler_x = euler_x;
    info_msg.euler_y = euler_y;
    info_msg.euler_z = euler_z;
    info_msg.speed = speed_info;
    _pub_info->publish(info_msg);

    auto poseStamped = geometry_msgs::msg::PoseStamped();
    poseStamped.header.stamp = this->now();
    poseStamped.header.frame_id = "map";
    poseStamped.pose.position.x = x_pose;
    poseStamped.pose.position.y = y_pose;
    poseStamped.pose.position.z = altitude;

    auto euler_rad = std::array<double,3>{euler_x*M_PI / 180.0,
                                            euler_y*M_PI/180.0,
                                            euler_z*M_PI/180.0};
    auto q = eulerToQuaternion(euler_rad);

    poseStamped.pose.orientation.x = q[0];
    poseStamped.pose.orientation.y = q[1];
    poseStamped.pose.orientation.z = q[2];
    poseStamped.pose.orientation.w = q[3];

    _path.push_back(poseStamped);
    _msg_path.header.stamp = this->now();
    _msg_path.header.frame_id = "map";
    _msg_path.poses = _path;
    _pub_path->publish(_msg_path);

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->now();
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = x_pose;
    t.transform.translation.y = y_pose;
    t.transform.translation.z = altitude;
    t.transform.rotation.x = q[0];
    t.transform.rotation.y = q[1];
    t.transform.rotation.z = q[2];
    t.transform.rotation.w = q[3];
    _tf_broadcaster->sendTransform(t);
}

void UavController::sendDataThread()
{
    while(_running)
    {
        int sock = socket(AF_INET,SOCK_STREAM,0);
        if(sock<0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        sockaddr_in server_addr{};
        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(_port_send);
        inet_pton(AF_INET,_host.c_str(),&server_addr.sin_addr);

        if(connect(sock,reinterpret_cast<sockaddr*>(&server_addr),sizeof(server_addr))==0)
        {
            RCLCPP_INFO(this->get_logger(),"[INFO] Control Connection is established");
            while(_running)
            {
                std::string data_str;
                {
                    std::lock_guard<std::mutex> lock(_data_mutex);
                    data_str = _data_send_str;
                }
                if(send(sock,data_str.c_str(),data_str.length(),0)<0)
                {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        close(sock);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void UavController::getDataThread()
{
    int server_sock = socket(AF_INET,SOCK_STREAM,0);
    if(server_sock<0)
    {
        RCLCPP_INFO(this->get_logger(),"Failed to create server socket");
        return;
    }

    int opt = 1;
    setsockopt(server_sock,SOL_SOCKET,SO_REUSEADDR,&opt,sizeof(opt));

    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(_port_recv);

    if(bind(server_sock,reinterpret_cast<sockaddr*>(&server_addr),sizeof(server_addr))<0)
    {
        RCLCPP_ERROR(this->get_logger(),"Failed to bind server socket");
        close(server_sock);
        return;
    }

    listen(server_sock,1);

    while(_running)
    {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client_sock = accept(server_sock,reinterpret_cast<sockaddr*>(&client_addr),&client_len);

        if(client_sock<0)
        {
            continue;
        }

        RCLCPP_INFO(this->get_logger(),"[INFO] Data connection is established");

        char buffer[1024];
        while(_running)
        {
            memset(buffer,0,sizeof(buffer));
            int bytes = recv(client_sock,buffer,sizeof(buffer),-1);
            if(bytes<=0)
            {
                break;
            }

            std::string data(buffer);
            size_t pos = 0;
            std::vector<std::string> values;
            while((pos=data.find(","))!=std::string::npos)
            {
                values.push_back(data.substr(0,pos));
                data.erase(0,pos+1);
            }
            values.push_back(data);

            if(values.size()>=7)
            {
                std::lock_guard<std::mutex> lock(_data_mutex);
                try
                {
                    _xpose = std::stod(values[0]);
                    _ypose = std::stod(values[1]);
                    _altitude = std::stod(values[2]);
                    _x_euler = std::stod(values[3]);
                    _y_euler = std::stod(values[4]);
                    _z_euler = std::stod(values[5]);
                    _speed_info = std::stod(values[6]);
                }
                catch(const std::exception& e)
                {
                    std::cerr << e.what() << '\n';
                }
                
            }
        }
        close(client_sock);
    }
    close(server_sock);
}

std::array<double,4> UavController::eulerToQuaternion(const std::array<double,3>& euler)
{
    double roll = euler[0];
    double pitch = euler[1];
    double yaw = euler[2];

    double cy = std::cos(yaw * 0.5);
    double sy = std::sin(yaw * 0.5);
    double cp = std::cos(pitch * 0.5);
    double sp = std::sin(pitch * 0.5);
    double cr = std::cos(roll * 0.5);
    double sr = std::sin(roll * 0.5);

    std::array<double, 4> q;
    q[0] = cy * cp * cr + sy * sp * sr;
    q[1] = cy * cp * sr - sy * sp * cr;
    q[2] = sy * cp * sr + cy * sp * cr;
    q[3] = sy * cp * cr - cy * sp * sr;
    return q;
}

}