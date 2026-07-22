#ifndef UAV_CONTROLLER__UAV_CONTROLLER_HPP_
#define UAV_CONTROLLER__UAV_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <uav_info_msgs/msg/uav_info_messages.hpp>
#include <uav_control_msgs/msg/uav_control_message.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>

namespace uav_controller
{
    class UavController:public rclcpp::Node
    {
    public:
        explicit UavController();
        ~UavController();

    private:
        void controlCallback(const uav_control_msgs::msg::UavControlMessage::SharedPtr msg);
        void timerCallback();

        //TCP thread
        void sendDataThread();
        void getDataThread();

        //tool function
        std::array<double,4> eulerToQuaternion(const std::array<double,3>& euler);

        rclcpp::Subscription<uav_control_msgs::msg::UavControlMessage>::SharedPtr _sub_control;
        rclcpp::Publisher<uav_info_msgs::msg::UavInfoMessages>::SharedPtr _pub_info;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr _pub_path;
        rclcpp::TimerBase::SharedPtr _timer;

        std::unique_ptr<tf2_ros::TransformBroadcaster> _tf_broadcaster;
        
        //path data
        std::vector<geometry_msgs::msg::PoseStamped> _path;
        nav_msgs::msg::Path _msg_path;

        //TCP
        std::thread _send_thread;
        std::thread _recv_thread;
        std::atomic<bool> _running{true};

        const std::string _host{"127.0.0.1"};
        const int _port_send{14000};
        const int _port_recv{14000};

        //shared_data
        std::mutex  _data_mutex;
        std::string _data_send_str{"0.0,0.0,0.0,0.0"};

        //uav status
        double _xpose{0.0};
        double _ypose{0.0};
        double _altitude{0.0};
        double _x_euler{0.0};
        double _y_euler{0.0};
        double _z_euler{0.0};
        double _speed_info{0.0};

    };
}


#endif