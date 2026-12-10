#pragma once//防止当前头文件在同一个编译单元中被重复包含

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include "flight_state.hpp"
#include <chrono>
#include <px4_msgs/msg/vehicle_local_position.hpp>


class FC01Reader : public rclcpp::Node
{
    
public://表示下面声明的成员具有公有访问权限
    FC01Reader();

    bool is_status_fresh() const;

    bool is_armed() const;



private:

    FlightState state_;

    void status_callback(
        const px4_msgs::msg::VehicleStatus::SharedPtr msg
    );

    void print_status() const;

    void print_local_position() const;


    px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr local_position_;//用来长期持有 ROS 2 订阅者对象。在 ROS 2 里，如果订阅者不存进类的成员变量里，构造函数一结束它就会被销毁，节点就成“聋子”收不到任何消息了

    std::chrono::steady_clock::time_point local_position_received_at_{};
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr
    local_position_subscription_;


    rclcpp::TimerBase::SharedPtr status_timer_;




    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr 
        status_subscription_;





};













