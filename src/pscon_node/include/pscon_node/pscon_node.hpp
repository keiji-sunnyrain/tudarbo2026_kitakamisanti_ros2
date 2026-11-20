#pragma once
#include <atomic>
#include <cstdint>
#include "rclcpp/rclcpp.hpp"
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <iostream>
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "sensor_msgs/msg/joy.hpp"

class PsCon_Node : public rclcpp::Node{
public:
    PsCon_Node();
    ~PsCon_Node();
    std::thread worker_;
    std::atomic<bool> running_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr subscription_sequence;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subscription_joy;
    
private:
    void print_byte_binary(uint8_t value);
    void print_byte_binary64(uint64_t value);

    void pscon_thread();
    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void sequence_callback(const std_msgs::msg::UInt8::SharedPtr msg);

    std::atomic<int64_t> last_joy_ns_{0};
    float st_rx = 0.0f,st_ry = 0.0f,turn_st = 0.0f;
    float turn_speed = 0.0f;//旋回速度の大きさ(0.0〜1.0、axes[7]由来)
    float cross_bt[4] = {0,0,0,0};//上右左下
    int st_rx_data = 0,st_ry_data = 0;
    std::vector<int> bt_list;
    uint8_t sequence_data =0x00;
    uint64_t pub_print_pre = 0x0000000000000000;
};