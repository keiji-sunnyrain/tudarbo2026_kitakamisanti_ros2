#include "pscon_node/pscon_node.hpp"
#include <linux/spi/spidev.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <cstdint>
#include <chrono>
#include <iostream>
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "sensor_msgs/msg/joy.hpp"

constexpr int64_t PUBLISH_PERIOD_MS = 50;
constexpr int64_t JOY_TIMEOUT_MS = 200;

PsCon_Node::PsCon_Node() : Node("pscon_node"){
  RCLCPP_INFO(this->get_logger(),"pscon node start");
  running_ = true;
  bt_list.assign(9, 0);   // /joy未受信でもpscon_threadのbt_list[0..8]アクセスが範囲内になるようガード（[8]=吸着）
  publisher_ =
        this->create_publisher<std_msgs::msg::UInt64>("pscon_data",10);
  subscription_joy =
        this->create_subscription<sensor_msgs::msg::Joy>("/joy",10,std::bind(&PsCon_Node::joy_callback,this,std::placeholders::_1));
  subscription_sequence =
        this->create_subscription<std_msgs::msg::UInt8>("/sequence",10,std::bind(&PsCon_Node::sequence_callback,this,std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(),"pscon set done");
  worker_ = std::thread(&PsCon_Node::pscon_thread, this);
}

PsCon_Node::~PsCon_Node(){
  RCLCPP_INFO(this->get_logger(),"pscon node end");
  running_ = false;
  if (worker_.joinable()){
    worker_.join();
  }
  RCLCPP_INFO(this->get_logger(),"Thread end");
}

void PsCon_Node::pscon_thread(){
  printf("thred start\r\n");
  auto last_publish = std::chrono::steady_clock::now();
  while (running_ == true){
    std::this_thread::sleep_for(std::chrono::microseconds(10000));
    //[4]seqence [3]st_rx [2]st_ry [1]cross [0]bt
    uint64_t pub_print;
    std_msgs::msg::UInt64 pub_msg;
    pub_print = 0x0000000000000000;
    pub_print |= (((uint64_t)((0xFF&(uint8_t)(st_rx_data)))<<(8*3)));
    pub_print |= (((uint64_t)((0xFF&(uint8_t)(st_ry_data)))<<(8*2)));
    for (int i = 0; i < 8; i++){
      pub_print |= ((bt_list[i]&0x01)<<i);
    }
    if ((int)(turn_st) == -1){
      pub_print |= ((0x01)<<8);
    }
    if ((int)(turn_st) == 1){
      pub_print |= ((0x01)<<9);
    }
    if ((int)(cross_bt[0]) == 1){
      pub_print |= ((0x01)<<15);
    }
    if ((int)(cross_bt[1]) == 1){
      pub_print |= ((0x01)<<14);
    }
    if ((int)(cross_bt[2]) == 1){
      pub_print |= ((0x01)<<13);
    }
    if ((int)(cross_bt[3]) == 1){
      pub_print |= ((0x01)<<12);
    }
    
    pub_print |= ((uint64_t)(sequence_data&0xFF)<<32);

    // 旋回速度の大きさ(0.0〜1.0)を0〜100のbyteにスケールしてbit40-47に詰める
    uint8_t turn_speed_byte = (uint8_t)(turn_speed*100.0f);
    pub_print |= ((uint64_t)(turn_speed_byte&0xFF)<<40);

    const auto now = std::chrono::steady_clock::now();
    const auto last_joy_ns = last_joy_ns_.load();
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    // /joy途絶時は送信を止める。
    const bool joy_recent = last_joy_ns != 0 &&
      std::chrono::nanoseconds(now_ns - last_joy_ns) <= std::chrono::milliseconds(JOY_TIMEOUT_MS);
    const bool changed = pub_print_pre != pub_print;
    if (joy_recent && (changed || now - last_publish >= std::chrono::milliseconds(PUBLISH_PERIOD_MS))){
      pub_msg.data = pub_print;
      publisher_->publish(pub_msg);
      last_publish = now;
    }
    if (changed){
      pub_print_pre = pub_print;
      print_byte_binary64(pub_print);
    }
    // printf("cross:%f\r\n",cross_bt);
  }
}

void PsCon_Node::joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg){
  last_joy_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
  st_rx = msg->axes[4];
  st_ry = msg->axes[5];
  turn_st = msg->axes[6];
  turn_speed = msg->axes[7];//旋回速度の大きさ(0.0〜1.0)
  st_rx_data = st_rx*-100;
  st_ry_data = st_ry*100;
  bt_list = msg->buttons;
  cross_bt[0] = msg->axes[0];
  cross_bt[1] = msg->axes[1];
  cross_bt[2] = msg->axes[2];
  cross_bt[3] = msg->axes[3];
}

void PsCon_Node::sequence_callback(const std_msgs::msg::UInt8::SharedPtr msg){
  sequence_data = msg->data;
}

void PsCon_Node::print_byte_binary(uint8_t value){
  //bit表示
  for(int i = 7; i >= 0; i--){
    printf("%d", (value >> i) & 0x01);
  }
  printf("\r\n");
}

void PsCon_Node::print_byte_binary64(uint64_t value){
  //bit表示
  for(int i = 63; i >= 0; i--){
    printf("%d", (int)((value >> i) & 0x01));
  }
  printf("\r\n");
}