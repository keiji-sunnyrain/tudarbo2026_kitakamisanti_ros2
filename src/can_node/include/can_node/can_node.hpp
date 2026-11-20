#pragma once
#include "rclcpp/rclcpp.hpp"
#include <linux/spi/spidev.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <cstdint>
#include <atomic>
#include <chrono>
#include <iostream>
#include "std_msgs/msg/u_int64.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

typedef struct{
    int x;
    int y;
}Pos_data;


class Can_Node : public rclcpp::Node{
public:
    Can_Node();
    ~Can_Node();
    std::thread worker_;
    std::atomic<bool> running_;
    rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr publisher_;
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr wheel_delta_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr subscription_lider;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscription_gain;

private:
    void rpi_spi_set();
    void MCP2517FD_spi(uint8_t comand,uint16_t address,int data_langh);
    void MCP2517FD_spi_write(uint16_t address,int data_langh);
    void MCP2517FD_spi_read(uint16_t address,int data_langh);
    void copy_data(int data_langh);
    void MCP2517FD_set();
    void can_T(uint16_t can_id,int can_data_langh);
    void can_R(int read_data_lengh);
    void print_byte_binary(uint8_t value);
    void ball_pos_analise();

    void can_thread();
    void con_callback(const std_msgs::msg::UInt64::SharedPtr msg);
    void lider_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void gain_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
    
    //can関連↓
    uint8_t rx_data[20];
    uint8_t tx_data[20];
    uint8_t send_data[22];//書き込みデータ
    uint8_t read_data[22];//読み込み込みデータ

    uint16_t fifo1_emp_address;//FIFO1空アドレス 12bit
    uint8_t can_send_data[10] = {};//CAN送信データ 8byte
    uint16_t fifo2_readable_address;//FIFO2読むべきアドレス 12bit
    uint8_t can_read_data[10] = {};//CAN受信データ 8byte;

    float location[2] = {0,0};//位置座標{x,y}

    struct spi_ioc_transfer tr;
    int spi_fd;
    
    std::atomic<int64_t> last_rx_ns_{0};
    uint8_t bt_data = 0;//RT LT RB LB A B X Y
    uint8_t cross_data = 0;//左 右
    uint8_t turn_speed_data;//旋回速度の大きさ(0〜100、bit40-47由来)
    uint64_t ps_data = 0;
    uint8_t sequence_data;
    Pos_data ball_pos; //ボール土台中心座標
    uint8_t ato_inturupt;//

    int lider_on = 0;//0:OFF 1:ON
    int arm_send_ok = 0;//0:送信可 1:返信待ち

    // can_T()はcan_thread()の中でしか呼ばない方針(共有バッファ・SPIバスを複数スレッドから
    // 同時に触らないため)。lider_callback/gain_callbackはここに値を置くだけにする
    bool lider_pending_ = false;
    float lider_x_ = 0.0f;
    float lider_y_ = 0.0f;
    bool gain_pending_ = false;
    int gain_idx_ = 0;
    float gain_value_ = 0.0f;
};