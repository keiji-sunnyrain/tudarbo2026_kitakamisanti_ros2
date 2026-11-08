#include "rclcpp/rclcpp.hpp"
#include <stdlib.h>
#include <math.h>
#include "can_node/can_node.hpp"
#include <linux/spi/spidev.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <cstdint>
#include <iostream>

/* CANノード
スマホコントローラー
↓rosブリッジ,テザリング
↓/joy
canノード←STMからオドメトリ
↓can通信
stm基盤
*/

int main(int argc,char **argv){
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Can_Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}