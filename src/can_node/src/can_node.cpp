#include "can_node/torobo_can_id.h"
#include "can_node/can_node.hpp"
#include <linux/spi/spidev.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <cstdint>
#include <iostream>
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

Can_Node::Can_Node() : Node("can_manu_node"){
  RCLCPP_INFO(this->get_logger(),"Can_manu node start");
  running_ = true;
  publisher_ =
        this->create_publisher<std_msgs::msg::UInt16>("can_data",10);
  wheel_delta_pub_ =
        this->create_publisher<std_msgs::msg::Int16MultiArray>("wheel_deltas",10);
  subscription_ =
        this->create_subscription<std_msgs::msg::UInt64>("pscon_data",10,std::bind(&Can_Node::con_callback,this,std::placeholders::_1));
  subscription_lider =
        this->create_subscription<geometry_msgs::msg::PointStamped>("/circle_center",10,std::bind(&Can_Node::lider_callback,this,std::placeholders::_1));
  subscription_gain =
        this->create_subscription<std_msgs::msg::Float32MultiArray>("/robot/pid_gain",10,std::bind(&Can_Node::gain_callback,this,std::placeholders::_1));
  rpi_spi_set();
  RCLCPP_INFO(this->get_logger(),"spi done");
  worker_ = std::thread(&Can_Node::can_thread, this);
}

Can_Node::~Can_Node(){
  RCLCPP_INFO(this->get_logger(),"Can node end");
  running_ = false;
  if (worker_.joinable()){
    worker_.join();
  }
  RCLCPP_INFO(this->get_logger(),"Thread end");
}

void Can_Node::can_thread(){
  printf("thred start\r\n");
  MCP2517FD_set();
  printf("setted!\r\n");
  can_send_data[0] = 0x00;
  can_send_data[1] = 0x00;
  can_send_data[2] = 0x00;
  arm_send_ok = 0;
  // std_msgs::msg::UInt16 tx_msg;
  // publisher_->publish(tx_msg);
  while (running_ == true){
    std::this_thread::sleep_for(std::chrono::microseconds(10000));
    can_R(7);
    // [0]0b00000011:アーム→ラズパイ 0b00001100:ベル直→ラズパイ
    // [1]0b00001111:完了返信
    if (arm_send_ok==1 && (((can_read_data[0]&0xFF)==0b00000011)||((can_read_data[0]&0xFF)==0b00001100)) && ((can_read_data[1]&0xFF)==0b00001111)){
      printf("arm_ok\r\n");
      arm_send_ok = 0;
      can_read_data[0]=0x00;
      can_read_data[1]=0x00;
    }
    // [0]0b01100000:足回り(f446re_motor_run)→ラズパイ オドメトリ報告(R/L/Bのパルス差分、int16×3)
    else if ((can_read_data[0]&0xFF) == 0b01100000){
      int16_t dR = (int16_t)(((can_read_data[1]&0xFF) << 8) | (can_read_data[2]&0xFF));
      int16_t dL = (int16_t)(((can_read_data[3]&0xFF) << 8) | (can_read_data[4]&0xFF));
      int16_t dB = (int16_t)(((can_read_data[5]&0xFF) << 8) | (can_read_data[6]&0xFF));
      auto wheel_msg = std_msgs::msg::Int16MultiArray();
      wheel_msg.data = {dR, dL, dB};
      wheel_delta_pub_->publish(wheel_msg);
      can_read_data[0] = 0x00;
    }
    // -------------足回り---------------
    // [0]0b11110000:移動 0b11110001:回転 0b00110001:lider補正 
    if ((cross_data&0b00000011) != 0b00000000){
      can_send_data[0] = 0b11110001;
      can_send_data[1] = cross_data;
      // can_send_data[2] = turn_speed_data;//旋回速度の大きさ(0〜100)。STM32側は0の時は従来の固定速度にフォールバック
      if (((bt_data>>7)&0b00000001) == 0b00000001){
        can_send_data[2] = 0x02;
      }
      else{
        can_send_data[2] = 0x01;
      }
    }
    else{
      if (abs((int)((ps_data>>(8*2)) & 0xFF)) > 20 || abs((int)((ps_data>>(8*3)) & 0xFF)) > 20){ //25→20
        can_send_data[0] = 0b11110000;
        can_send_data[1] = ((ps_data>>(8*2)) & 0xFF);//y
        can_send_data[2] = ((ps_data>>(8*3)) & 0xFF);//x
      }
      else{
        // 停止命令
        can_send_data[0] = 0b00110000;
        can_send_data[1] = 0b00000000;
        can_send_data[2] = 0b00000000;
      }
    }
    // -------------lider補正(lider_callbackからの保留分)---------------
    if (lider_pending_){
      lider_pending_ = false;
      printf("x:%f y:%f\r\n", lider_x_, lider_y_);
      can_send_data[0] = 0b00110001;
      can_send_data[1] = (((int8_t)lider_x_)&0xFF);
      can_send_data[2] = (((int8_t)lider_y_)&0xFF);
      can_T(MOTORDRIVER4_RUN,3);
    }
    else{
      can_T(MOTORDRIVER4_RUN,3);
      can_send_data[0] = 0b00000000;
      can_send_data[1] = 0b00000000;
    }
    // -------------アームボタン---------------
    // if (((bt_data&0xFF) != 0b00000000) && arm_send_ok==0){
    if (((bt_data&0xFF) != 0b00000000)){
      can_send_data[0] = 0b11110000;
      if (((bt_data>>3)&0b00000001) == 0b00000001){
        // 初期:X
        can_send_data[1] = 0b00000001;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        bt_data = 0x00;
      }
      else if (((bt_data>>1)&0b00000001) == 0b00000001){
        // 回収:B
        can_send_data[1] = 0b00000010;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        bt_data = 0x00;
      }
      else if (((bt_data>>6)&0b00000001) == 0b00000001){
        // 降下微調整:LT
        can_send_data[1] = 0b00000011;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        bt_data = 0x00;
      }
      else if (((bt_data>>4)&0b00000001) == 0b00000001){
        // アーム移動強制ストップ:LB
        can_send_data[1] = 0b00001001;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        bt_data = 0x00;
      }
      else if (((bt_data>>0)&0b00000001) == 0b00000001){
        // 吸引切る(設置):A
        can_send_data[1] = 0b00000101;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        bt_data = 0x00;
      }
      print_byte_binary(can_send_data[1]);
    }
    // -------------アームクロスボタン---------------
    // if (((cross_data&0xFF) != 0b00000000)){
    if (((cross_data&0xFF) != 0b00000000)){
      can_send_data[0] = 0b11110000;
      if (((cross_data>>7)&0b00000001) == 0b00000001){
        // ベル直設置:上
        can_send_data[1] = 0b00000100;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        printf("arm_send1\r\n");
      }
      else if (((cross_data>>6)&0b00000001) == 0b00000001){
        // 2個めボール置き場:右
        can_send_data[1] = 0b00001000;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        printf("arm_send2\r\n");
      }
      else if (((cross_data>>5)&0b00000001) == 0b00000001){
        // 城門設置高さ:左
        can_send_data[1] = 0b00000111;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        printf("arm_send3\r\n");
      }
      else if (((cross_data>>4)&0b00000001) == 0b00000001){
        // 関所設置高さ:下
        can_send_data[1] = 0b00000110;
        can_T(MOTORDRIVER4_ARM,2);
        arm_send_ok=1;
        printf("arm_send3\r\n");
      }
      // printf("arm_send\r\n");
    }
    // -------------ベル直---------------
    // if (((bt_data&0xFF) != 0b00000000) && arm_send_ok==0){
    if (((bt_data&0xFF) != 0b00000000)){
      can_send_data[0] = 0b11110000;
      if (((bt_data>>2)&0b00000001) == 0b00000001){
        // 射出:Y
        can_send_data[1] = 0b00000001;
        can_T(MOTORDRIVER4_LONCH,2);
        bt_data = 0x00;
      }
      else if (((bt_data>>5)&0b00000001) == 0b00000001){
        // 手動位置調整:RB
        can_send_data[1] = 0b00000010;
        can_T(MOTORDRIVER4_LONCH,2);
        bt_data = 0x00;
      }
    }
    // -------------シーケンス移動---------------
    if ((sequence_data && 0xFF) != 0x00){
      /* code */
    }
    // -------------PIDゲイン設定(gain_callbackからの保留分)---------------
    if (gain_pending_){
      gain_pending_ = false;
      int16_t val16 = (int16_t)(gain_value_*100.0f);
      can_send_data[0] = 0b01000000;
      can_send_data[1] = (uint8_t)gain_idx_;
      can_send_data[2] = (val16>>8) & 0xFF;
      can_send_data[3] = val16 & 0xFF;
      can_T(MOTORDRIVER4_RUN,4);
    }
  }
}

void Can_Node::con_callback(const std_msgs::msg::UInt64::SharedPtr msg){
  ps_data = msg->data;
  bt_data = (ps_data & 0xFF);//ボタン
  cross_data = ((ps_data>>(8)) & 0xFF);//十字
  sequence_data = ((ps_data>>24) & 0xFF);//シーケンス
  turn_speed_data = ((ps_data>>40) & 0xFF);//旋回速度の大きさ(0〜100)
}

void Can_Node::lider_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg){
  // ボール回収位置補正起動:RT。can_T()はcan_thread()の中でしか呼ばない方針のため、
  // ここでは値を保存してフラグを立てるだけ。実際の送信はcan_thread()側で行う
  // (can_T()は共有バッファとSPIバスを直接触るため、複数スレッドから同時に呼ばない)
  lider_x_ = msg->point.x;
  lider_y_ = msg->point.y;
  lider_pending_ = true;
}

void Can_Node::gain_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg){
  // 直進補正PIDゲインの設定(スマホ /robot/pid_gain より)。data=[gain_index, value]
  // gain_index: 0=Kp 1=Ki 2=Kd 3=補正上限(CORR_MAX) 4=符号(SIGN)
  // lider_callback同様、送信はcan_thread()側で行う
  if (msg->data.size() < 2) return;
  gain_idx_ = (int)msg->data[0];
  gain_value_ = msg->data[1];
  gain_pending_ = true;
}

void Can_Node::rpi_spi_set(){
    spi_fd = open("/dev/spidev0.0", O_RDWR);
    if (spi_fd < 0) {
      std::cerr << "SPI open failed\n";
      return;
    }
    // SPIモード
    uint8_t mode = SPI_MODE_0;
    ioctl(spi_fd, SPI_IOC_WR_MODE, &mode);
    // ビット幅
    uint8_t bits = 8;
    ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits);
    // SPIクロック
    uint32_t speed = 10000000;
    ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed);
    // SPI転送構造体の設定
    memset(&tr, 0, sizeof(tr));
    tr.tx_buf = (unsigned long)tx_data;
    tr.rx_buf = (unsigned long)rx_data;
    // tr.len = sizeof(tx_data);
    tr.speed_hz = 10000000;
    tr.bits_per_word = 8;
}

void Can_Node::MCP2517FD_spi(uint8_t comand,uint16_t address,int data_langh){
  // MCP2517FD通信用関数 グローバル変数更新
  int send_langh = data_langh + 2; //扱うbyte数
  tx_data[0] = ((comand << 4) & 0b11110000);
  tx_data[0] |= ((address >> 8) & 0b00001111);
  tx_data[1] = address & 0xFF;
  for (int i = 0; i < data_langh; i++){
    tx_data[2 + i] = send_data[i];
  }
  tr.len = send_langh;
  ioctl(spi_fd, SPI_IOC_MESSAGE(1), &tr);
}

void Can_Node::MCP2517FD_spi_write(uint16_t address,int data_langh){
  // send_data書き込み
  MCP2517FD_spi(WRITE, address, data_langh);
}

void Can_Node::MCP2517FD_spi_read(uint16_t address,int data_langh){
  // レジスタ全体読み込み data_langh:バイト形式
  for (int i = 0; i < data_langh; i++){
    send_data[i] = DUMMY;
  }
  MCP2517FD_spi(READ, address, data_langh);
  for (int i = 0; i < data_langh; i++){
    read_data[i] = rx_data[i+2];
  }
}

void Can_Node::copy_data(int data_langh){
  //データコピー
  for (int i = 0; i < data_langh; i++){
    send_data[i] = read_data[i];
  }
}

void Can_Node::MCP2517FD_set(){
  // MCP2517FD初期設定
  tx_data[1] = 0x00;
  tx_data[0] = 0x00;
  tr.len = 2;
  ioctl(spi_fd, SPI_IOC_MESSAGE(1), &tr);//リセット
  std::this_thread::sleep_for(std::chrono::seconds(1));
  printf("set_start\r\n");
  do {
    MCP2517FD_spi_read(C1CON,4);
    print_byte_binary(read_data[3]);
    print_byte_binary(read_data[2]);
    print_byte_binary(read_data[1]);
    print_byte_binary(read_data[0]);
    printf("\r\n");
  }while (((read_data[2] >> 5) & 0x07) != 0b100); //OPMOD確認
  printf("done1\r\n");
  MCP2517FD_spi_read(OSC,4);//クロック設定読む
  copy_data(4);
  send_data[0] &= ~(1 << 0);//PLLEN=0
  send_data[0] &= ~(1 << 4);//SCLKDIV=0 
  send_data[0] &= ~(1 << 2);//OSCDIS=0
  MCP2517FD_spi_write(OSC,4);//クロック設定変える
  do{
    MCP2517FD_spi_read(OSC,4);
  }while (((read_data[1] >> 2) & 0x01) != 1);//OSCRDY確認
  MCP2517FD_spi_read(C1NBTCFG,4);//ビットタイミング設定読む
  copy_data(4);

  send_data[3] = 0;//BRP(brp-1)
  send_data[2] = 62;//TSEG1=63
  send_data[1] &= 0b10000000;
  send_data[0] &= 0b10000000;
  send_data[1] |= 15 & 0x7F;//TSEG2=16
  send_data[0] |= 15 & 0x7F;//SJW=16
  MCP2517FD_spi_write(C1NBTCFG,4);//ビットタイミング設定変える
  MCP2517FD_spi_read(C1CON,4);//C1CON設定
  copy_data(4);
  send_data[2] &= ~(1 << 4);//TXQEN無効
  send_data[2] &= ~(1 << 3);//STEF無効
  MCP2517FD_spi_write(C1CON,4);//C1CON設定

  MCP2517FD_spi_read(C1FIFOCON1,4);//FIFO1設定
  copy_data(4);
  send_data[0] |= (1 << 7);//TXEN(送信)
  send_data[3] &= ~(0b11111);//FSIZE(1)=0b00000
  // send_data[3] &= ~(0b111 << 5);//PLSIZE(8byt)0b000
  send_data[3] &= ~(0b111 << 5);//PLSIZE(12byt)0b001
  send_data[3] |= (0b001 << 5);//PLSIZE(12byt)0b001
  send_data[1] &= ~(1 << 1);//TXREQ(0)
  MCP2517FD_spi_write(C1FIFOCON1,4);//FIFO1設定
  printf("done2\r\n");

  MCP2517FD_spi_read(C1FIFOCON2,4);//FIFO2設定
  copy_data(4);
  send_data[0] &= ~(1 << 7);//TXEN(受信)
  send_data[3] &= ~(0b11111);//FSIZE(1)=0b00000
  send_data[3] &= ~(0b111 << 5);//PLSIZE(8byt)0b000
  MCP2517FD_spi_write(C1FIFOCON2,4);//FIFO2設定
  printf("done3\r\n");

  //マスク,フィルタ設定
  for (int i = 0; i < 4; i++){
    send_data[i] = 0x00;//send_data初期化
  }
  send_data[3] &= (0 << 6);//MIDE=0(比較しない)
  send_data[1] |= 0b00000111;
  send_data[0] |= 0b11111111;//全ビット比較
  MCP2517FD_spi_write(C1MASK0,4);//マスク設定
  for (int i = 0; i < 4; i++){
    send_data[i] = 0x00;//send_data初期化
  }
  send_data[3] &= ~(1 << 6);//EXIDE=0(標準)
  send_data[1] |= ((RASPI5 >> 8)&0b00000111);
  send_data[0] |= ((RASPI5 >> 0)&0b11111111);//フィルタID定義11111111111
  MCP2517FD_spi_write(C1FLTOBJ0,4);//フィルタ設定
  for (int i = 0; i < 4; i++){
    send_data[i] = 0x00;//send_data初期化
  }
  send_data[0] = 0b10000000;//フィルタ0有効化FLTN0
  send_data[0] |= 0x02;//FIFO2割り当て
  MCP2517FD_spi_write(C1FLTCON1,4);//フィルタ有効化


  MCP2517FD_spi_read(C1CON,4);//Mode変更
  copy_data(4);
  // send_data[3] &= ~(0b00000111);//REQOP(000)Normal mode
  send_data[3] &= ~(0b00000111);//REQOP(110)CAN2.0
  send_data[3] |= 0b00000110  ;
  MCP2517FD_spi_write(C1CON,4);//Mode変更
  do{
    MCP2517FD_spi_read(C1CON,4);
  }while (((read_data[2] >> 5) & 0x07) != 0b110);
  printf("set_done\r\n");
}

void Can_Node::can_T(uint16_t can_id,int can_data_langh){
  // can送信
  do{
    MCP2517FD_spi_read(C1FIFOSTA1,4);
    // printf("no_space\r\n");
  }while (((read_data[0] >> 0) & 0x01) != 0x01);//TFNRFNIF=1(空きあり確認)
  do{
    MCP2517FD_spi_read(C1FIFOCON1,4);
  }while (((read_data[1] >> 1) & 0x01) != 0x00);//TXREQ=0(送信中でない)
  MCP2517FD_spi_read(C1FIFOUA1, 4);//ユーザーアドレス確認
  fifo1_emp_address = 0x0000;
  fifo1_emp_address |= ((0x04+read_data[1]) & 0b00001111) << 8;
  fifo1_emp_address |= read_data[0];
  for (int i = 0; i < 16; i++){
    send_data[i] = 0x00;//send_data初期化
  }
  send_data[1] |= ((can_id >> 8)&0b00000111);
  send_data[0] |= ((can_id >> 0)&0b11111111);//ID定義
  //T1設定 FDF=0(クラシック) BRS=0 RTR=0 IDE=0(標準ID) DLC=bite数未設定
  send_data[4] = (can_data_langh & 0b00000111);
  // //T1設定 FDF=0(クラシック) BRS=0 RTR=0 IDE=0(標準ID) DLC=bite数2
  // send_data[4] = (0b00000010 & 0xFF);
  for (int i = 0; i < can_data_langh; i++){
    send_data[8+i] = can_send_data[i];
  }

  MCP2517FD_spi_write(fifo1_emp_address, 16);//実データ送信
  MCP2517FD_spi_read(C1FIFOCON1,4);//FIFOポインタ進める
  copy_data(4);
  send_data[1] |= 0x01;//UINC立てる
  MCP2517FD_spi_write(C1FIFOCON1, 4);//FIFOポインタ進める
  MCP2517FD_spi_read(C1FIFOCON1,4);//送信命令
  copy_data(4);
  send_data[1] |= (0x01 << 1);//TXREQ立てる
  MCP2517FD_spi_write(C1FIFOCON1,4);//送信命令
  do{
    MCP2517FD_spi_read(C1FIFOCON1,4);
    // printf("not_sended\r\n");
  }while (((read_data[1] >> 1) & 0x01) != 0x00);//TXREQ=0(送信完了確認)
  // printf("Sended!\r\n");
}

void Can_Node::can_R(int read_data_lengh){
  // can受信
  MCP2517FD_spi_read(C1FIFOSTA2,4);
  if (((read_data[0] & 0b00000001) == 0x01) || ((read_data[0] & 0b00000100) == 0x04)){//FIFO埋まってるか確認TFNRFNIF=1 or TFERFNIF=1
    // printf("read_stare!\r\n");
    MCP2517FD_spi_read(C1FIFOUA2,4);
    // 0x0400+
    fifo2_readable_address = 0x0000;
    fifo2_readable_address |= (((0x04+read_data[1]) & 0b00001111) << 8);
    fifo2_readable_address |= read_data[0];
    // MCP2517FD_spi_read(fifo2_readable_address,12+read_data_lengh);
    MCP2517FD_spi_read(fifo2_readable_address,16);
    for (int i = 0; i < read_data_lengh; i++){
      can_read_data[i] = read_data[i+8];
    }
    // printf("Reseved!:\r\n");
    MCP2517FD_spi_read(C1FIFOCON2,4);//FIFOポインタ進める
    copy_data(4);
    send_data[1] |= 0x01;//UINC立てる
    MCP2517FD_spi_write(C1FIFOCON2, 4);//FIFOポインタ進める
    // printf("DATA:\r\n");
    // print_byte_binary(can_read_data[0]);
    // print_byte_binary(can_read_data[1]);
  }
  else{
    // printf("no_data\r\n");
  }
}

void Can_Node::print_byte_binary(uint8_t value){
  //bit表示
  for(int i = 7; i >= 0; i--){
    printf("%d", (value >> i) & 0x01);
  }
  printf("\r\n");
}

// void Can_Node::ball_pos_analise(){

//   ball_pos.x = ;
//   ball_pos.y = ;
// }