// Copyright (C) 2021 RoboMaster-OSS
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Additional modifications and features by Chengfu Zou, 2023.
//
// Copyright (C) FYT Vision Group. All rights reserved.

//头文件保护
#ifndef UART_TRANSPORTER_
#define UART_TRANSPORTER_


#include <string>      //提供 std::string 类
#include <cstdint>     //提供固定宽度整数类型,uint8_t表示一个字节

// 串口数据传输设备，符合通用传输接口。
class UartTransporter{
public:
  UartTransporter(const std::string &device_path = "/dev/ttyACM0",
                  int speed = 115200,
                  int flow_ctrl = 0,
                  int databits = 8,
                  int stopbits = 1,
                  int parity = 'N')
  : device_path_(device_path)
  , speed_(speed)
  , flow_ctrl_(flow_ctrl)
  , databits_(databits)
  , stopbits_(stopbits)
  , parity_(parity) {}

  ~UartTransporter();

  // 串口文件描述符由当前对象独占，禁止复制导致重复关闭。
  UartTransporter(const UartTransporter &) = delete;
  UartTransporter &operator=(const UartTransporter &) = delete;

  bool open();
  void close();
  bool isOpen();
  int read(void *buffer, size_t len);             //最多读取len字节数据到buffer中，返回实际读取字节数，错误返回-1
  int writeBuffer(uint8_t * buffer,int size);     //写入缓冲区数据到串口，返回实际写入字节数，错误返回-1
  //int write(const void *buffer, size_t len);

  std::string errorMessage() { return error_message_; }

  bool setParam(int speed = 115200, int flow_ctrl = 0, int databits = 8, int stopbits = 1, int parity = 'N');

  // 设备文件描述符，初始值是-1，表示未打开
  int fd_{-1};
  // 设备状态，初始值是false，表示未打开
  bool is_open_{false};
  std::string error_message_;
  // 设备参数
  std::string device_path_;
  int speed_;
  int flow_ctrl_;
  int databits_;
  int stopbits_;
  int parity_;
};
#endif


