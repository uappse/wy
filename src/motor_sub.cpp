// motor_sub.cpp  -- CycloneDDS isocpp2 accessor style subscriber
#include <iostream>
#include <cstdint>
#include <unistd.h>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include "crc/crc_ccitt.h"
#include <stdint.h>
#include <stdbool.h>
#include <chrono>
#include <thread>
#include "dds_channel_subscriber.hpp"
#include <atomic>





// Generated headers (from idlc -l cxx)
#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
unitree_go::msg::dds_::MotorCmds_ latest_cmds;
std::atomic<bool> has_cmd{false};


void cmdHandler(const unitree_go::msg::dds_::MotorCmds_& cmds) {
    latest_cmds = cmds;
    has_cmd = true;
}



int main() {
    using Cmds = unitree_go::msg::dds_::MotorCmds_;
    SerialPort serial("/dev/ttyUSB1");

    DDSChannelSubscriber<Cmds> motor_sub("rt/motor_cmds");
    motor_sub.InitChannel(cmdHandler);

    MotorCmd cmd;
    MotorData data_motor;

    printf("start sub!\n");
    
    while (true) {
        if (has_cmd) {
            has_cmd = false;
            int idx = 0;
            for (auto const& motor : latest_cmds.motor_cmd()) {
                cmd.motorType = MotorType::GO_M8010_6;
                cmd.mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
                cmd.id = idx;
                cmd.kp  = motor.kp();
                cmd.kd  = motor.kd();
                cmd.q   = motor.q();
                cmd.dq  = motor.dq();
                cmd.tau = motor.tau();
                cmd.modify_data(&cmd);
                printf("%d\n",idx);
                uint8_t* cmd_data = cmd.get_motor_send_data();
                uint8_t send_packet[17] = {0};
                send_packet[0] = 0xFE;
                send_packet[1] = 0xEE;
                memcpy(send_packet + 2, cmd_data + 2, 13);
                uint16_t crc = crc_ccitt(0x2cbb, send_packet, 15);
                send_packet[15] = crc & 0xff;
                send_packet[16] = crc >> 8;
                
                printf("Send Packet: ");
                for (int i = 0; i < 17; i++) {
                    printf("%02X ", send_packet[i]);
                }
                printf("\n");

                size_t send_result =serial.send(send_packet, 17);
                if (send_result <= 0) {
                    printf("发送失败");
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                std::cout << "[C++] motor " << idx << ":"
                          << " mode=" << static_cast<int>(motor.mode())
                          << " q="    << motor.q()
                          << " dq="   << motor.dq()
                          << " tau="  << motor.tau()
                          << " kp="   << motor.kp()
                          << " kd="   << motor.kd()
                          << " reserve=[" << motor.reserve()[0]
                                          << "," << motor.reserve()[1]
                                          << "," << motor.reserve()[2] << "]"
                          << std::endl;
                std::cout << std::string(50, '-') << std::endl;
                uint8_t recv_data_space[16];
                uint8_t* recv_data = (uint8_t*)&recv_data_space;
                size_t num_recv = serial.recv(recv_data, 16);
                
                if (num_recv == 16 && recv_data[0] == 0xFD && recv_data[1] == 0xEE) {
                    // 直接解析接收到的原始数据到MotorData
                    // 根据您之前的解析规则
                    
                    // 解析字节2 - ID和状态
                    data_motor.motor_id = recv_data[2] & 0x0F;
                    data_motor.mode = (recv_data[2] >> 5) & 0x07;
                    
                    // 解析转矩 (字节3-4, 小端序, 有符号16位)
                    int16_t raw_tau = (int16_t)((recv_data[4] << 8) | recv_data[3]);
                    data_motor.tau = (float)raw_tau / 256.0f;
                    
                    // 解析速度 (字节5-6, 小端序, 有符号16位)
                    int16_t raw_dq = (int16_t)((recv_data[6] << 8) | recv_data[5]);
                    data_motor.dq = (float)raw_dq / 256.0f * 2.0f * 3.14159265359f;
                    
                    // 解析位置 (字节7-10, 小端序, 有符号32位)
                    uint32_t raw_q = (uint32_t)recv_data[10] << 24 |
                                    (uint32_t)recv_data[9] << 16 |
                                    (uint32_t)recv_data[8] << 8 |
                                    recv_data[7];
                    int32_t signed_q = (int32_t)raw_q;  // 关键：正确处理有符号32位
                    data_motor.q = (float)signed_q / 32768.0f * 2.0f * 3.14159265359f;
                    
                    // 解析温度 (字节11)
                    data_motor.temp = (int8_t)recv_data[11];
                    
                    // 解析错误状态和足端力
                    uint16_t combined = (uint16_t)((recv_data[13] << 8) | recv_data[12]);
                    data_motor.merror = combined & 0x07;
                    data_motor.footForce = (combined >> 3) & 0x0FFF;
                    
                    // 打印数据（可以根据需要调整输出频率）
                  
                   std::cout << "位置: " << data_motor.q 
                             << ", 速度: " << data_motor.dq 
                             << ", 转矩: " << data_motor.tau 
                             << ", 温度: " << data_motor.temp 
                             << ", 错误: " << data_motor.merror 
                             << ", 足端力: " << data_motor.footForce << std::endl;                
                } else {
                    printf("接收数据失败或格式错误次\n");
                }
                idx++;
                if(idx == 3) break;
                //idx = (idx == 1) ? 2 : 1;
                //idx = (idx++)%3;
                //break;
            }
        }
      }
}

