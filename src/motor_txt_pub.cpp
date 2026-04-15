// motor_pub.cpp -- CycloneDDS isocpp2 accessor style publisher (自动持续往下读12行一组，无间隔切换)
#include <chrono>
#include <cstdint>
#include <cmath>
#include <iostream>
#include <thread>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstring>
#include <atomic>
#include <iomanip> // 格式化输出头文件

// Generated headers
#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "dds_channel_publisher.hpp"
#include "dds_channel_subscriber.hpp"

// 全局变量
unitree_go::msg::dds_::MotorCmds_ g_out{};
DDSChannelPublisher<unitree_go::msg::dds_::MotorCmds_>* g_pub = nullptr;
std::ifstream g_cmd_file;
const std::string g_file_name = "motor_commands.txt";
const int g_motor_count = 12;
float g_motor_cmd_cache[12][5] = {0};
std::atomic<bool> g_running = true;  // 程序运行标志位
const int g_pub_period_us = 4000;    // 500Hz发布周期（2000微秒）
std::atomic<bool> g_need_update_cache = false; // 缓存更新标志位

// 读取单行有效命令（内部辅助函数，返回是否读取成功）
bool readSingleValidCmd(float& q, float& dq, float& kp, float& kd, float& tau) {
    std::string line;
    while (std::getline(g_cmd_file, line)) {
        // 跳过空行
        if (line.empty()) continue;
        // 解析"CMD: "前缀
        std::string prefix = "CMD: ";
        if (line.find(prefix) != 0) {
            std::cerr << "Warning: 无效行格式，跳过: " << line << std::endl;
            continue;
        }

        // 提取参数部分
        std::string param_str = line.substr(prefix.length());
        std::istringstream iss(param_str);
        std::vector<float> params;
        float val;
        while (iss >> val) {
            params.push_back(val);
        }

        // 检查参数数量（需5个：q, dq, kp, kd, tau）
        if (params.size() != 5) {
            std::cerr << "Warning: 参数数量错误（需5个），跳过该行" << std::endl;
            continue;
        }

        // 赋值并返回成功
        q = params[0];
        dq = params[1];
        kp = params[2];
        kd = params[3];
        tau = params[4];
        return true;
    }

    // 读取到文件末尾
    return false;
}

// 批量读取12行有效命令，填充缓存数组（核心函数，持续往下读）
bool read12CmdLines() {
    float new_motor_cmd[12][5] = {0}; // 临时缓存，避免发布中修改主缓存导致数据错乱
    int read_count = 0;
    float q, dq, kp, kd, tau;

    // 步骤1：持续往下读取当前文件剩余有效行（指针自动后移，实现"往下读"）
    while (read_count < g_motor_count && readSingleValidCmd(q, dq, kp, kd, tau)) {
        new_motor_cmd[read_count][0] = q;
        new_motor_cmd[read_count][1] = dq;
        new_motor_cmd[read_count][2] = kp;
        new_motor_cmd[read_count][3] = kd;
        new_motor_cmd[read_count][4] = tau;
        read_count++;
    }

    // 步骤2：如果当前文件剩余内容不足12行，重置文件指针从头补全（实现循环往下读）
    if (read_count < g_motor_count) {
        std::cout << "Info: 文件读取到末尾，从头重读补全下一组" << std::endl;
        g_cmd_file.close();
        g_cmd_file.open(g_file_name);
        if (!g_cmd_file.is_open()) {
            std::cerr << "Error: 重新打开文件 " << g_file_name << " 失败" << std::endl;
            return false;
        }

        // 继续往下读取，补足12行
        while (read_count < g_motor_count && readSingleValidCmd(q, dq, kp, kd, tau)) {
            new_motor_cmd[read_count][0] = q;
            new_motor_cmd[read_count][1] = dq;
            new_motor_cmd[read_count][2] = kp;
            new_motor_cmd[read_count][3] = kd;
            new_motor_cmd[read_count][4] = tau;
            read_count++;
        }
    }

    // 步骤3：验证并更新全局缓存（无缝切换，不中断发布）
    if (read_count == g_motor_count) {
        // 拷贝临时缓存到全局缓存，保证发布数据的一致性
        memcpy(g_motor_cmd_cache, new_motor_cmd, sizeof(g_motor_cmd_cache));

        // 打印当前组参数（仅切换组时打印，避免刷屏）
        std::cout << "\n========================================" << std::endl;
        std::cout << "Info: 成功读取下一组12行命令，开始发布" << std::endl;
        for (int i = 0; i < g_motor_count; ++i) {
            std::cout << "电机" << i << "："
                      << "q=" << std::fixed << std::setprecision(2) << g_motor_cmd_cache[i][0] << " "
                      << "dq=" << std::fixed << std::setprecision(2) << g_motor_cmd_cache[i][1] << " "
                      << "kp=" << std::fixed << std::setprecision(2) << g_motor_cmd_cache[i][2] << " "
                      << "kd=" << std::fixed << std::setprecision(2) << g_motor_cmd_cache[i][3] << " "
                      << "tau=" << std::fixed << std::setprecision(2) << g_motor_cmd_cache[i][4] << std::endl;
        }
        std::cout << "========================================\n" << std::endl;
        
        return true;
    } else {
        std::cerr << "Error: 文件有效命令行不足12行，无法切换下一组" << std::endl;
        return false;
    }
}

// 500Hz发布任务 + 自动切换组（无间隔持续往下读）
void Pub500HzTask() {
    // 初始化：先读取第一组命令
    if (!read12CmdLines()) {
        g_running = false;
        return;
    }

    while (g_running) {
        auto start = std::chrono::high_resolution_clock::now();
        
        // 1. 从缓存批量赋值给12个电机并发布
        auto& arr = g_out.motor_cmd();
        for (int i = 0; i < g_motor_count; ++i) {
            arr[i].q() = g_motor_cmd_cache[i][0];
            arr[i].dq() = g_motor_cmd_cache[i][1];
            arr[i].kp() = g_motor_cmd_cache[i][2];
            arr[i].kd() = g_motor_cmd_cache[i][3];
            arr[i].tau() = g_motor_cmd_cache[i][4];
        }
        g_pub->Write(g_out);

        // 2. 自动读取下一组（无间隔切换：当前组发布后，立即读取下一组）
        // 注：如果需要定时切换，可注释该行，启用下方定时逻辑
        static bool has_updated = true;
        if (has_updated) {
            has_updated = false;
            // 异步读取下一组，避免阻塞500Hz发布（可选：开独立线程，更高效）
            std::thread([&]() {
                read12CmdLines();
                has_updated = true;
            }).detach();
        }

        // 3. 精准延时，保证500Hz频率（补偿任务执行耗时）
        auto end = std::chrono::high_resolution_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
        if (elapsed < g_pub_period_us) {
            std::this_thread::sleep_for(std::chrono::microseconds(g_pub_period_us - elapsed));
        }
    }
}

// 简易退出监听（输入exit终止程序，无需手动切换）
void ExitListenerTask() {
    std::string input;
    std::getline(std::cin, input);
    if (input == "exit") {
        g_running = false;
        std::cout << "Info: 收到退出命令，正在停止程序..." << std::endl;
    }
}

int main(int, char**) {
    // 1. 打开命令文件
    g_cmd_file.open(g_file_name);
    if (!g_cmd_file.is_open()) {
        std::cerr << "Error: 无法打开文件 " << g_file_name << std::endl;
        return -1;
    }
    std::cout << "成功打开文件 " << g_file_name << std::endl;

    // 2. 初始化发布者
    DDSChannelPublisher<unitree_go::msg::dds_::MotorCmds_> motor_pub("rt/motor_cmds");
    motor_pub.InitChannel();
    g_pub = &motor_pub;

    // 3. 启动发布线程和退出监听线程
    std::thread pub_thread(Pub500HzTask);
    std::thread exit_thread(ExitListenerTask);

    // 4. 打印提示信息
    std::cout << "500 Hz 命令发布启动，自动持续往下读txt文件（12行一组）" << std::endl;
    std::cout << "输入exit并回车停止程序...\n" << std::endl;

    // 5. 等待线程结束
    if (pub_thread.joinable()) {
        pub_thread.join();
    }
    if (exit_thread.joinable()) {
        exit_thread.join();
    }

    // 6. 清理资源
    if (g_cmd_file.is_open()) {
        g_cmd_file.close();
    }
    std::cout << "程序已正常停止" << std::endl;

    return 0;
}
