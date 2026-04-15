#include <chrono>
#include <thread>
#include <cstdint>
#include <cmath>
#include <iostream>

#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "dds_channel_publisher.hpp"

constexpr double PosStopF = (2.146E+9);
constexpr double VelStopF = (16000.0);

/* ---------- 仿真适配位姿：绝对对称 ---------- */
double stand_up_joint_pos[12] = {
    0.00,  0.75, -1.70, // FR: 仿真中先设为0，防止初始侧向受力
    0.00,  0.75, -1.70, // FL
    0.00,  0.75, -1.50, // RR
    0.00,  0.75, -1.50  // RL
};

double stand_down_joint_pos[12] = {
    0.00, 1.20, -2.40, 0.00, 1.20, -2.40,
    0.00, 1.20, -2.40, 0.00, 1.20, -2.40
};

float Correct_joint_pos[12] = {
    -0.077, 1.249, -2.782,  0.062, 1.245, -2.753, 
    -0.420, 1.252, -2.788,  0.415, 1.236, -2.745
};

int main(int, char**) {
    using Cmd = unitree_go::msg::dds_::MotorCmd_;
    using Cmds = unitree_go::msg::dds_::MotorCmds_;

    DDSChannelPublisher<Cmds> motor_pub("rt/motor_cmds");
    motor_pub.InitChannel();

    std::cout << "Simulation: Anti-Tip Trot Mode..." << std::endl;
    
    double t = 0.0;
    double dt = 0.002; 
    Cmds out{};
    auto& arr = out.motor_cmd();

    while (t < 18.0) {
        // 全局步态渐进系数：步态启动前0.5秒从0增加到1
        double gait_scale = (t < 6.0) ? 0.0 : std::min(1.0, (t - 6.0) / 0.5);

        for (int i = 0; i < 12; ++i) {
            Cmd c{};
            c.mode(0x01);
            double q_tgt = 0.0;
            
            int leg_idx = i / 3;
            int motor_idx = i % 3; 

            if (t < 3.0) { // 缓慢下蹲
                double phase = std::tanh(t / 1.5);
                q_tgt = phase * stand_down_joint_pos[i] + (1.0 - phase) * Correct_joint_pos[i];
                c.kp(40.0); c.kd(3.0);
            } 
            else if (t < 6.0) { // 缓慢站立
                double phase = std::tanh((t - 3.0) / 1.5);
                q_tgt = phase * stand_up_joint_pos[i] + (1.0 - phase) * stand_down_joint_pos[i];
                c.kp(80.0); c.kd(5.0);
            } 
            else if (t < 15.0) { // --- 步态逻辑 ---
                double cycle_time = 0.40;  
                double stride = -0.30;      // 步幅
                double foot_height = 0.50;  // 仿真中0.5足够
                
                double norm_phase = fmod((t - 6.0), cycle_time) / cycle_time;
                bool is_group_a = (leg_idx == 0 || leg_idx == 3);
                bool is_swing = is_group_a ? (norm_phase < 0.5) : (norm_phase >= 0.5);
                
                double lp = is_swing ? 
                    (is_group_a ? norm_phase * 2.0 : (norm_phase - 0.5) * 2.0) :
                    (is_group_a ? (norm_phase - 0.5) * 2.0 : (norm_phase < 0.5 ? norm_phase * 2.0 : (norm_phase - 0.5) * 2.0));

                double base_q = stand_up_joint_pos[i];

                if (is_swing) {
                    double swing_lift = std::sin(M_PI * lp); 
                    double swing_move = -stride * std::cos(M_PI * lp); 

                    if (motor_idx == 0) q_tgt = base_q; 
                    else if (motor_idx == 1) q_tgt = base_q + (swing_move * gait_scale);
                    else if (motor_idx == 2) q_tgt = base_q - (swing_lift * foot_height * gait_scale);
                } 
                else {
                    double stance_move = stride * (1.0 - 2.0 * lp); 
                    if (motor_idx == 1) q_tgt = base_q + (stance_move * gait_scale);
                    else q_tgt = base_q;
                }

                // --- 仿真稳定性关键：极高的侧摆刚度 ---
                if (motor_idx == 0) {
                    c.kp(100.0); // 极高刚度锁定侧摆关节，防止分叉
                    c.kd(6.0);
                } else if (leg_idx >= 2) { // 后腿
                    c.kp(85.0);  // 后腿高强度支撑
                    c.kd(5.0);
                } else { // 前腿
                    c.kp(65.0);
                    c.kd(4.5);
                }
            } 
            else { // 结束
                double phase = std::tanh((t - 15.0) / 1.5);
                q_tgt = phase * stand_down_joint_pos[i] + (1.0 - phase) * stand_up_joint_pos[i];
                c.kp(10.0); c.kd(4.0);
            }

            c.q(q_tgt);
            c.dq(0.0);
            c.tau(0.0);
            arr[i] = c;
        }

        motor_pub.Write(out);
        std::this_thread::sleep_for(std::chrono::microseconds(2000));
        t += dt;
    }
    return 0;
}
