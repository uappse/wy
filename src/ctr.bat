#include <chrono>
#include <thread>
#include <cstdint>
#include <cmath>
#include <iostream>
#include <atomic>
#include <termios.h>
#include <unistd.h>
#include <vector>

#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "dds_channel_publisher.hpp"

// 保持原有枚举，增加 TROT
enum class Mode { INIT, DOWN, STAND, WALK, OFF, TROT };

std::atomic<Mode> current_mode(Mode::INIT); 
std::atomic<int> steps_to_go(0); 
std::atomic<bool> running(true);

// 控制矢量
std::atomic<double> g_v_x(0.0);    
std::atomic<double> g_v_yaw(0.0);  

void keyboard_listener() {
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);

    while (running) {
        char c = getchar();
        if (c == '1') { current_mode = Mode::STAND; std::cout << "[Mode] -> Stand" << std::endl; }
        else if (c == '2') { current_mode = Mode::WALK;  std::cout << "[Mode] -> Walk Ready" << std::endl; }
        else if (c == '3') { current_mode = Mode::DOWN;  std::cout << "[Mode] -> Down" << std::endl; }
        else if (c == '4') { current_mode = Mode::OFF;   std::cout << "[Mode] -> Protect" << std::endl; }
        else if (c == '5') { current_mode = Mode::INIT;  std::cout << "[Mode] -> Init" << std::endl; }
        else if (c == '6') { current_mode = Mode::TROT;  std::cout << "[Mode] -> Precise Trot" << std::endl; }
        
        else if (c == 'w' || c == 'W') { g_v_x = -0.40; g_v_yaw = 0.0;  steps_to_go = 1; }
        else if (c == 's' || c == 'S') { g_v_x = 0.40;  g_v_yaw = 0.0;  steps_to_go = 1; }
        else if (c == 'a' || c == 'A') { g_v_x = 0.0;   g_v_yaw = 0.35; steps_to_go = 1; }
        else if (c == 'd' || c == 'D') { g_v_x = 0.0;   g_v_yaw = -0.35; steps_to_go = 1; }
        
        else if (c == 'q' || c == 'Q') running = false;
    }
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
}

/* ---------- 关节位姿定义 ---------- */
float Correct_joint_pos[12] = {-0.077, 1.249, -2.782, 0.062, 1.245, -2.753, -0.420, 1.252, -2.788, 0.415, 1.236, -2.745};
double stand_up_joint_pos[12] = {0.00, 0.75, -1.55, 0.00, 0.75, -1.55, 0.00, 0.75, -1.40, 0.00, 0.75, -1.40};
double stand_down_joint_pos[12] = {0.00, 1.20, -2.40, 0.00, 1.20, -2.40, 0.00, 1.20, -2.40, 0.00, 1.20, -2.40};

int main(int, char**) {
    using Cmds = unitree_go::msg::dds_::MotorCmds_;
    DDSChannelPublisher<Cmds> motor_pub("rt/motor_cmds");
    motor_pub.InitChannel();

    std::thread kbd(keyboard_listener);
    kbd.detach();

    std::cout << "--- Control Map ---" << std::endl;
    std::cout << "1: Stand | 2: Walk | 3: Down | 4: Protect | 5: Init | 6: Trot (New)" << std::endl;

    double t = 0.0, dt = 0.002;
    Cmds out{};
    std::vector<double> q_filter(12), kp_filter(12, 40.0), kd_filter(12, 3.0);
    for(int i=0; i<12; ++i) q_filter[i] = Correct_joint_pos[i];

    bool last_phase_was_high = false;

    while (running) {
        Mode mode = current_mode;
        bool is_moving = (mode == Mode::WALK && steps_to_go > 0) || (mode == Mode::TROT);
        
        // 动态调整周期：TROT 频率更高更有弹性
        double cycle = (mode == Mode::TROT) ? 0.38 : 0.45; 
        double norm_phase = fmod(t, cycle) / cycle;

        if (norm_phase < 0.1 && last_phase_was_high) {
            if (mode == Mode::WALK && steps_to_go > 0) steps_to_go--;
            last_phase_was_high = false;
        }
        if (norm_phase > 0.9) last_phase_was_high = true;

        for (int i = 0; i < 12; ++i) {
            auto& c = out.motor_cmd()[i];
            c.mode(0x01);
            int leg_idx = i / 3;   
            int motor_idx = i % 3; 
            
            double q_tgt = q_filter[i];
            double kp_tgt = 0.0, kd_tgt = 0.0, alpha_q = 0.02, alpha_gain = 0.005;

            if (mode == Mode::OFF) {
                q_tgt = q_filter[i]; kp_tgt = 0.0; kd_tgt = 0.1; alpha_gain = 0.002;
            }
            else if (mode == Mode::INIT) {
                q_tgt = Correct_joint_pos[i]; kp_tgt = 40.0; kd_tgt = 3.0; alpha_q = 0.01;
            }
            else if (mode == Mode::DOWN) {
                q_tgt = stand_down_joint_pos[i]; kp_tgt = 30.0; kd_tgt = 3.0; alpha_q = 0.005;
            } 
            else if (!is_moving) {
                q_tgt = stand_up_joint_pos[i]; kp_tgt = 80.0; kd_tgt = 5.0; alpha_q = 0.015;
            } 
            else {
                // --- 运动步态解算 ---
                double vx = (mode == Mode::TROT) ? 0.0 : (double)g_v_x;
                double vyaw = (mode == Mode::TROT) ? 0.0 : (double)g_v_yaw;
                
                double side_sign = (leg_idx == 1 || leg_idx == 3) ? 1.0 : -1.0;
                double leg_stride = vx + (side_sign * vyaw); 
                
                bool is_group_a = (leg_idx == 0 || leg_idx == 3);
                bool is_swing = is_group_a ? (norm_phase < 0.5) : (norm_phase >= 0.5);
                double lp = is_swing ? (is_group_a ? norm_phase*2.0 : (norm_phase-0.5)*2.0) : 
                                      (is_group_a ? (norm_phase-0.5)*2.0 : (norm_phase*2.0));

                double base_q = stand_up_joint_pos[i];

                if (is_swing) {
                    // 使用 1.2 次方曲线增强“弹性”落脚感
                    double swing_lift = std::pow(std::sin(M_PI * lp), 1.2);
                    double swing_move = -leg_stride * std::cos(M_PI * lp);
                    
                    if (motor_idx == 1) {
                        // TROT 时：大腿前摆补偿(-0.08)抵消漂移，WALK 时：原有逻辑
                        double trot_comp = (mode == Mode::TROT) ? -0.05 * swing_lift : -(swing_lift * 0.15);
                        q_tgt = base_q + swing_move + trot_comp;
                    }
                    else if (motor_idx == 2) {
                        // TROT 抬腿高度独立控制
                        double foot_h = (mode == Mode::TROT) ? 0.55 : 0.65; // 此处保持比例
                        if (mode == Mode::TROT) q_tgt = base_q - (swing_lift * 0.55); // 视频中大约 0.65 幅度
                        else q_tgt = base_q - (swing_lift * 0.65); // 原代码逻辑
                    }
                } else {
                    double stance_move = leg_stride * (1.0 - 2.0 * lp);
                    if (motor_idx == 1) q_tgt = base_q + stance_move;
                    else if (motor_idx == 2) q_tgt = base_q;
                }
                
                // 侧摆关节处理
                if (motor_idx == 0) {
                    if (mode == Mode::TROT) q_tgt = std::sin(2.0 * M_PI * norm_phase) * 0.02;
                    else q_tgt = std::sin(2.0 * M_PI * norm_phase) * 0.04; // 原代码 body_swing
                }

                // TROT 模式使用高增益低阻尼，增加清脆感
                kp_tgt = (mode == Mode::TROT) ? 110.0 : (leg_idx >= 2 ? 90.0 : 85.0);
                kd_tgt = (mode == Mode::TROT) ? 3.5 : 6.0;
                alpha_q = (mode == Mode::TROT) ? 0.06 : 0.04; 
                alpha_gain = 0.05;
            }

            // 侧摆关节在非运动状态下的锁定
            if (mode != Mode::OFF && motor_idx == 0 && mode != Mode::WALK && mode != Mode::TROT) {
                kp_tgt = 85.0; kd_tgt = 8.0;
                q_tgt = (mode == Mode::INIT) ? (double)Correct_joint_pos[i] : 0.0;
            }

            // 平滑
            q_filter[i] += alpha_q * (q_tgt - q_filter[i]);
            kp_filter[i] += alpha_gain * (kp_tgt - kp_filter[i]);
            kd_filter[i] += alpha_gain * (kd_tgt - kd_filter[i]);

            c.q(q_filter[i]); c.kp(kp_filter[i]); c.kd(kd_filter[i]);
            c.dq(0.0); c.tau(0.0);
        }
        
        motor_pub.Write(out);
        std::this_thread::sleep_for(std::chrono::microseconds(2000));
        
        if (is_moving) t += dt; else t = 0.0;
    }
    return 0;
}
