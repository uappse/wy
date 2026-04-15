// motor_pub.cpp  -- CycloneDDS isocpp2 accessor style publisher
#include <chrono>
#include <thread>
#include <cstdint>
#include <math.h>
// Generated headers (from idlc -l cxx)
#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "dds_channel_publisher.hpp"

constexpr double PosStopF  = (2.146E+9);
constexpr double VelStopF  = (16000.0);

/* ---------- 关节目标 ---------- */
double stand_up_joint_pos[12]   = {0.00571868, 0.608813, -1.11763, -0.00571868, 0.608813, -1.11763,
                                   0.00571868, 0.608813, -1.01763, -0.00571868, 0.608813, -1.01763};
double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375,
                                   0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};

/* ---------- 踱步动作关节目标 ---------- */
// 左前腿和右后腿抬起（摆动相）
double pace_swing_legs[12] = {0.15, 0.4, -0.8, -0.00571868, 0.608813, -1.21763,
                               0.00571868, 0.608813, -1.21763, -0.15, 0.4, -0.8};
// 所有腿支撑（支撑相）
double pace_support_legs[12] = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
                                
float Correct_joint_pos[12]= {-0.07706,1.249658,-2.78286, 0.062257,1.245298,-2.75348,-0.42017,1.252771,-2.788727,0.4154807,1.2362706,-2.745696};


int main(int, char**)
{

  using Cmd  = unitree_go::msg::dds_::MotorCmd_;
  using Cmds = unitree_go::msg::dds_::MotorCmds_;
  
  DDSChannelPublisher<Cmds> motor_pub("rt/motor_cmds");
  motor_pub.InitChannel();

  std::cout << "waiting discovery..." << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(1));
  std::cout << "start writing." << std::endl;

  // 4) Prepare one message: fill the fixed-size array of 20 MotorCmd_
  Cmds out{};
  auto& arr = out.motor_cmd();  // array-like reference (e.g., std::array or dds::core::array)
  for (std::size_t i = 0; i < arr.size(); ++i) {
    Cmd c{};
    // Accessor-style setters:
    c.mode(static_cast<std::uint8_t>(i < 12 ? 0x01 : 0x00)); // enable first 12 motors
    c.q(PosStopF);
    c.kp(0.0f);
    c.dq(VelStopF);
    c.kd(0.0f);
    c.tau(0.0f);
    // reserve is a fixed-size array; set via the returned reference
    auto& r = c.reserve();       // array-like ref of size 3
    r[0] = r[1] = r[2] = 0u;

    arr[i] = c;                  // assign into the fixed-size array
  }

  // 5) Publish periodically
  std::cout<<"pub start."<<std::endl;
  std::cout<<"Init."<<std::endl;
  motor_pub.Write(out);
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  std::cout<<"Stand, Pace, and Down."<<std::endl;
  double dt = 0.005;          // 500 Hz
  double t  = 0.0;
  while (t < 18.0) {          // 跑 12 秒：前 3 秒站起，中间 6 秒trot步态，后 3 秒趴下
        /* 4.1 计算 phase */
        double phase = 0.0;
        if (t < 3.0) {          //  initialize
            phase = std::tanh(t / 1.2);
        }else if(t<6.0){
             phase = std::tanh((t- 3.0) / 1.2);
        } else if (t < 15.0) {   // trot gait
            phase = 0.5 * (1.0 + std::sin(3.14159 * (t - 6.0) / 1.5)); // 加快踏步频率
        } else {                // stand down
            phase = std::tanh((t - 15.0) / 1.2);
        }

        /* 4.2 填 12 个关节 */
	  for (int i = 0; i < 12; ++i) {
	      Cmd c{};
	      c.mode(0x01); // 确保所有12个电机都启用
	      double q_tgt = 0.0;
	      if (t < 3.0) {          // initialize
            q_tgt= (float)(phase * stand_down_joint_pos[i] + (1.0 - phase) * Correct_joint_pos[i]);
	      }else if(t<6.0){
            q_tgt = phase * stand_up_joint_pos[i] + (1 - phase) * stand_down_joint_pos[i];
        }else if (t < 15.0) {   // trot gait
	          // 实现trot步态：对角腿交替运动
	          double swing_phase = 0.0;
	          // 计算当前步态周期和相位，确保两组对角腿交替摆动
            double cycle_time = 1.0; // 步态周期为1秒
            double time_in_cycle = fmod((t - 3.0), cycle_time);
            
            // 第一组对角腿：左前腿(0-2)和右后腿(9-11)
            if (i >= 0 && i <= 2) {
                if (time_in_cycle < cycle_time / 2.0) { // 第一组处于摆动相
                    // 左前腿摆动，使用平滑的过渡函数
                    double swing_phase = 1.0* (1.0 + std::sin(3.14159 * time_in_cycle / (cycle_time / 2.0) - 3.14159 / 2.0));
                    if (i == 0) { // 左前腿髋关节
                        q_tgt = stand_up_joint_pos[i] ; // 大腿向前摆动
                    } else if (i == 1) { // 左前腿踝关节
                        q_tgt = stand_up_joint_pos[i]-swing_phase * 0.35; // 脚踝配合运动
                    } else if (i == 2) { // 左前腿膝关节
                        q_tgt = stand_up_joint_pos[i] - swing_phase * 0.25; // 小腿弯曲
                    }
                } else { // 第一组处于支撑相
                    // 左前腿支撑，保持稳定
                    q_tgt = stand_up_joint_pos[i];
                }
            } else if (i >= 9 && i <= 11) {
                if (time_in_cycle < cycle_time / 2.0) { // 第一组处于摆动相
                    // 右后腿摆动，使用平滑的过渡函数
                    double swing_phase = 1.0 * (1.0 + std::sin(3.14159 * time_in_cycle / (cycle_time / 2.0) - 3.14159 / 2.0));
                    if (i == 9) { // 右后腿髋关节
                        q_tgt = stand_up_joint_pos[i]; // 大腿向后摆动
                    } else if (i == 10) { // 右后腿踝关节
                        q_tgt = stand_up_joint_pos[i]-swing_phase * 0.35; // 脚踝配合运动
                    } else if (i == 11) { // 右后腿膝关节
                        q_tgt = stand_up_joint_pos[i] - swing_phase * 0.25; // 小腿伸展
                    }
                } else { // 第一组处于支撑相
                    // 右后腿支撑，保持稳定
                    q_tgt = stand_up_joint_pos[i];
                }
            } else if (i >= 3 && i <= 5) {
                if (time_in_cycle >= cycle_time / 2.0) { // 第二组处于摆动相
                    // 右前腿摆动，使用平滑的过渡函数
                    double swing_phase = 1.0 * (1.0 + std::sin(3.14159 * (time_in_cycle - cycle_time / 2.0) / (cycle_time / 2.0) - 3.14159 / 2.0));
                    if (i == 3) { // 右前腿髋关节
                        q_tgt = stand_up_joint_pos[i]; // 大腿向后摆动
                    } else if (i == 4) { // 右前腿踝关节
                        q_tgt = stand_up_joint_pos[i]+ swing_phase * 0.35; // 脚踝配合运动
                    } else if (i == 5) { // 右前腿膝关节
                        q_tgt = stand_up_joint_pos[i] - swing_phase * 0.25; // 小腿弯曲
                    }
                } else { // 第二组处于支撑相
                    // 右前腿支撑，保持稳定
                    q_tgt = stand_up_joint_pos[i];
                }
            } else if (i >= 6 && i <= 8) {
                if (time_in_cycle >= cycle_time / 2.0) { // 第二组处于摆动相
                    // 左后腿摆动，使用平滑的过渡函数
                    double swing_phase = 1.0 * (1.0 + std::sin(3.14159 * (time_in_cycle - cycle_time / 2.0) / (cycle_time / 2.0) - 3.14159 / 2.0));
                    if (i == 6) { // 左后腿髋关节
                        q_tgt = stand_up_joint_pos[i] ; // 大腿向前摆动
                    } else if (i == 7) { // 左后腿踝关节
                        q_tgt = stand_up_joint_pos[i]+swing_phase * 0.35; // 脚踝配合运动
                    } else if (i == 8) { // 左后腿膝关节
                        q_tgt = stand_up_joint_pos[i] - swing_phase * 0.25; // 小腿伸展
                    }
                } else { // 第二组处于支撑相
                    // 左后腿支撑，保持稳定
                    q_tgt = stand_up_joint_pos[i];
                }
            }
	      }else {                // stand down
	          q_tgt = phase * stand_down_joint_pos[i] + (1 - phase) * stand_up_joint_pos[i];
	      }
	      c.q(q_tgt);
	      c.dq(0.0);
	      if (t < 3.0) {          // initialize
	          c.kp(phase * 50.0 + (1 - phase) * 20.0);
	      }else if (t < 6.0) {   // stand
	          c.kp(50.0);
	      } else if (t < 15.0) {   // trot gait
	          c.kp(40.0);
	      } else {                // stand down
	          c.kp(50.0);
	      }
	      c.kd(5);
	      c.tau(0.0);
	      auto& r = c.reserve();       // array-like ref of size 3
              r[0] = r[1] = r[2] = 0u;
	      arr[i] = c; 
	  }            
         motor_pub.Write(out);
         std::this_thread::sleep_for(std::chrono::microseconds(2000)); // 修正为2000微秒 = 2毫秒
         t += dt;
  }
  std::cout<<"pub end."<<std::endl;
  return 0;
}

