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
double stand_up_joint_pos[12]   = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                   0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375,
                                   0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};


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
    c.mode(static_cast<std::uint8_t>(i == 0 ? 0x01 : 0x00)); // enable only motor 0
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
  std::cout<<"Stand and Down."<<std::endl;
  double dt = 0.002;          // 500 Hz
  double t  = 0.0;
  while (t < 6.0) {           // 跑 6 秒：前 3 秒站起，后 3 秒趴下
        /* 4.1 计算 phase */
        double phase = 0.0;
        if (t < 3.0) {          // stand up
            phase = std::tanh(t / 1.2);
        } else {                // stand down
            phase = std::tanh((t - 3.0) / 1.2);
        }

        /* 4.2 填 12 个关节 */
	  for (int i = 0; i < 12; ++i) {
	      Cmd c{};
	      double q_tgt = (t < 3.0) ? (phase * stand_up_joint_pos[i]   + (1 - phase) * stand_down_joint_pos[i])
		                  : (phase * stand_down_joint_pos[i] + (1 - phase) * stand_up_joint_pos[i]);
	      c.q()  = q_tgt;
	      c.dq() = 0;
	      c.kp() = (t < 3.0) ? (phase * 50.0 + (1 - phase) * 20.0) : 50.0;
	      c.kd() = 3.5;
	      c.tau()= 0;
	      auto& r = c.reserve();       // array-like ref of size 3
              r[0] = r[1] = r[2] = 0u;
	      arr[i] = c; 
	  }            
         motor_pub.Write(out);
         std::this_thread::sleep_for(std::chrono::microseconds(2));
         t += dt;
  }
  std::cout<<"pub end."<<std::endl;
  return 0;
}
