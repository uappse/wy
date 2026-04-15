// motor_pub.cpp  -- CycloneDDS isocpp2 accessor style publisher
#include <chrono>
#include <thread>
#include <cstdint>
// Generated headers (from idlc -l cxx)
#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "dds_channel_publisher.hpp"

int main(int, char**)
{

  using Cmd  = unitree_go::msg::dds_::MotorCmd_;
  using Cmds = unitree_go::msg::dds_::MotorCmds_;
  
  DDSChannelPublisher<Cmds> motor_pub("rt/motor_cmds");
  motor_pub.InitChannel();


  std::cout << "waiting discovery..." << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(4));
  std::cout << "start writing." << std::endl;

  // 4) Prepare one message: fill the fixed-size array of 20 MotorCmd_
  Cmds out{};
  auto& arr = out.motor_cmd();  // array-like reference (e.g., std::array or dds::core::array)
  for (std::size_t i = 0; i < arr.size(); ++i) {
    Cmd c{};
    // Accessor-style setters:
    c.mode(static_cast<std::uint8_t>(i == 0 ? 0x01 : 0x00)); // enable only motor 0
    c.q(1.2f);
    c.dq(0.0f);
    c.tau(-0.8f);
    c.kp(50.0f);
    c.kd(3.5f);
    // reserve is a fixed-size array; set via the returned reference
    auto& r = c.reserve();       // array-like ref of size 3
    r[0] = r[1] = r[2] = 0u;

    arr[i] = c;                  // assign into the fixed-size array
  }

  // 5) Publish periodically
  std::cout<<"pub start."<<std::endl;
  std::cout<<"move."<<std::endl;
  motor_pub.Write(out);
  std::this_thread::sleep_for(std::chrono::milliseconds(3000));
  
  std::cout<<"back."<<std::endl;
  for (std::size_t i = 0; i < arr.size(); ++i) {
    Cmd c{};
    // Accessor-style setters:
    c.mode(static_cast<std::uint8_t>(i == 0 ? 0x01 : 0x00)); // enable only motor 0
    c.q(0.2f);
    c.dq(0.1f);
    c.tau(0.2f);
    c.kp(0.01f);
    c.kd(0.01f);
    // reserve is a fixed-size array; set via the returned reference
    auto& r = c.reserve();       // array-like ref of size 3
    r[0] = r[1] = r[2] = 0u;

    arr[i] = c;                  // assign into the fixed-size array
  }
  motor_pub.Write(out);
  std::this_thread::sleep_for(std::chrono::milliseconds(3000));
  
  std::cout<<"stop."<<std::endl;
  for (std::size_t i = 0; i < arr.size(); ++i) {
    Cmd c{};
    // Accessor-style setters:
    c.mode(static_cast<std::uint8_t>(i == 0 ? 0x01 : 0x00)); // enable only motor 0
    c.q(0.0f);
    c.dq(0.0f);
    c.tau(0.0f);
    c.kp(0.0f);
    c.kd(0.0f);
    // reserve is a fixed-size array; set via the returned reference
    auto& r = c.reserve();       // array-like ref of size 3
    r[0] = r[1] = r[2] = 0u;

    arr[i] = c;                  // assign into the fixed-size array
  }
  motor_pub.Write(out);
  std::this_thread::sleep_for(std::chrono::seconds(1));
  std::cout<<"pub end."<<std::endl;
  return 0;
}
