#pragma once
#include <mujoco/mujoco.h>
#include "dds_channel_publisher.hpp"
#include "dds_channel_subscriber.hpp"

/* ---------- IDL 消息 ---------- */
#include "motor_cmd.hpp"
#include "motor_cmds.hpp"
#include "motor_states.hpp"
#include "motor_state.hpp"
#include "imu_state.hpp"

class RobotBridge
{
public:
    RobotBridge(mjModel* m, mjData* d);
    void start();   // 启动 DDS 接收
    void run();     // 1 kHz 调用：读指令 + 发状态

    
private:
    void scanSensor();

    int numMotor_ = 0;
    mjModel* m_ = nullptr;
    mjData*  d_ = nullptr;

    /* DDS 
    std::unique_ptr<DDSChannelSubscriber<unitree_go::msg::dds_::MotorCmds_>> cmdSub_;
    std::unique_ptr<DDSChannelPublisher<unitree_go::msg::dds_::MotorCmds_>>  statePub_;
    unitree_go::msg::dds_::MotorCmds_ cmdCache_; // 最新控制
     */
     DDSChannelSubscriber<unitree_go::msg::dds_::MotorCmds_> cmdSub_{"rt/motor_cmds"};
    DDSChannelPublisher<unitree_go::msg::dds_::MotorStates_>  statePub_{"rt/motor_states"};
    DDSChannelPublisher<unitree_go::msg::dds_::IMUState_>  imu_statePub_{"rt/imu_states"};
    unitree_go::msg::dds_::MotorCmds_ cmdCache_; // 最新控制

    std::mutex cmdMtx_;
};
