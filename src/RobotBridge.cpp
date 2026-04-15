#include "RobotBridge.hpp"
#include <mutex>
#include <stdio.h>
#include <random>

int count = 1;
int fl = 10;

float modi[12] = {1.0,-1.0,1.0, 
                  1.0,1.0,-1.0,
                 -1.0,-1.0,1.0,
                 -1.0,1.0,-1.0};

RobotBridge::RobotBridge(mjModel* m, mjData* d)
    : m_(m), d_(d)
{
    scanSensor();
}

void RobotBridge::scanSensor()
{
    numMotor_ = m_->nu;
}

void RobotBridge::start()
{
    cmdSub_.InitChannel([this](const unitree_go::msg::dds_::MotorCmds_& c){
        std::lock_guard<std::mutex> lock(cmdMtx_);
        cmdCache_ = c;
    });
    
    statePub_.InitChannel();
    imu_statePub_.InitChannel(); // 初始化 IMU 发布
}

void RobotBridge::run()
{
    if (!m_ || !d_) return;
    if(!d_) return;

    /* 1. 应用控制 */
    {
        std::lock_guard<std::mutex> lock(cmdMtx_);
        if(cmdCache_.motor_cmd().size() == static_cast<size_t>(numMotor_))
            std::printf("MuJoCo version\n");
            for(int i = 0; i < numMotor_; ++i)
            {
                const auto& m = cmdCache_.motor_cmd()[i];
             
                
                 if((i+1)%3==0){
                    d_->ctrl[i]=m.tau() +
                              m.kp() * ( m.q()- d_->sensordata[i]) +
                              m.kd() * ( m.dq() - d_->sensordata[i + numMotor_]); //modi[i]*
                 }else{
                    d_->ctrl[i]=m.tau() +
                              m.kp() * ( m.q() - d_->sensordata[i]) +
                              m.kd() * ( m.dq() - d_->sensordata[i + numMotor_]); 
                 }
            }
                /*
                float fan2=modi[i]*m.tau() +
                              m.kp() * ( modi[i]*m.q() - d_->sensordata[i]) +
                              m.kd() * ( modi[i]*m.dq() - d_->sensordata[i + numMotor_]);
               float fan=modi[i]*(m.tau() +
                              m.kp() * (m.q() - d_->sensordata[i]) +
                              m.kd() * ( m.dq() - d_->sensordata[i + numMotor_]));
                 printf("d_->ctrl[%d]: %.4f  fan:  %.4f  fan2:  %.4f\n",i,d_->ctrl[i],fan,fan2);
                
            
            printf("====================================\n");
            */
    }

    /* 2. 拼装状态 */
    unitree_go::msg::dds_::MotorStates_ ls;
    //ls.motor_cmd().resize(numMotor_);
    for(int i = 0; i < numMotor_; ++i)
    {
    	
        auto& ms = ls.motor_states()[i];
        if((i+1)%3==13){
            ms.q()       = d_->sensordata[i]/1.6;
            ms.dq()      = d_->sensordata[i + numMotor_]/1.6;
            ms.tau_est() = d_->sensordata[i + 2*numMotor_]*1.6;  // 状态包不用增益
        }else{
            ms.q()       = d_->sensordata[i];
            ms.dq()      = d_->sensordata[i + numMotor_];
            ms.tau_est() = d_->sensordata[i + 2*numMotor_];
        }
    }
    //statePub_->Write(ls);
    statePub_.Write(ls);
    
    unitree_go::msg::dds_::IMUState_ imu_msg;
    

	// --- IMU 数据处理（含噪声扰动） ---

	const int imu_offset = 3 * numMotor_;

	// 定义随机数引擎和分布（static 保证生命周期贯穿程序，不被重复初始化）
	static std::mt19937 gen{std::random_device{}()};
	// 根据实际情况调整标准差：gyr(弧度/s), acc(m/s^2), rpy(弧度)
	static std::normal_distribution<double> dist_gyr(0.0, 0.005); 
	static std::normal_distribution<double> dist_acc(0.0, 1);
	static std::normal_distribution<double> dist_rpy(0.0, 0.002);

	// 1. 四元数 w,x,y,z (通常保持原样，噪声通过角速度和RPY体现)
	imu_msg.quaternion()[0] = d_->sensordata[imu_offset + 0];
	imu_msg.quaternion()[1] = d_->sensordata[imu_offset + 1];
	imu_msg.quaternion()[2] = d_->sensordata[imu_offset + 2];
	imu_msg.quaternion()[3] = d_->sensordata[imu_offset + 3];
	if(count%200== 0){
	// 2. 角速度 gyroscope (真值 + 高斯噪声)
	imu_msg.gyroscope()[0] = d_->sensordata[imu_offset + 4] + dist_gyr(gen)+fl;
	imu_msg.gyroscope()[1] = d_->sensordata[imu_offset + 5] + dist_gyr(gen)+fl;
	imu_msg.gyroscope()[2] = d_->sensordata[imu_offset + 6] + dist_gyr(gen);

	// 3. 加速度 accelerometer (真值 + 高斯噪声)
	imu_msg.accelerometer()[0] = d_->sensordata[imu_offset + 7] + dist_acc(gen)+fl;
	imu_msg.accelerometer()[1] = d_->sensordata[imu_offset + 8] + dist_acc(gen)+fl;
	imu_msg.accelerometer()[2] = d_->sensordata[imu_offset + 9] + dist_acc(gen);
	}else{
	    imu_msg.gyroscope()[0] = d_->sensordata[imu_offset + 4] + dist_gyr(gen);
		imu_msg.gyroscope()[1] = d_->sensordata[imu_offset + 5] + dist_gyr(gen);
		imu_msg.gyroscope()[2] = d_->sensordata[imu_offset + 6] + dist_gyr(gen);

		// 3. 加速度 accelerometer (真值 + 高斯噪声)
		imu_msg.accelerometer()[0] = d_->sensordata[imu_offset + 7] + dist_acc(gen);
		imu_msg.accelerometer()[1] = d_->sensordata[imu_offset + 8] + dist_acc(gen);
		imu_msg.accelerometer()[2] = d_->sensordata[imu_offset + 9] + dist_acc(gen);
	}
	count++;
		// 4. RPY 欧拉角 (真值 + 高斯噪声)
		imu_msg.rpy()[0] = d_->sensordata[imu_offset + 10] + dist_rpy(gen);
		imu_msg.rpy()[1] = d_->sensordata[imu_offset + 11] + dist_rpy(gen);
		imu_msg.rpy()[2] = d_->sensordata[imu_offset + 12] + dist_rpy(gen);

	// 5. 温度
	imu_msg.temperature(25);

	// 发布 IMU 数据
	imu_statePub_.Write(imu_msg);
	
    /*
    // 从 MuJoCo 读取 IMU 数据
    const int imu_offset = 3 * numMotor_;

    // 四元数 w,x,y,z
    imu_msg.quaternion()[0] = d_->sensordata[imu_offset + 0];  // w
    imu_msg.quaternion()[1] = d_->sensordata[imu_offset + 1];  // x
    imu_msg.quaternion()[2] = d_->sensordata[imu_offset + 2];  // y
    imu_msg.quaternion()[3] = d_->sensordata[imu_offset + 3];  // z

    // 角速度 gyroscope
    imu_msg.gyroscope()[0] = d_->sensordata[imu_offset + 4];   // x
    imu_msg.gyroscope()[1] = d_->sensordata[imu_offset + 5];   // y
    imu_msg.gyroscope()[2] = d_->sensordata[imu_offset + 6];   // z

    // 加速度 accelerometer
    imu_msg.accelerometer()[0] = d_->sensordata[imu_offset + 7];  // x
    imu_msg.accelerometer()[1] = d_->sensordata[imu_offset + 8];  // y
    imu_msg.accelerometer()[2] = d_->sensordata[imu_offset + 9];  // z

    // RPY 欧拉角 (MuJoCo 直接提供)
    imu_msg.rpy()[0] = d_->sensordata[imu_offset + 10];
    imu_msg.rpy()[1] = d_->sensordata[imu_offset + 11];
    imu_msg.rpy()[2] = d_->sensordata[imu_offset + 12];

    // 温度 (填 0 即可，仿真无温度)
    imu_msg.temperature(25);
    imu_statePub_.Write(imu_msg);
    */
    
    
    // ———————————— IMU 调试打印 ————————————
    printf("\n========== IMU DEBUG ==========\n");
    printf("Quat(w,x,y,z):    %.3f, %.3f, %.3f, %.3f\n",
           imu_msg.quaternion()[0],
           imu_msg.quaternion()[1],
           imu_msg.quaternion()[2],
           imu_msg.quaternion()[3]);

    printf("Gyro (x,y,z):     %.3f, %.3f, %.3f\n",
           imu_msg.gyroscope()[0],
           imu_msg.gyroscope()[1],
           imu_msg.gyroscope()[2]);

    printf("Acc  (x,y,z):     %.3f, %.3f, %.3f\n",
           imu_msg.accelerometer()[0],
           imu_msg.accelerometer()[1],
           imu_msg.accelerometer()[2]);

    printf("RPY  (r,p,y):     %.3f, %.3f, %.3f\n",
           imu_msg.rpy()[0],
           imu_msg.rpy()[1],
           imu_msg.rpy()[2]);

    printf("Temp:             %d\n", imu_msg.temperature());
    printf("================================\n");
    

    // 发布 IMU 数据
   
}





