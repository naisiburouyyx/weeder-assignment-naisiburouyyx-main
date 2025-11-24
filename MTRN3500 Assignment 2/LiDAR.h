#pragma once
#include "NetworkedModule.h"

ref class LiDAR : public NetworkedModule {
public:
    LiDAR(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar);

    void threadFunction() override;
    bool getShutdownFlag() override;
    error_state processSharedMemory() override;

    error_state connect(String^ hostName, int portNumber) override;
    error_state communicate() override;

    // 辅助方法
    error_state MonitorHeartbeats();
    error_state checkData();
    error_state validateLidarData();
    error_state convertToCartesian();  // 极坐标转笛卡尔坐标

    ~LiDAR();

private:
    SM_Lidar^ SM_Lidar_;     
    Stopwatch^ timer;              
    array<unsigned char>^ rawData;    // 原始LiDAR数据
    String^ Command;
    String^ Response;
    array<String^>^ StringArray;
    // 配置常量
    const int LIDAR_PORT = 23000;
    const int HEARTBEAT_INTERVAL = 100;
    const int NUM_LIDAR_POINTS = 361;  // 361个数据点
    const double MAX_DISTANCE = 30.0;  // 最大检测距离(m)

    // 数据转换方法
    void initializeAngles();
    bool verifyDataIntegrity();
};