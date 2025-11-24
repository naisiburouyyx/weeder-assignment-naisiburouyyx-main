#pragma once
#include "UGVModule.h"

ref class CrashAvoidance : public UGVModule {
public:
    CrashAvoidance(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar, SM_VehicleControl^ SM_VC);

    // Send/Recieve data from shared memory structures
    error_state processSharedMemory() override;

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;

    //process heartbeats-LYT新加
    error_state MonitorHeartbeats();

    ~CrashAvoidance() {};
private:
    SM_Lidar^ SM_Lidar_;
    SM_VehicleControl^ SM_VC_;
    Stopwatch^ timer;
    int avoidanceCount;  // 防撞触发计数

    // 新增辅助方法
    int calculateAngle();
    int calculateScanRange();
    bool scanForObstacles(int centralAngle, int angleRange);
    double calculateDistance(int angle);
    void executeSafetyStop();
};