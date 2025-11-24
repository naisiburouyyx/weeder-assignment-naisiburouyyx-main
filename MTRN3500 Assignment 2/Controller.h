#pragma once
#include "ControllerInterface.h"
#include "UGVModule.h"

ref class Controller : public UGVModule {
public:
    Controller(SM_ThreadManagement^ SM_TM, SM_VehicleControl^ SM_VC);

    // Send/Recieve data from shared memory structures
    error_state processSharedMemory() override;

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;

    //Monitor Heartbeats-必备
    error_state MonitorHeartbeats();

    ~Controller();

private:
    // Add any additional data members or helper functions here
    SM_VehicleControl^ SM_VC_;
    ControllerInterface* inputDevice;
    controllerState inputState;
    Stopwatch^ timer;  //秒表计时
    Stopwatch^ performanceMonitor;       // 新增：性能监控
    // 新增可配置参数
    const double MAX_STEERING_ANGLE = 40.0;   // 最大转向角
    const double MAX_SPEED = 1.0;             // 最大速度
    const int HEARTBEAT_INTERVAL = 100;       // 心跳间隔(ms)
    const int DISCONNECT_TIMEOUT = 2000;      // 断开超时(ms)
    void handleSpecialFunctions();
};

/*原版
private:
    // Add any additional data members or helper functions here
    SM_VehicleControl^ SM_VC_;
    Stopwatch^ Watch;
    ControllerInterface* controllerInterface;
    controllerState currentState;
*/