#include "CrashAvoidance.h"

const int BASE_SCAN_ANGLE = 180;                // 基础扫描角度（正前方）
const int BASE_SCAN_RANGE = 15;                 // 基础扫描范围(度)
const int MAX_ANGLE_SHIFT = 60;                 // 最大角度偏移(度)
const int RANGE_EXPANSION = 20;                 // 范围扩展(度)

CrashAvoidance::CrashAvoidance(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar, SM_VehicleControl^ SM_VC)
{
	avoidanceCount = 0;  // 新增：防撞触发计数
	SM_Lidar_ = SM_Lidar;
	SM_TM_ = SM_TM;
	SM_VC_ = SM_VC;
	timer = gcnew Stopwatch;
}

error_state CrashAvoidance::processSharedMemory() 
{
    Monitor::Enter(SM_VC_->lockObject);
    try {
        SM_VC_->label = 0; // 重置防撞标志
        if (SM_VC_->Speed > 0) { // 只在车辆前进时检查碰撞
            // 动态计算检测区域
            int Angle = calculateAngle();
            int angleRange = calculateScanRange();

            // 扫描检测区域内的障碍物
            bool collisionDetected = scanForObstacles(Angle, angleRange);

            if (collisionDetected) {
                SM_VC_->Speed = 0; // 触发防撞措施
                SM_VC_->label = 1;
                avoidanceCount++;
                Console::WriteLine("Crash avoided! Count: {0}", avoidanceCount);
            }
        }
    }
    finally {
        Monitor::Exit(SM_VC_->lockObject);
    }
    return SUCCESS;
}

bool CrashAvoidance::getShutdownFlag()
{
    return (bit_CRASHAVOIDANCE & SM_TM_->shutdown);
}

void CrashAvoidance::threadFunction()
{
    Console::WriteLine("CrashAvoidance thread starting...");
    timer = gcnew Stopwatch;
    SM_TM_->ThreadBarrier->SignalAndWait();
    timer->Start();
    while (!getShutdownFlag())
    {
        try {
            MonitorHeartbeats();        // 处理心跳
            if (SM_VC_->Speed > 0) { // 只在车辆运动时进行碰撞检测
                processSharedMemory();
            }
            else {
                Monitor::Enter(SM_VC_->lockObject);
                SM_VC_->label = 0;
                Monitor::Exit(SM_VC_->lockObject);
            }
            Thread::Sleep(25);  
        }
        catch (Exception^ e) {
            Console::WriteLine("CrashAvoidance error: {0}", e->Message);
        }
    }
    Console::WriteLine("CrashAvoidance thread terminated safely. Total avoidances: {0}", avoidanceCount);
}

error_state CrashAvoidance::MonitorHeartbeats()
{
    if (timer->ElapsedMilliseconds >= 2000) {
        Monitor::Enter(SM_TM_->lockObject);
        try {
            SM_TM_->heartbeat |= bit_CRASHAVOIDANCE;  // 设置心跳位
        }
        finally {
            Monitor::Exit(SM_TM_->lockObject);
        }
        timer->Restart();
    }
    return SUCCESS;
}

int CrashAvoidance::calculateAngle()
{
    int angleShift = static_cast<int>(SM_VC_->Steering * MAX_ANGLE_SHIFT);
    return BASE_SCAN_ANGLE - angleShift;  // 右转时中心左移，左转时中心右移
}

int CrashAvoidance::calculateScanRange()
{
    double steeringMagnitude = std::abs(SM_VC_->Steering);  // 0.0 到 1.0
    int rangeExpansion = static_cast<int>(steeringMagnitude * RANGE_EXPANSION);
    return BASE_SCAN_RANGE + rangeExpansion;
}

bool CrashAvoidance::scanForObstacles(int centralAngle, int angleRange)
{
    int obstaclesFound = 0;

    // 扫描中心角度±范围的扇形区域
    for (int angle = centralAngle - angleRange; angle <= centralAngle + angleRange; angle++) {
        // 确保角度在有效范围内[0, 360]
        int validAngle = angle;
        if (validAngle < 0) validAngle += 360;
        if (validAngle >= 360) validAngle -= 360;

        if (validAngle >= 0 && validAngle < SM_Lidar_->x->Length) {
            double distance = calculateDistance(validAngle);
            if (distance > 0 && distance <= 1000.0) {   // 检查是否在碰撞距离内且距离有效
                obstaclesFound++;
                Console::WriteLine("  Obstacle at angle {0}: {1:F0}mm", validAngle, distance);
                return true;
            }
        }
    }
    return false;  // 未发现障碍物
}

double CrashAvoidance::calculateDistance(int angle)
{
    double x = SM_Lidar_->x[angle];
    double y = SM_Lidar_->y[angle];
    return std::sqrt(x * x + y * y);
}
