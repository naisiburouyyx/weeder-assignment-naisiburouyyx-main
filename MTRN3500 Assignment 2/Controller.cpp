#include "Controller.h"
//初始化控制器模块
Controller::Controller(SM_ThreadManagement^ SM_TM, SM_VehicleControl^ SM_VC)
{
	SM_TM_ = SM_TM;
	SM_VC_ = SM_VC;
	inputDevice = new ControllerInterface(1, 0);
	timer = gcnew Stopwatch;
}

//发送/接收共享内存数据
error_state Controller::processSharedMemory()
{
    Monitor::Enter(SM_VC_->lockObject); 
    try {
        // 根据任务书要求处理
        SM_VC_->Speed = inputState.rightTrigger - inputState.leftTrigger;
        SM_VC_->Steering = inputState.rightThumbX;

		// 关闭按钮为A键
        if (inputState.buttonA) {
            SM_TM_->shutdown = 0xFF;
        }
    }
    finally {
        Monitor::Exit(SM_VC_->lockObject);
    }
    return SUCCESS;
}

bool Controller::getShutdownFlag()
{
    return (bit_CONTROLLER & SM_TM_->shutdown);
}

void Controller::threadFunction()
{
    Console::WriteLine("Controller thread initialized - Xbox Controller Mode");

    // 等待所有线程就绪
    SM_TM_->ThreadBarrier->SignalAndWait();
    timer->Start();
    while (!getShutdownFlag())
    {
        try {
            MonitorHeartbeats();// 1. 处理心跳
            if (inputDevice->IsConnected()) // 2. 检查控制器连接状态
            {
                inputState = inputDevice->GetState();
                handleSpecialFunctions(); // 3. 处理特殊功能按钮
                processSharedMemory();// 4. 处理共享内存
            }
            else
            {
                // 立即停止车辆
                Monitor::Enter(SM_VC_->lockObject);
                SM_VC_->Speed = 0;
                SM_VC_->Steering = 0;
                Monitor::Exit(SM_VC_->lockObject);
                Console::WriteLine("Warning: Controller disconnected - Vehicle stopped");
            }
            Thread::Sleep(50);
        }
        catch (Exception^ e) {
            Console::WriteLine("Controller error: {0}", e->Message);
            SM_VC_->Speed = 0;
            SM_VC_->Steering = 0;
        }
    }
    // 优雅退出：确保车辆停止
    SM_VC_->Speed = 0;
    SM_VC_->Steering = 0;
    Console::WriteLine("Controller thread terminated safely");
}

error_state Controller::MonitorHeartbeats()
{
    // 简单直接的心跳更新
    if (timer->ElapsedMilliseconds >= 100) {  // 每100ms更新一次
        Monitor::Enter(SM_TM_->lockObject);
        try {
            SM_TM_->heartbeat |= bit_CONTROLLER;  // 设置心跳位
            // 同时检查是否需要关闭（基于Thread Management的信号）
            if ((SM_TM_->shutdown & bit_CONTROLLER) != 0) {
                Monitor::Enter(SM_VC_->lockObject);
                SM_VC_->Speed = 0;
                SM_VC_->Steering = 0;
                Monitor::Exit(SM_VC_->lockObject);
            }
        }
        finally {
            Monitor::Exit(SM_TM_->lockObject);
        }
        timer->Restart();
    }
    return SUCCESS;
}

void Controller::handleSpecialFunctions() // A按钮：紧急停止
{
    if (inputState.buttonA) {
        Monitor::Enter(SM_VC_->lockObject);
        SM_VC_->Speed = 0;
        SM_VC_->Steering = 0;
        Monitor::Exit(SM_VC_->lockObject);
        Console::WriteLine("Emergency stop activated");
    }
}

Controller::~Controller()
{
    delete inputDevice;
}

//原版如下
/*
error_state Controller::processHeartbeats()
{
    if ((SM_TM_->heartbeat & bit_CONTROLLER) == 0)
    {
        //put Controller bit up
        SM_TM_->heartbeat |= bit_CONTROLLER;
        //reset stopwatch
        Watch->Restart();
    }
    else
    {
        //Has the time elapsed exceeded the crash time limit?
        if (Watch->ElapsedMilliseconds > CRASH_LIMIT)
        {
            //shutdown all threads
            SM_TM_->shutdown = 0xFF;
        }
    }
    return SUCCESS;
}*/

