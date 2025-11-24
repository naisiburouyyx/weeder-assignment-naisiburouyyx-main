#pragma once
#include <UGVModule.h>

ref struct ThreadConfig
{
    ThreadStart^ TS;
    bool isCriticalThread;
    TimeSpan^ timeoutPeriod;  // 新增：超时设置
    String^ ThreadName;
    uint8_t statusBit;

    ThreadConfig(ThreadStart^ ts, bool critical, String^ desc, uint8_t bit)
    {
        TS = ts;
        isCriticalThread = critical;
        ThreadName = desc;
        statusBit = bit;
        timeoutPeriod = TimeSpan::FromMilliseconds(500);  // 500ms超时
    }

    //property ThreadStart^ TaskDelegate { ThreadStart^ get() { return TS; } }
    //property bool IsCritical { bool get() { return isCriticalThread; } }
    //property String^ Descriptor { String^ get() { return ThreadName; } }
    //property uint8_t StatusBit { uint8_t get() { return statusBit; } }
};

ref class ThreadManagement : public UGVModule {
public:
    // Create shared memory objects
    error_state setupSharedMemory();

    // Send/Recieve data from shared memory structures
    error_state processSharedMemory() override;

    // Shutdown all modules in the software
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;

    error_state MonitorHeartbeats();

private:
    // Add any additional data members or helper functions here
    SM_VehicleControl^ SM_VC_;
    SM_Lidar^ SM_Lidar_;
    SM_GNSS^ SM_GNSS_;
    array<Thread^>^ activeThreads;              // 存储活跃线程
    array<ThreadConfig^>^ threadConfigs;    // 存储线程配置
};


//参考原方案
/*
ref class ThreadDescriptor  // 改用class而不是struct
{
private:
    ThreadStart^ taskDelegate;
    bool isCriticalThread;
    String^ descriptor;
    uint8_t statusBit;
    TimeSpan^ timeoutPeriod;  // 新增：超时设置

public:
    ThreadDescriptor(ThreadStart^ delegate, bool critical, String^ desc, uint8_t bit)
    {
        taskDelegate = delegate;
        isCriticalThread = critical;
        descriptor = desc;
        statusBit = bit;
        timeoutPeriod = TimeSpan::FromMilliseconds(500);  // 500ms超时
    }

    property ThreadStart^ TaskDelegate { ThreadStart^ get() { return taskDelegate; } }
    property bool IsCritical { bool get() { return isCriticalThread; } }
    property String^ Descriptor { String^ get() { return descriptor; } }
    property uint8_t StatusBit { uint8_t get() { return statusBit; } }
};*/