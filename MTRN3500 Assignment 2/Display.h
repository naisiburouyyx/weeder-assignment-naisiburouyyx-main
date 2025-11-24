#pragma once
#include "NetworkedModule.h"

ref class Display : public NetworkedModule {
public:
    Display(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar, SM_GNSS^ SM_GNSS);

    // Send/Recieve data from shared memory structures
    error_state processSharedMemory() override;

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;
    
    //process heartbeats
    error_state MonitorHeartbeats();

    error_state Display::sendToMatlab(array<double>^ xData, array<double>^ yData);

    virtual error_state connect(String^ hostName, int portNumber) override;	// Establish TCP connection
    virtual error_state communicate() override;                             // Communicate over TCP connection (includes any error checking required on data)

private:
    SM_Lidar^ SM_Lidar_;
    SM_GNSS^ SM_GNSS_;
    Stopwatch^ timer;
    array<unsigned char>^ SendData;		//store sensor Data (only used for sensor modules)
    int frameCount;
}; 
