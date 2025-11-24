#pragma once
#include "NetworkedModule.h"

constexpr double L = 0.80; // UGV length (wheel base) in meters
constexpr double W = 0.60; // UGV width (wheel track) in meters
constexpr double r = 0.21; // UGV wheel radius in meters
constexpr int CWheel = 8192; // counts per revolution of a wheel
constexpr int CSteering = 4096; // counts per revolution of the steering motor

ref class VC : public NetworkedModule {
public:
	VC(SM_ThreadManagement^ SM_TM, SM_VehicleControl^ SM_VC);

	//thread function
	void threadFunction() override;
	//process heartbeats
	error_state MonitorHeartbeats();

	//getshutdownflag
	bool getShutdownFlag() override;

	error_state processSharedMemory() override;

	virtual error_state connect(String^ hostName, int portNumber) override;	// Establish TCP connection
	virtual error_state communicate() override;								// Communicate over TCP connection (includes any error checking required on data)

	~VC() ;

private:
	SM_VehicleControl^ SM_VC_;
	Stopwatch^ timer;
	int Flag;
	array<unsigned char>^ SendData;         // Array to store sensor Data (only used for sensor modules)
	String^ Command;
};

