#include "VC.h"

VC::VC(SM_ThreadManagement^ SM_TM, SM_VehicleControl^ SM_VC)
{
	SM_TM_ = SM_TM;
	SM_VC_ = SM_VC;
	timer = gcnew Stopwatch();
	Flag = 0;
}

void VC::threadFunction()
{
	Console::WriteLine("VehicleControl thread is starting...");
	//setup stopwatch
	timer = gcnew Stopwatch;
	//wait at barrier
	SM_TM_->ThreadBarrier->SignalAndWait();
	//start stopwatch
	timer->Start();
	//start thread loop
	connect(WEEDER_ADDRESS, 25000);
	communicate();
	while (!getShutdownFlag())
	{
		MonitorHeartbeats();
		Flag = !Flag;
		processSharedMemory();
		Thread::Sleep(20);
	}
	Stream->Close();
	Client->Close();
	Console::WriteLine("VehicleControl thread is terminating");
}

error_state VC::MonitorHeartbeats()
{
	if ((SM_TM_->heartbeat & bit_VC) == 0)
	{
		SM_TM_->heartbeat |= bit_VC;
		//reset stopwatch
		timer->Restart();
	}
	else
	{
		//Has the time elapsed exceeded the crash time limit?
		if (timer->ElapsedMilliseconds > 2000)
		{
			//shutdown all threads
			SM_TM_->shutdown = 0xFF;
		}
	}
	return SUCCESS;
}

bool VC::getShutdownFlag()
{
	return (bit_VC & SM_TM_->shutdown);
}

error_state VC::processSharedMemory()
{
	Monitor::Enter(SM_TM_->lockObject);
	double steer_40 = SM_VC_->Steering * -40;
	if (abs(steer_40) > 40 && abs(SM_VC_->Speed) > 1)
	{
		printError(ERR_INVALID_DATA);
		return ERR_INVALID_DATA;
	}
	if (SM_VC_->Speed < 0)
		SM_VC_->label = 0;
	if (SM_VC_->label == 1)
		SM_VC_->Speed = 0;
	Command = "# " + steer_40.ToString("F1") + " " + SM_VC_->Speed.ToString("F1") + " " + (Flag ? "1" : "0") + " #";

	//Console::WriteLine(Command);
	SendData = Encoding::ASCII->GetBytes(Command);
	//send STX first  
	//Stream->WriteByte(0x02);
	//send command
	Stream->Write(SendData, 0, SendData->Length);
	//send ETX
	//Stream->WriteByte(0x03);
	Threading::Thread::Sleep(50);
	//Console::WriteLine("VehicleControl processSharedMemory thread is exiting");
	Monitor::Exit(SM_TM_->lockObject);
	return SUCCESS;
}

error_state VC::connect(String^ hostName, int portNumber) 	// Establish TCP connection
{
	Client = gcnew TcpClient(hostName, portNumber);
	Stream = Client->GetStream();
	Client->SendBufferSize = 1024;
	Client->ReceiveBufferSize = 1024;
	Client->SendTimeout = 500;
	Client->ReceiveTimeout = 500;
	Client->NoDelay = true;

	SendData = gcnew array<unsigned char>(64);
	ReadData = gcnew array<unsigned char>(2500);

	return error_state::SUCCESS;
}
error_state VC::communicate()
{
	String^ ID = gcnew String("5608849\n");
	array<unsigned char>^ SendID;
	//array<unsigned char>^ ReadID;
	SendID = gcnew array<unsigned char>(10);
	//ReadID = gcnew array<unsigned char>(2500);
	SendID = Encoding::ASCII->GetBytes(ID);
	Stream->Write(SendID, 0, SendID->Length);
	//Stream->Read(ReadID, 0, ReadID->Length);

	return error_state::SUCCESS;
}