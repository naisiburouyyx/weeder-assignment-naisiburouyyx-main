#include "Controller.h"
#include "TMM.h"
#include "LiDAR.h"
#include "GNSS.h"
#include "VC.h"
#include "Display.h"
#include "CrashAvoidance.h"

/*ThreadManagement::ThreadManagement()
{
	// 初始化成员变量
	activeThreads = nullptr;
	threadConfigs = nullptr;
}*/

error_state ThreadManagement::setupSharedMemory() {
	SM_TM_ = gcnew SM_ThreadManagement;
	SM_Lidar_ = gcnew SM_Lidar;
	SM_GNSS_ = gcnew SM_GNSS;
	SM_VC_ = gcnew SM_VehicleControl;
	return error_state::SUCCESS;
}

error_state ThreadManagement::processSharedMemory() {
	return error_state::SUCCESS;
}

void ThreadManagement::shutdownModules() {
	SM_TM_->shutdown = 0xFF;
}

bool ThreadManagement::getShutdownFlag() {
	return (bit_TM & SM_TM_->shutdown);
	return true;
}

void ThreadManagement::threadFunction() {
	int i = 0;
	Console::WriteLine("Thread Management is starting...");
	threadConfigs = gcnew array<ThreadConfig^>{
		gcnew ThreadConfig(gcnew ThreadStart(gcnew LiDAR(SM_TM_, SM_Lidar_), &LiDAR::threadFunction), true, "LiDAR     Thread", bit_LIDAR)
			, gcnew ThreadConfig(gcnew ThreadStart(gcnew GNSS(SM_TM_, SM_GNSS_), &GNSS::threadFunction), false, "      GNSS      Thread", bit_GNSS)
			, gcnew ThreadConfig(gcnew ThreadStart(gcnew VC(SM_TM_, SM_VC_), &VC::threadFunction), true, "VehicleControl Thread", bit_VC)
			, gcnew ThreadConfig(gcnew ThreadStart(gcnew Display(SM_TM_, SM_Lidar_, SM_GNSS_), &Display::threadFunction), true, "Display Thread", bit_DISPLAY)
			, gcnew ThreadConfig(gcnew ThreadStart(gcnew Controller(SM_TM_, SM_VC_), &Controller::threadFunction), true, "  Controller   Thread", bit_CONTROLLER)
			, gcnew ThreadConfig(gcnew ThreadStart(gcnew CrashAvoidance(SM_TM_, SM_Lidar_, SM_VC_), &CrashAvoidance::threadFunction), false, "CrashAvoidance Thread", bit_CRASHAVOIDANCE)
	};
	//make a list of threads
	activeThreads = gcnew array<Thread^>(threadConfigs->Length);
	//make the stopwatch list
	SM_TM_->WatchList = gcnew array<Stopwatch^>(threadConfigs->Length);
	//make ThreadBarrier
	SM_TM_->ThreadBarrier = gcnew Barrier(threadConfigs->Length + 1);
	//start all streads
	for (int i = 0; i < activeThreads->Length; i++)
	{
		SM_TM_->WatchList[i] = gcnew Stopwatch;
		activeThreads[i] = gcnew Thread(threadConfigs[i]->TS);
		activeThreads[i]->Start();
	}
	//wait at TMT ThreadBarrier
	SM_TM_->ThreadBarrier->SignalAndWait();
	//start all stopwatches
	for (int i = 0; i < activeThreads->Length; i++)
	{
		SM_TM_->WatchList[i]->Start();
	}
	//start thread loop
	while (!getShutdownFlag())
	{
		if (Console::KeyAvailable) {
			Console::WriteLine();
			char key = Console::ReadKey(true).KeyChar;
			if (key == 'q' || key == 'Q') {
				//end thread loop
				Console::WriteLine("\nThread is terminating");
				break;
			}
		}
		//Console::WriteLine("Thread is running ");
		MonitorHeartbeats();
		//keep checking heartbeats
		Thread::Sleep(50);
	}

	//shutdown threads
	shutdownModules();
	//join all threads
	for (int i = 0; i < threadConfigs->Length; i++)
	{
		activeThreads[i]->Join();
	}
	Console::WriteLine("\nAll Threads terminating... ");
}

error_state ThreadManagement::MonitorHeartbeats()
{
	for (int i = 0; i < activeThreads->Length; i++)
	{
		//check heartbeat flag of thread
		if (SM_TM_->heartbeat & threadConfigs[i]->statusBit)
		{
			//if high, put ith bit(flag) down
			SM_TM_->heartbeat ^= threadConfigs[i]->statusBit;
			//reset stopwatch
			SM_TM_->WatchList[i]->Restart();
		}
		else
		{
			//check stopwatch. 
			if (SM_TM_->WatchList[i]->ElapsedMilliseconds > 2000)
			{
				//is ith process a critical process?
				if (threadConfigs[i]->isCriticalThread)
				{
					//shutdown all
					Console::WriteLine(threadConfigs[i]->ThreadName + " failure. Shutting down all threads. ");
					shutdownModules();
				}
				else
				{
					//try to restart
					Console::WriteLine(threadConfigs[i]->ThreadName + " failed.  Attempting to restart. ");
					activeThreads[i]->Abort();
					activeThreads[i] = gcnew Thread(threadConfigs[i]->TS);
					SM_TM_->ThreadBarrier = gcnew Barrier(1);
					activeThreads[i]->Start();
				}
			}
		}
	}
	return SUCCESS;
}