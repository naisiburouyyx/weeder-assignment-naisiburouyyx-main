#include "LiDAR.h"

LiDAR::LiDAR(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar)
{
    SM_TM_ = SM_TM;
    SM_Lidar_ = SM_Lidar;
    timer = gcnew Stopwatch;
}

void LiDAR::threadFunction()
{
	Console::WriteLine("LiDAR is starting...");
	timer = gcnew Stopwatch;
	SM_TM_->ThreadBarrier->SignalAndWait();
	timer->Start();
	error_state connResult = connect(WEEDER_ADDRESS, LIDAR_PORT);
	if (connResult != SUCCESS) {
		Console::WriteLine("LiDAR connection failed");
		return;
	}
	communicate();
	while (!getShutdownFlag())
	{
		try {
			MonitorHeartbeats();

			// 获取和处理数据
			error_state dataResult = checkData();
			if (dataResult == SUCCESS) {
				processSharedMemory();
			}
			Thread::Sleep(20);  
		}
		catch (Exception^ e) {
			Console::WriteLine("LiDAR error: {0}", e->Message);
		}
	}
	if (Stream != nullptr) Stream->Close();
	if (Client != nullptr) Client->Close();
	Console::WriteLine("LiDAR thread terminated");
}

error_state LiDAR::MonitorHeartbeats()
{
	if ((SM_TM_->heartbeat & bit_LIDAR) == 0)
	{
		SM_TM_->heartbeat |= bit_LIDAR;
		timer->Restart(); //reset 
	}
	else
	{
		if (timer->ElapsedMilliseconds > 2000.0)
		{
			SM_TM_->shutdown = 0xFF;
		}
	}
	return SUCCESS;
}

error_state LiDAR::checkData()
{
	Command = "sRN LMDscandata";// sMN mLMPsetscancfg + 5000 + 1 + 5000 + 450000 + 2250000";
	rawData = Encoding::ASCII->GetBytes(Command);
	//send STX first
	Stream->WriteByte(0x02);
	//send command
	Stream->Write(rawData, 0, rawData->Length);
	//send ETX
	Stream->WriteByte(0x03);
	Threading::Thread::Sleep(20);
	try {
		if (Stream->DataAvailable)
		{
			//read response
			Stream->Read(ReadData, 0, ReadData->Length);
			//get ASCII response
			Response = Encoding::ASCII->GetString(ReadData);
			Threading::Thread::Sleep(50);
			//print response
			array<wchar_t>^ space = { ' ' };
			StringArray = Response->Split(space);
		}
	}
	catch (const std::exception& e) {
		std::cerr << "Error: " << e.what() << std::endl;
		printError(ERR_NO_DATA);
		return ERR_NO_DATA;
	}
	return SUCCESS;
}

error_state LiDAR::processSharedMemory()
{
	Monitor::Enter(SM_Lidar_->lockObject);
	try {
		double StartAngle = System::Convert::ToUInt32(StringArray[23], 16);
		double Resolution = System::Convert::ToUInt32(StringArray[24], 16) / 10000.0;
		int NumRanges = System::Convert::ToUInt16(StringArray[25], 16);

		array<double>^ Range = gcnew array<double>(NumRanges);

		// 验证数据点数匹配
		if (NumRanges != NUM_LIDAR_POINTS) {
			Console::WriteLine("LiDAR data points mismatch: {0}", NumRanges);
			return ERR_INVALID_DATA;
		}

		for (int i = 0; i < NumRanges; i++) {
			if (StringArray[26 + i] != "" && StringArray[26 + i] != nullptr) {
				Range[i] = Convert::ToUInt32(StringArray[26 + i], 16);
				// 坐标转换：(r,θ)to(x,y)
				double angle = i * Resolution * Math::PI / 180.0;
				SM_Lidar_->x[i] = Range[i] * Math::Sin(angle);
				SM_Lidar_->y[i] = Range[i] * Math::Cos(angle);
			}
		}
		// 调试输出
		static int scanCount = 0;
		if (++scanCount % 100 == 0) {
			Console::WriteLine("LiDAR - Processed {0} scans", scanCount);
		}
		return SUCCESS;
	}
	catch (Exception^ e) {
		Console::WriteLine("LiDAR processing error: {0}", e->Message);
		return ERR_INVALID_DATA;
	}
	finally {
		Monitor::Exit(SM_Lidar_->lockObject);
	}
}

error_state LiDAR::connect(String^ hostName, int portNumber) 	// Establish TCP connection
{
	Client = gcnew TcpClient(hostName, portNumber);
	Stream = Client->GetStream();
	Client->SendBufferSize = 4096;
	Client->ReceiveBufferSize = 4096;
	Client->SendTimeout = 1000;
	Client->ReceiveTimeout = 1000;
	Client->NoDelay = true;
	rawData = gcnew array<unsigned char>(256);
	ReadData = gcnew array<unsigned char>(4096);
	Console::WriteLine("LiDAR connected to {0}:{1}", hostName, portNumber);
	return SUCCESS;
}

error_state LiDAR::communicate()
{
	String^ ID = gcnew String("5608849\n");
	array<unsigned char>^ SendID;
	array<unsigned char>^ ReadID;
	SendID = gcnew array<unsigned char>(8);
	ReadID = gcnew array<unsigned char>(3);
	SendID = Encoding::ASCII->GetBytes(ID);
	Stream->Write(SendID, 0, SendID->Length);
	Threading::Thread::Sleep(50);
	Byte data;
	array<Byte>^ idBytes = gcnew array<Byte>(3);
	int index = 0;
	String^ idresponseheader;
	Stream->Read(ReadID, 0, ReadID->Length);
	Threading::Thread::Sleep(25);
	return SUCCESS;
}

bool LiDAR::getShutdownFlag()
{
	Monitor::Enter(SM_TM_->lockObject);
	bool shutdown = (bit_LIDAR & SM_TM_->shutdown) != 0;
	Monitor::Exit(SM_TM_->lockObject);
	return shutdown;
}
