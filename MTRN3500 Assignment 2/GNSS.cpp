#include "GNSS.h"

using namespace System;
using namespace System::Threading;
using namespace System::Diagnostics;
using namespace System::Runtime::InteropServices;

GNSS::GNSS(SM_ThreadManagement^ SM_TM, SM_GNSS^ SM_GNSS)
{
    SM_TM_ = SM_TM;
    SM_GNSS_ = SM_GNSS;
    timer = gcnew Stopwatch;
    currentData = new GNSSData(); // 使用指针
    validPacketCount = 0;
    crcErrorCount = 0;
}

GNSS::~GNSS()
{
    if (currentData != nullptr) {
        delete currentData;
        currentData = nullptr;
    }
}

void GNSS::threadFunction()
{
    Console::WriteLine("GNSS thread starting...");
    timer = gcnew Stopwatch;
    SM_TM_->ThreadBarrier->SignalAndWait();
    timer->Start();

    // 连接到GNSS接收器
    error_state connResult = connect(WEEDER_ADDRESS, GNSS_PORT);
    if (connResult != SUCCESS) {
        Console::WriteLine("GNSS connection failed");
        return;
    }

    while (!getShutdownFlag())
    {
        try {
            MonitorHeartbeats();

            error_state commResult = communicate();
            if (commResult == SUCCESS) {
                processSharedMemory();
            }
            else if (commResult == ERR_INVALID_DATA) {
                crcErrorCount++;
            }
            Thread::Sleep(25);
        }
        catch (Exception^ e) {
            Console::WriteLine("GNSS error: {0}", e->Message);
        }
    }

    // 优雅关闭
    if (Stream != nullptr) Stream->Close();
    if (Client != nullptr) Client->Close();
    Console::WriteLine("GNSS thread terminated. Valid: {0}, Errors: {1}",
        validPacketCount, crcErrorCount);
}

error_state GNSS::processSharedMemory()
{
    Monitor::Enter(SM_GNSS_->lockObject);
    try {
        // 更新共享内存
        SM_GNSS_->Height = currentData->altitude;
        SM_GNSS_->Northing = currentData->northing;
        SM_GNSS_->Easting = currentData->easting;

        // 根据任务书要求输出到控制台
        Console::WriteLine("GNSS - Northing: {0:F2}, Easting: {1:F2}, Height: {2:F2}",
                currentData->northing, currentData->easting, currentData->altitude);
    }
    finally {
        Monitor::Exit(SM_GNSS_->lockObject);
    }
    return SUCCESS;
}

error_state GNSS::connect(String^ hostName, int portNumber)
{
    try {
        Client = gcnew TcpClient(hostName, portNumber);
        Stream = Client->GetStream();

        Client->SendBufferSize = 2048;
        Client->ReceiveBufferSize = 2048;
        Client->SendTimeout = 1000;
        Client->ReceiveTimeout = 1000;
        Client->NoDelay = true;
        ReadData = gcnew array<unsigned char>(2048);
        Console::WriteLine("GNSS connected to {0}:{1}", hostName, portNumber);
        return SUCCESS;
    }
    catch (Exception^ e) {
        Console::WriteLine("GNSS connection failed: {0}", e->Message);
        return ERR_CONNECTION;
    }
}

// 通信函数
error_state GNSS::communicate()
{
    if (!Stream->DataAvailable) {
        return ERR_NO_DATA;
    }

    unsigned char* bytePtr = (unsigned char*)currentData;

    // 查找数据包头 0xAA44121C
    unsigned int header = 0;
    while (Stream->DataAvailable && header != 0xAA44121C) {
        int dataByte = Stream->ReadByte();
        if (dataByte == -1) break;
        header = (header << 8) | (unsigned char)dataByte;
    }

    if (header != 0xAA44121C) {
        return ERR_NO_DATA;
    }
    bytePtr[0] = 0xAA;
    bytePtr[1] = 0x44;
    bytePtr[2] = 0x12;
    bytePtr[3] = 0x1C;
    // 读取剩余数据
    int bytesToRead = sizeof(GNSSData) - 4;
    int bytesRead = Stream->Read(ReadData, 0, bytesToRead);

    if (bytesRead != bytesToRead) {
        return ERR_NO_DATA;
    }

    // 复制数据到结构体
    for (int i = 0; i < bytesToRead; i++) {
        bytePtr[4 + i] = ReadData[i];
    }
    // CRC校验
    unsigned int calculatedCRC = CalculateBlockCRC32(sizeof(GNSSData) - 4, bytePtr);
    unsigned int receivedCRC = currentData->CRC;

    // 输出CRC信息（任务书要求）
    Console::WriteLine("CRC - Calculated: {0}, Received: {1}", calculatedCRC, receivedCRC);

    if (calculatedCRC == receivedCRC && calculatedCRC != 0) {
        validPacketCount++;
        return SUCCESS;
    }
    else {
        crcErrorCount++;
        return ERR_INVALID_DATA;
    }
}

error_state GNSS::MonitorHeartbeats()
{
    // 简单定期更新心跳
    if (timer->ElapsedMilliseconds >= HEARTBEAT_INTERVAL) {
        Monitor::Enter(SM_TM_->lockObject);
        SM_TM_->heartbeat |= bit_GNSS;  // 使用统一的命名
        Monitor::Exit(SM_TM_->lockObject);
        timer->Restart();
    }
    return SUCCESS;
}

bool GNSS::getShutdownFlag()
{
    Monitor::Enter(SM_TM_->lockObject);
    bool shutdown = (bit_GNSS & SM_TM_->shutdown) != 0;
    Monitor::Exit(SM_TM_->lockObject);
    return shutdown;
}

// CRC函数保持不变-附录A
unsigned long GNSS::CRC32Value(int i)
{
    int j;
    unsigned long ulCRC;
    ulCRC = i;
    for (j = 8; j > 0; j--) {
        if (ulCRC & 1)
            ulCRC = (ulCRC >> 1) ^ CRC32_POLYNOMIAL;
        else
            ulCRC >>= 1;
    }
    return ulCRC;
}

unsigned long GNSS::CalculateBlockCRC32(unsigned long ulCount, unsigned char* ucbuffer)
{
    unsigned long ulTemp1;
    unsigned long ulTemp2;
    unsigned long ulCRC = 0;
    while (ulCount-- != 0) {
        ulTemp1 = (ulCRC >> 8) & 0x00FFFFFFL;
        ulTemp2 = CRC32Value(((int)ulCRC ^ *ucbuffer++) & 0xff);
        ulCRC = ulTemp1 ^ ulTemp2;
    }
    return ulCRC;
}