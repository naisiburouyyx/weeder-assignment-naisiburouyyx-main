#pragma once
#include "NetworkedModule.h"

#define CRC32_POLYNOMIAL 0xEDB88320L
constexpr int GNSS_PORT = 24000;
constexpr unsigned int GNSS_HEADER = 0xAA44121C;
constexpr int HEARTBEAT_INTERVAL = 100;

#pragma pack(push, 4)
struct GNSSData
{
    unsigned int header;           // 4字节 - 0xAA44121C
    unsigned char reserved1[40];   // 40字节
    double northing;               // 8字节 - 北向坐标
    double easting;                // 8字节 - 东向坐标  
    double altitude;               // 8字节 - 海拔高度
    unsigned char reserved2[40];   // 40字节
    unsigned int CRC;         // 4字节 - CRC校验
};
#pragma pack(pop,4)

ref class GNSS : public NetworkedModule {
public:
    GNSS(SM_ThreadManagement^ SM_TM, SM_GNSS^ SM_GNSS);

    void threadFunction() override;
    bool getShutdownFlag() override;
    error_state processSharedMemory() override;
    // 网络通信接口
    error_state connect(String^ hostName, int portNumber) override;
    error_state communicate() override;
    // 辅助方法
    error_state MonitorHeartbeats(); 
    // CRC校验函数
    unsigned long CRC32Value(int i);
    unsigned long CalculateBlockCRC32(unsigned long ulCount, unsigned char* ucbuffer);

    ~GNSS();

private:
    SM_GNSS^ SM_GNSS_;        // 统一命名
    Stopwatch^ timer;
    GNSSData* currentData;           // 当前数据包
    int validPacketCount;
    int crcErrorCount;
};
