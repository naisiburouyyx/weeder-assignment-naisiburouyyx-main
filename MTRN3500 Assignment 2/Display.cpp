#include "Display.h"

const int DISPLAY_PORT = 28000;
const int HEARTBEAT_INTERVAL = 100;
const int FRAME_RATE = 20; // 20Hz刷新率

Display::Display(SM_ThreadManagement^ SM_TM, SM_Lidar^ SM_Lidar, SM_GNSS^ SM_GNSS)
{
    SM_TM_ = SM_TM;
    SM_Lidar_ = SM_Lidar;  // 统一命名
    SM_GNSS_ = SM_GNSS;
    timer = gcnew Stopwatch;
    frameCount = 0;
}

error_state Display::processSharedMemory()
{
    return SUCCESS;
}

void Display::threadFunction()
{
    Console::WriteLine("Display thread starting...");
    timer = gcnew Stopwatch;
    SM_TM_->ThreadBarrier->SignalAndWait();
    timer->Start();
    // 连接到MATLAB显示引擎
    error_state connResult = connect(DISPLAY_ADDRESS, DISPLAY_PORT);
    if (connResult != SUCCESS) {
        Console::WriteLine("Display failed to connect to MATLAB");
        return;
    }

    while (!getShutdownFlag())
    {
        try {
            MonitorHeartbeats();
            communicate();  // 主要的通信逻辑在这里
            Thread::Sleep(1000 / FRAME_RATE);  // 控制帧率
        }
        catch (Exception^ e) {
            Console::WriteLine("Display error: {0}", e->Message);
        }
    }
    // 优雅关闭
    if (Stream != nullptr) Stream->Close();
    if (Client != nullptr) Client->Close();
    Console::WriteLine("Display thread terminated. Frames sent: {0}", frameCount);
}

error_state Display::communicate()
{
    if (Stream == nullptr || !Stream->CanWrite) {
        return ERR_CONNECTION;
    }
    // 准备LiDAR数据（x,y）
    array<double>^ xData = SM_Lidar_->x;
    array<double>^ yData = SM_Lidar_->y;
    return sendToMatlab(xData, yData);
}

error_state Display::sendToMatlab(array<double>^ xData, array<double>^ yData)
{
    try {
        // 序列化X数据
        array<Byte>^ dataX = gcnew array<Byte>(xData->Length * sizeof(double));
        Buffer::BlockCopy(xData, 0, dataX, 0, dataX->Length);
        // 序列化Y数据  
        array<Byte>^ dataY = gcnew array<Byte>(yData->Length * sizeof(double));
        Buffer::BlockCopy(yData, 0, dataY, 0, dataY->Length);
        // 先X后Y
        Stream->Write(dataX, 0, dataX->Length);
        Thread::Sleep(5);  // 短暂间隔
        Stream->Write(dataY, 0, dataY->Length);

        frameCount++;
        if (frameCount % 100 == 0) {
            Console::WriteLine("Display: Sent {0} frames to MATLAB", frameCount);
        }
        return SUCCESS;
    }
    catch (Exception^ e) {
        Console::WriteLine("Display send error: {0}", e->Message);
        return ERR_CONNECTION;
    }
}

error_state Display::connect(String^ hostName, int portNumber)
{
    try {
        Client = gcnew TcpClient(hostName, portNumber);
        Stream = Client->GetStream();

        // 优化网络设置
        Client->SendBufferSize = 2048;  
        Client->ReceiveBufferSize = 1024;
        Client->SendTimeout = 1000;
        Client->ReceiveTimeout = 1000;
        Client->NoDelay = true;  

        Console::WriteLine("Display connected to {0}:{1}", hostName, portNumber);
        return SUCCESS;
    }
    catch (Exception^ e) {
        Console::WriteLine("Display connection failed: {0}", e->Message);
        return ERR_CONNECTION;
    }
}

error_state Display::MonitorHeartbeats()
{
    // 简单定期更新心跳
    if (timer->ElapsedMilliseconds >= HEARTBEAT_INTERVAL) {
        Monitor::Enter(SM_TM_->lockObject);
        SM_TM_->heartbeat |= bit_DISPLAY;
        Monitor::Exit(SM_TM_->lockObject);
        timer->Restart();
    }
    return SUCCESS;
}

bool Display::getShutdownFlag()
{
    Monitor::Enter(SM_TM_->lockObject);
    bool stop = (bit_DISPLAY & SM_TM_->shutdown) != 0;
    Monitor::Exit(SM_TM_->lockObject);
    return stop;
}