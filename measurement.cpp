#include "measurement.hpp"

void measurementTask(void* pvParam)
{
    SignalDemultiplexers multiplexers = SignalDemultiplexers();
    AnalogDigitalConverters adcs = AnalogDigitalConverters();
    multiplexers.setChannels(0, 1);

    while(1)
    {
        vTaskDelay(1000 / portTICK_RATE_MS);
    }
}