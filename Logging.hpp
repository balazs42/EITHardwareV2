#include "Arduino.h"

namespace Logging
{
    static void Log(String source, String& log){Serial.print(source + " "); Serial.println(log);}
    static void LogMultiplexer(String& log){Log("[MUX]", log);}
    static void LogADC(String& log) {Log("[ADC]", log);}

    static void LogError(String source, String& log) {Serial.print(source); Serial.print("[Error] "); Serial.println(log);}
    static void LogWarning(String source, String& log) {Serial.print(source); Serial.print("[Warning] "); Serial.println(log);}
}