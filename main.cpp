#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <MCP23017.h>

#include "ControlSignalGeneration.hpp"
#include "SerialInterface.hpp"
#include "measurement.hpp"

// --- Global Variables --- 
MCP23017 adcExpander(ADC_PGA_GPIO_EXPANDER_ADDR);


// --- Create Tasks Pinned to Relative Cores ---
void createTasks(void)
{
    xTaskCreatePinnedToCore(signalGenerationTask,
                            "SignalGenerationTask",
                            CTRL_VOL_GEN_STCK_SZ,
                            NULL,
                            CTRL_VOL_GEN_PRIO,
                            &CTRL_VOL_GEN_TSK_HNDL,
                            CTRL_VOL_CORE);
#ifdef _TEST_MODE_
    Serial.println("[TASK INIT] Waveform generation tasks started on DAC1 (GPIO25).");
#endif

	xTaskCreatePinnedToCore(serialCommandTask,
							"SerialCommandTask",
							SERIAL_STCK_SZ,
							NULL,
							SERIAL_PRIO,
							&SERIAL_TSK_HNDL,
							SERIAL_CORE);

#ifdef _TEST_MODE_
	Serial.println("[TASK INIT] Serial command task started!");
#endif

	xTaskCreatePinnedToCore(measurementTask,
							"MeasurementTask",
							MEAS_STCK_SZ,
							NULL,
							MEAS_PRIO,
							&MEAS_TSK_HNDL,
							MEAS_CORE);
#ifdef _TEST_MODE_
	Serial.println("[TASK INIT] Measurement task started!");
#endif
}

// --- Initilaize Serial Communication ---
void initializeSPI(void)
{
#ifdef _TEST_MODE_
	Serial.println("[SETUP] SPI initialization started!");
#endif

	Serial.begin(BAUDE_RATE);
	
	pinMode(SCLK, OUTPUT);
	pinMode(MOSI, OUTPUT);
	pinMode(MISO, INPUT);

	SPI.begin(SCLK, MISO, MOSI);   

#ifdef _TEST_MODE_
	Serial.println("[SETUP] SPI initialization ended!");
#endif
}

// --- Initialize I2C communicatoon ---
void initializeI2C(void)
{
#ifdef _TEST_MODE_
	Serial.println("[SETUP] I2C initialization started!");
#endif 

	Wire.begin(SDA, SCL);

#ifdef _TEST_MODE_
	Serial.println("[SETUP] I2C initializaton ended!");
#endif
}
// ************************
// --- Main Setup Logic ---
// ************************ 
void setup() 
{
#ifdef _TEST_MODE_
	Serial.println("[SETUP] Setup started!");
#endif

	// Initialize SPI communication pins
	initializeSPI();
	
	// Initialize I2C communication pins
	initializeI2C();
	
	// Create tasks that will be running on the ESP
	createTasks();

#ifdef _TEST_MODE_
	Serial.println("[SETUP] Setup Ended!");
#endif
}

// --- Default loop ---
void loop() 
{
	// Delete associated task
  	vTaskDelete(nullptr);
}