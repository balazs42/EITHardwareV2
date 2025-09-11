#ifndef _CONFIGURATIONS_HPP_
#define _CONFIGURATIONS_HPP_

#include "Arduino.h"
#include "map"

#define _TEST_MODE_
//#define _RELEASE_MODE_

//#define _WITH_AD127L18_
#define _WITH_AD7768_

#define NUM_ELECTRODES 16
#define NUM_MULTIPLEXERS 8

// ----------------------------------------
// --- GPIO Expander Addresses and Pins ---
// ----------------------------------------
#define MULTIPLEXER_GPIO_EXPANDER_ADDR 0x26
#define ADC_PGA_GPIO_EXPANDER_ADDR 0x20

// -----------------------
// --- SPI Definitions ---
// -----------------------
#define SCLK 18                     // SCLK signal pin for SPI
#define MISO 19                     // MISO signal pin for SPI
#define MOSI 23                     // MOSI signal pin for SPI

#define SENSE_CS_PIN 5              // Chip Select pin for Current Sense ADC

// -----------------------
// --- I2C Definitions ---
// -----------------------
#define SDA 21                      // I2C SDA Pin
#define SCL 22                      // I2C SCL Pin

// --- Core Definitions for Tasks ---
#define CTRL_VOL_CORE 0
#define SENSE_CORE 0
#define SERIAL_CORE 0
#define MEAS_CORE 1

// --- Priority Definitions for Tasks ---
#define CTRL_VOL_GEN_PRIO 1
#define SENSE_PRIO 2
#define SERIAL_PRIO 5

#define MEAS_PRIO 1

// --- Stack Size Definitions for Tasks ---
#define CTRL_VOL_GEN_STCK_SZ 1024*3
#define SENSE_STCK_SZ 1024*4
#define SERIAL_STCK_SZ 1024*4
#define MEAS_STCK_SZ 1024*6

// --- Task handles, so we can run/halt tasks ---
static TaskHandle_t CTRL_VOL_GEN_TSK_HNDL = new TaskHandle_t();
static TaskHandle_t SENSE_TSK_HNDL = new TaskHandle_t();
static TaskHandle_t SERIAL_TSK_HNDL = new TaskHandle_t();
static TaskHandle_t MEAS_TSK_HNDL = new TaskHandle_t();

static SemaphoreHandle_t ADC_SEMAPHORE = xSemaphoreCreateMutex();

// Pins for ADS127L18 interface
#define I2S_ADC_PORT        I2S_NUM_1  // I2S1 for ADC input
#define ADC_SAMPLE_RATE 2000

#define PIN_I2S_BCK    27    // DCLK from ADC -> ESP32 BCK
#define PIN_I2S_WS     33    // FSYNC from ADC -> ESP32 WS (word select)
#define PIN_I2S_DI     34    // DOUT from ADC -> ESP32 data-in

#define ADC1_START_PIN 17
#define ADC2_START_PIN 16
#define ADC3_START_PIN 15
#define ADC4_START_PIN 14

// --- Error Handling ---
static uint16_t currentErrorCode = 0;

static const std::map<uint16_t, String> errorCodes =
{
    {0, "No error detected!"},
    {10, "Unknown error occured!"},

    // --- Multiplexer Circuit Related Errors ---
    {200, "Multiplexer errror occured!"},
    {201, "Multiplexer address setting error!"},
    {202, "Multiplexer enabple pin setting error!"},
    {203, "Multiplexer direction setting error!"},
    {204, "Multiplexer excitation setting out of range!"},

    // --- ADC Related Errors ---
    {300, "ADC error occured!"},
    {301, "ADC reset error occured!"},
    {302, "ADC start error occured!"},
    {303, "ADC invalid register address!"},
    {305, "No electrode or ADC overdrive detected!"},
    {306, "ADC Device id error!"},
    {307, "ADC Analog supply low-voltage!"},
    {308, "ADC Power on reset set."},
    {309, "ADC SPI CRC error."},
    {310, "ADC Register map error."},
    {311, "ADC internal error."},
    {312, "ADC register address error."},
    {313, "ADC SCLK count error."},
    {314, "ADC invalid channel configuration."},
    {315, "ADC status enable failed."},
    {316, "ADC Resolution setting failed!"},
    {317, "ADC Oscillator mode setting failed!"},
    {318, "ADC clock divider setting failed!"},
    {319, "ADC DCLK divider setting failed!"},
    {320, "ADC invalid clock divider value."},
    {321, "ADC invalid DCLK divider value."},
    {322, "ADC daisy chain setting failed!"},
    {323, "ADC Speed mode setting failed!"},
    {324, "ADC Speed mode value error."},
    {325, "ADC Start mode setting failed!"},
    {3260, "ADC Over sampling Ratio (OSR) CH0 setting failed!"},
    {3261, "ADC Over sampling Ratio (OSR) CH1 setting failed!"},
    {3262, "ADC Over sampling Ratio (OSR) CH2 setting failed!"},
    {3263, "ADC Over sampling Ratio (OSR) CH3 setting failed!"},
    {3264, "ADC Over sampling Ratio (OSR) CH4 setting failed!"},
    {3265, "ADC Over sampling Ratio (OSR) CH5 setting failed!"},
    {3266, "ADC Over sampling Ratio (OSR) CH6 setting failed!"},
    {3267, "ADC Over sampling Ratio (OSR) CH7 setting failed!"},
    {327, "ADC general config3 configuration failed!"},
    {328, "ADC Data port configuration failed!"},

    // --- Current Sense Related Errors ---
    {400, "Current sense error occured!"},

    // --- Serial Command Task Related Errors ---
    {50, "Serial command errror occured!"}
};

// --- Baude Rate ---
static uint32_t BAUDE_RATE = 115200;

// --- Voltage Generator Frequency ---
// This determines the frequency of the excitation current
//
// 4.0f:       540 Hz
// 8.0f:       1.04kHz
// 16.0f:      2.08kHz
// 50.0f:      6.5kHz
// 77.0f:      10 kHz
// 100.0f:     12.97kHz
// 140.0f:     20 kHz
// 200.0f:     25.94kHz
// 500.0f:     64.85kHz
static float FREQENCY_STEP = 8.0f;

#endif /*_CONFIGURATIONS_HPP_*/