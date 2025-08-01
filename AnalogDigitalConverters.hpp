#ifndef _ANALOGDIGITALCONVERTERS_HPP_
#define _ANALOGDIGITALCONVERTERS_HPP_

#include "Arduino.h"
#include "MCP23017.h"
#include "SPI.h"
#include "configurations.hpp"
#include "ads127l18.h"

class AnalogDigitalConverters
{
    private:
    MCP23017 adcExpander;
    double currentData[32];
    SPISettings spiSettings;

    public:
    AnalogDigitalConverters() : adcExpander(MCP23017(ADC_PGA_GPIO_EXPANDER_ADDR)), spiSettings(SPISettings(2000000, MSBFIRST, SPI_MODE1))
    {
        adcExpander.init();

        // Set ports as inputs(1) / outputs (0)
        adcExpander.portMode(MCP23017Port::A, 0b10000000);
        adcExpander.portMode(MCP23017Port::B, 0x00);

        // Reset ports
        adcExpander.writeRegister(MCP23017Register::GPIO_A, 0x00);  
        adcExpander.writeRegister(MCP23017Register::GPIO_B, 0x00); 

        // Pull Start pin low and /Resetn high for full SPI operation
        adcExpander.writePort(MCP23017Port::B, 0b00111100);
    }
    private:


    void resetAllADCHW(void)
    {
        adcExpander.writePort(MCP23017Port::B, 0b00000000);

        if(adcExpander.readPort(MCP23017Port::B) != 0x00)
        {
            currentErrorCode = 31;
            Serial.println("ADC reset error occured!");
        }
    }

    void startAllADCHW(void)
    {
        adcExpander.writePort(MCP23017Port::B, 0b00111110);

        if(adcExpander.readPort(MCP23017Port::B) != 0b00111110)
        {
            currentErrorCode = 32;
            Serial.println("ADC start error occured!");
        }
    }

    void pullADCCSDown(uint8_t adcId)
    {
        uint8_t currentSate = adcExpander.readPort(MCP23017Port::A);

        switch(adcId)
        {
            case 1: 
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11110111);
                break;
            case 2:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111011);
                break;
            case 3:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111101);
                break;
            case 4:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111110);
                break;
            default: break;
        }
    }

    void releaseADCCS(uint8_t adcId)
    {
        uint8_t currentSate = adcExpander.readPort(MCP23017Port::A);

        switch(adcId)
        {
            case 1: 
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11110111);
                break;
            case 2:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111011);
                break;
            case 3:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111101);
                break;
            case 4:
                adcExpander.writePort(MCP23017Port::A, currentSate & 0b11111110);
                break;
            default: break;
        }
    }

    void writeRegister(uint8_t regAddress, uint8_t value, uint8_t adcId)
    {
        SPI.beginTransaction(spiSettings);

        pullADCCSDown(adcId);

        uint8_t resp1 = SPI.transfer(0x80 + (regAddress & 0b00111111));
        uint8_t status = SPI.transfer(value);

        releaseADCCS(adcId);

        SPI.endTransaction();

        if(status & STATUS_REG_ADDR_ERR_MASK)
        {
            currentErrorCode = 33;
            Serial.printf("Register address error during write register operation! Reg addres: %d\n", regAddress);
        }
    }

    uint8_t readRegister(uint8_t regAddress, uint8_t adcId)
    {
        SPI.beginTransaction(spiSettings);

        pullADCCSDown(adcId);

        uint8_t resp = SPI.transfer(0x00 + (regAddress & 0b00111111));
        uint8_t dontCare = SPI.transfer(0x00);

        releaseADCCS(adcId);

        SPI.endTransaction();

        return resp;
    }

    void reset(uint8_t adcId)
    {
        writeRegister(CONTROL_REG_ADDRESS, 0b01011000, adcId);
    }

    void getStatus(uint8_t adcId)
    {
        uint8_t status = readRegister(STATUS_REG_ADDRESS, adcId);
        status &= 0b0111111;

        if(status != 0x00)
        {
            Serial.printf("Error in ADC: %d. Status: %d\n", adcId, status);
        }

        if(status & STATUS_REG_SCLK_ERR_MASK)
        {
            currentErrorCode = 313;
            Serial.println("SCLK count errro occured in ADC.");
        }
        else if (status & STATUS_REG_ADDR_ERR_MASK)
        {
            currentErrorCode = 312;
            Serial.println("SPI register address errror in ADC.");
        }
        else if (status & STATUS_REG_ADC_ERR_MASK)
        {
            currentErrorCode = 311;
            Serial.println("ADC internal error. Reset adc!");
        }
        else if (status & STATUS_REG_SPI_ERR_MASK)
        {
            currentErrorCode = 310;
            Serial.println("Register map error in ADC!");
        }
        else if (status & STATUS_REG_POR_FLAG_MASK)
        {
            currentErrorCode = 308;
            Serial.println("Power on brown out in ADC. Reset adc!");
        }
        else if(status & STATUS_REG_ALV_FLAG_MASK)
        {
            currentErrorCode = 307;
            Serial.println("Analog supply low-voltage in ADC. Check hardware or reset adc!");
        }
    }

    void getDeviceId(uint8_t adcId)
    {
        uint8_t deviceId = readRegister(DEV_ID_REG_ADDRESS, adcId);

        if(deviceId != 0b00000110)
        {
            currentErrorCode = 36;
            Serial.printf("ADC device id error. Should be 0b00000110. Current:%d \n", deviceId); 
        }
    }

    void configADCChannels(uint8_t adcId, uint8_t inpRange = 0, uint8_t exRange = 0, uint8_t bufn = 0, uint8_t bufp = 0,
                           uint8_t pwdn = 0, uint8_t filter = CH0_CFG2_REG_CH0_FLTR_0)
    {
        if(inpRange > 1 || exRange > 1 || bufn > 1 || bufp > 1)
        {
            currentErrorCode = 314;
            Serial.println("Invalid channel configuration bits!");
        }

        // --- Config 1 ---
        uint8_t config1 = inpRange << 1 | exRange << 1 | bufn << 1 | bufp << 1;

        // Write config1 for all channels
        writeRegister(CH0_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH1_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH2_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH3_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH4_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH5_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH6_CFG1_REG_ADDRESS, config1, adcId);
        writeRegister(CH7_CFG1_REG_ADDRESS, config1, adcId);

        // --- Config 2 ---
        uint8_t config2 = pwdn << 5 | filter;

        writeRegister(CH0_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH1_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH2_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH3_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH4_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH5_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH6_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH7_CFG2_REG_ADDRESS, config2, adcId);
    }

    void startConversion(uint8_t adcId)
    {
        uint8_t command = CONTROL_REG_START_1 | CONTROL_REG_STOP_0;
        writeRegister(CONTROL_REG_ADDRESS, command, adcId);
    }

    void stopConversion(uint8_t adcId)
    {
        uint8_t command = CONTROL_REG_START_0 | CONTROL_REG_STOP_1;
        writeRegister(CONTROL_REG_ADDRESS, command, adcId);
    }   


    public:

    double* readDataRegisters()
    {

    }

    
};



#endif /*_ANALOGDIGITALCONVERTERS_HPP_*/