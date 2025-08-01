#ifndef _MULTIPLEXERS_HPP_
#define _MULTIPLEXERS_HPP_

#include "Arduino.h"
#include "MCP23017.h"
#include "configurations.hpp"

class SignalDemultiplexers
{
    private: 
    uint8_t excitationChannel;
    uint8_t groundChannel;
    MCP23017 multiplexerExpander;
    
    public:
    SignalDemultiplexers() : multiplexerExpander(MCP23017(MULTIPLEXER_GPIO_EXPANDER_ADDR))
    {
        Wire.begin(SDA, SCK);

        multiplexerExpander.init();

        // Set ports as outputs
        multiplexerExpander.portMode(MCP23017Port::A, 0);
        multiplexerExpander.portMode(MCP23017Port::B, 0);

        uint8_t dirA = multiplexerExpander.readRegister(MCP23017Register::IODIR_A);
        uint8_t dirB = multiplexerExpander.readRegister(MCP23017Register::IODIR_B);

        if(dirA != 0x00 || dirB != 0x00)
        {
            currentErrorCode = 203;
            Serial.println("Multiplexer direction setting error!");
        }

        // Reset ports
        multiplexerExpander.writeRegister(MCP23017Register::GPIO_A, 0);  
        multiplexerExpander.writeRegister(MCP23017Register::GPIO_B, 0); 

        excitationChannel = 1;
        groundChannel = 0;
    }

    void setChannels(uint8_t excitationChannelId, uint8_t groundChannelId)
    {
        if(excitationChannelId > 31 || 
           groundChannelId > 31 ||
           excitationChannelId == groundChannelId)
        return;

        excitationChannel = excitationChannelId;
        groundChannel = groundChannelId;

#ifdef _TEST_MODE_
        Serial.printf("Setting exciation channel to: %d!\n", excitationChannel);
        Serial.printf("Setting ground channel to: %d!\n", groundChannel);
#endif
        // Disable multiplexers to avoid shorting channels
        disableMultiplexers();

        // Set the address pins
        uint8_t excitationAddress = excitationChannel % 8;
        uint8_t groundAddress = groundChannel % 8;
        
        uint8_t addresses = ((0x07 & groundChannel) << 4) | (0x07 & excitationAddress);

#ifdef _TEST_MODE_
        Serial.printf("Writing %d to multiplexer GPIO expander A port!\n", addresses);
#endif

        multiplexerExpander.writePort(MCP23017Port::A, addresses);

        uint8_t addressCheck = multiplexerExpander.readPort(MCP23017Port::A);

        if(addressCheck != addresses)
        {
            currentErrorCode = 201;
            Serial.println("Multiplexer address error setting failed!");
        }
            
        // Enable multiplexers
        uint8_t excitationEnablePin = excitationChannel / 4;
        uint8_t groundEnablePin = groundChannel / 4 + 4;

        uint8_t enablePins = 0x00;

        bitSet(enablePins, excitationEnablePin);
        bitSet(enablePins, groundEnablePin);

#ifdef _TEST_MODE_
        Serial.printf("Excitation enable pin: %d \n Ground enable pin: %d\n", excitationEnablePin, groundEnablePin);
        Serial.printf("Writing %d to multiplexer GPIO expander B port!\n", enablePins);
#endif
        multiplexerExpander.writePort(MCP23017Port::B, enablePins);

        uint8_t enableCheck = multiplexerExpander.readPort(MCP23017Port::B);

        if(enableCheck != enablePins)
        {
            currentErrorCode = 202;
            Serial.printf("Multiplexer enable pin setting failed! Enable value: %d\n", enableCheck);
        }
    }

    private:
    void disableMultiplexers(void)
    {
        multiplexerExpander.writePort(MCP23017Port::B, 0x00);
        uint8_t check = multiplexerExpander.readPort(MCP23017Port::B);

        if(check != 0x00)
            Serial.println("Couldn't disable multiplexers!");
    }
};

#endif /*_MULTIPLEXERS_HPP_*/