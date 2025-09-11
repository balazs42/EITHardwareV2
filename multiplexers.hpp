#ifndef _MULTIPLEXERS_HPP_
#define _MULTIPLEXERS_HPP_

#include "Arduino.h"
#include "MCP23017.h"
#include "configurations.hpp"

namespace ADG1408Multiplexers
{
    /// @brief SignalDemultiplexers object can be used to address the ADG1408 multiplexers which 
    /// demultiplex the excitation signals to the electrodes.
    class SignalDemultiplexers
    {
        private: 
        uint8_t excitationChannel;      // The excitation channel which will serve as the source to the field.
        uint8_t groundChannel;          // The ground channel which will serve as the sink to the field.
        MCP23017 multiplexerExpander;   // GPIO Expander instance, which is used to address the multiplexers.
        
        public:
        SignalDemultiplexers() : multiplexerExpander(MCP23017(MULTIPLEXER_GPIO_EXPANDER_ADDR))
        {
            // Initialize I2C communication
            Wire.begin(SDA, SCK);

            // Initialize GPIO Expander instance
            multiplexerExpander.init();

            // Set ports as outputs
            multiplexerExpander.portMode(MCP23017Port::A, 0);
            multiplexerExpander.portMode(MCP23017Port::B, 0);

            // Check the directions of the A and B ports
            uint8_t dirA = multiplexerExpander.readRegister(MCP23017Register::IODIR_A);
            uint8_t dirB = multiplexerExpander.readRegister(MCP23017Register::IODIR_B);

            if(dirA != 0x00 || dirB != 0x00)
            {
                currentErrorCode = 203;
                Serial.println("[MUX] Multiplexer direction setting error!");
            }

            // Reset ports
            multiplexerExpander.writeRegister(MCP23017Register::GPIO_A, 0);  
            multiplexerExpander.writeRegister(MCP23017Register::GPIO_B, 0); 

            // Default setting to excitation channels
            excitationChannel = 1;
            groundChannel = 0;
        }

        private: 

        /// @brief Disables the multiplexers, by resetting the EN pins on all multiplexers.
        void disableMultiplexers(void)
        {
            multiplexerExpander.writePort(MCP23017Port::B, 0x00);
            uint8_t check = multiplexerExpander.readPort(MCP23017Port::B);

            if(check != 0x00)
                Serial.println("[MUX] Couldn't disable multiplexers!");
        }

        public:
        
        /// @brief Sets the excitation channels to the ADG1408 multiplexers via the GPIO expander.
        /// Multiplexers 1-4 are used for source injection 5-8 are used for sink selection.
        /// First the function calculates what address pin values should be used, and then enables
        /// the approrpiate multiplexers for both source and sink electrodes.
        /// @param excitationChannelId The channel id which to use as the source to the field.
        /// @param groundChannelId The channel id which to use as the sink to the field.
        void setChannels(uint8_t excitationChannelId, uint8_t groundChannelId)
        {
            // Check if the channel ids are in range 
            if(excitationChannelId > 31 || 
            groundChannelId > 31 ||
            excitationChannelId == groundChannelId)
            {
                currentErrorCode = 204;
                Serial.println("[MUX] Multiplexer excitation setting out of range!");
                return;
            }

            excitationChannel = excitationChannelId;
            groundChannel = groundChannelId;

    #ifdef _TEST_MODE_
            Serial.printf("[MUX] Setting exciation channel to: %d!\n", excitationChannel);
            Serial.printf("[MUX] Setting ground channel to: %d!\n", groundChannel);
    #endif
            // Disable multiplexers to avoid shorting channels
            disableMultiplexers();

            // Set the address pins
            uint8_t excitationAddress = excitationChannel % NUM_MULTIPLEXERS;
            uint8_t groundAddress = groundChannel % NUM_MULTIPLEXERS;
            
            // Addresses are specified on the A port of the GPIO expander as follows:
            // [NC | GND_A2 | GND_A1 | GND_A0 | NC | I_A2 | I_A1 | I_A0]
            // Bits[0:2] are the excitation source addresses 
            // Bits [4:6] are the excitation sind addresses  
            uint8_t addresses = (0x70 & (groundChannel << 4)) | // Upper nibble of the byte (00000111 & groundChannel) << 4
                                (0x07 & excitationAddress);    // Lower nibble of the byte

    #ifdef _TEST_MODE_
            Serial.printf("[MUX] Writing %d to multiplexer GPIO expander A port!\n", addresses);
    #endif

            // Write the addresses first so we avoid shorting excitation 
            multiplexerExpander.writePort(MCP23017Port::A, addresses);

            // Check the write operation
            uint8_t addressCheck = multiplexerExpander.readPort(MCP23017Port::A);

            if(addressCheck != addresses)
            {
                currentErrorCode = 201;
                Serial.println("[MUX] Multiplexer address error setting failed!");
            }
                
            // Enable multiplexers
            uint8_t excitationEnablePin = excitationChannel / 4;
            uint8_t groundEnablePin = groundChannel / 4 + 4;

            // Enable pins are specified on the B port of the GPIO expander as follows:
            // [EN8 | EN7 | EN6 | EN5 | EN4 | EN3 | EN2 | EN1 | EN0]
            uint8_t enablePins = 0x00;

            // Set the appropriate bits to enable the excitation 
            bitSet(enablePins, excitationEnablePin);
            bitSet(enablePins, groundEnablePin);

    #ifdef _TEST_MODE_
            Serial.printf("[MUX] Excitation enable pin: %d \n Ground enable pin: %d\n", excitationEnablePin, groundEnablePin);
            Serial.printf("[MUX] Writing %d to multiplexer GPIO expander B port!\n", enablePins);
    #endif

            // Write to the B port will enable to multiplexers
            multiplexerExpander.writePort(MCP23017Port::B, enablePins);

            // Check if the write operation succedded
            uint8_t enableCheck = multiplexerExpander.readPort(MCP23017Port::B);

            if(enableCheck != enablePins)
            {
                currentErrorCode = 202;
                Serial.printf("[MUX] Multiplexer enable pin setting failed! Enable value: %d\n", enableCheck);
            }
        }
    };
}


#endif /*_MULTIPLEXERS_HPP_*/