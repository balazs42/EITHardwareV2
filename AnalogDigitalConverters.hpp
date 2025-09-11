#ifndef _ANALOGDIGITALCONVERTERS_HPP_ 
#define _ANALOGDIGITALCONVERTERS_HPP_

#include "configurations.hpp"
#include "MCP23017.h"
#include "SPI.h"
#include "driver/i2s.h"
#include "ads127l18.h"

#ifdef _WITH_AD127L18_

using namespace std;

/// @brief This class provides high level funcitons which do the low-level handling of the ADC peripherials
class AnalogDigitalConverters
{
    private:
    MCP23017 adcExpander;   // GPIO expander instance for /CSx and Start, /RESETx handling
    SPISettings spiSettings;// SPI settings instance for SPI programming of the ADCs, should be MODE1!
    uint8_t adc_buf[1024];   // buffer to hold a few frames (240 bytes = 10 frames of 8ch*24bit, for example)
    size_t bytes_read;      
    int32_t samples[80];
    uint8_t samplesCounter;
    const double vref = 4.096;
    const uint8_t usedAdcNum = 2;
    bool statusEnabled = false;
    bool scaleFs25Percent = false;

    // --- ADC I²S state ---
    i2s_port_t adc_i2s_port_  = I2S_NUM_1;   // separate from your DAC port
    gpio_num_t pin_bck_       = GPIO_NUM_NC;
    gpio_num_t pin_ws_        = GPIO_NUM_NC;
    gpio_num_t pin_din_       = GPIO_NUM_NC;
    bool       left_justified_= true;        // ADS often outputs 24 MSBs @ [31:8]
    double     vref_volts_    = 2.5;         // adjust to your reference / FS
    int        words_per_frame_= 1;          // bump if TDM/daisy adds more words
    bool       adc_i2s_installed_ = false;

    public:
    AnalogDigitalConverters(uint8_t dummy) : adcExpander(MCP23017(ADC_PGA_GPIO_EXPANDER_ADDR)), spiSettings(SPISettings(2000000, MSBFIRST, SPI_MODE1))
    {
        memset(adc_buf, 0, sizeof(adc_buf));

        /// --- SPI programming initialization for the ADCs ---
        adcExpander.init();

        // Set ports as inputs(1) / outputs (0)
        adcExpander.portMode(MCP23017Port::A, 0b00000000);
        adcExpander.portMode(MCP23017Port::B, 0b10000000);

        // Reset ports
        adcExpander.writeRegister(MCP23017Register::GPIO_A, 0x00);  
        adcExpander.writeRegister(MCP23017Register::GPIO_B, 0x00); 

        // Pull Start pin low and /Resetn high for full SPI operation
        adcExpander.writePort(MCP23017Port::B, 0b00111100);

         /// --- Data Readout Initialization for the ADCs via I2S ---
        setVrefVolts(2.5);               // or your effective FS volts
        setDataJustificationLeft(true);  // ADS data often left-justified in 32-bit slot
        setWordsPerFrame(1);             // bump if you pack multiple words per FSYNC

        // Point to your ADC data-port pins: DCLK->BCK, FSYNC->WS, DOUT->DIN
        initAdcI2sRx((gpio_num_t)26, (gpio_num_t)25, (gpio_num_t)27, I2S_NUM_1);
    }

    /// @brief Constructor for the ADCs. Creates the gpio expander instance which is used to control the /CSx lines and hw Start and /Resetx pins.
    /// Also creates the SPI instance in MODE 1 (suggestded by datasheet) which is used for the SPI programming of the ADCs.
    AnalogDigitalConverters() : adcExpander(MCP23017(ADC_PGA_GPIO_EXPANDER_ADDR)), spiSettings(SPISettings(2000000, MSBFIRST, SPI_MODE1)), samplesCounter(0)
    {
        for(int i = 0; i < 1024; i++)
            adc_buf[i] = 0;

        memset(adc_buf, 0, sizeof(adc_buf));

        /// --- SPI programming initialization for the ADCs ---
        adcExpander.init();

        // Set ports as inputs(1) / outputs (0)
        adcExpander.portMode(MCP23017Port::A, 0b0000000);
        adcExpander.portMode(MCP23017Port::B, 0b0000000);

        // Reset ports
        adcExpander.writeRegister(MCP23017Register::GPIO_A, 0x00);  
        adcExpander.writeRegister(MCP23017Register::GPIO_B, 0x00); 

        // Pull Start pin low and /Resetn high for full SPI operation
        adcExpander.writePort(MCP23017Port::B, 0b00111100);

        // SPI register write setups for all adcs
        for(int i = 1; i < usedAdcNum + 1; i++)
        {
            // Device ID check 
            getDeviceId(i);

            // Configure channels
            // adcId 
            // Input range selection: 0: 1x, 1: 2x 
            // Extended input range selection: 0: 1x, 1: 1.25x
            // Negative buffer enable: 0: disable, 1: enable
            // Positive buffer enable: 0: disable, 1: enable
            // Power down selection: 0: active, 1: disabled
            // Filter selection: Specifies wideband or sync filter.
            configADCChannels(i, 
                              0, 
                              scaleFs25Percent ? 1 : 0, 
                              1,
                              1,
                              0,
                              CH0_CFG2_REG_CH0_FLTR_1);

            // Configure general config3 register
            // adcId 
            // Digital output drive selection: 0: full-power, 1: half-power
            // Data: 0: 24 bit resolution, 1: 16 bit resolution
            // CLK cnt enable: 0: disable, 1: enable
            // SPI status enable: 0: disable, 1: enable
            // SPI Address enable: 0: disable, 1: enable
            // SCLK cnt enable: 0: disable, 1: enable
            // SPI CRC enable: 0: disable, 1: enable
            // REG CRC enable: 0: disable, 1: enable
            config3ADC(i, 0, 0, 0, 0, 0, 0, 0, 0);

            // Configure data port of the adc
            // adcid
            // Data port CRC byte enable. 0 -disabled, 1 - enabled
            // Data port status byte enable. 0 - disabled, 1 - enabled
            // ---------------------------------
            // Data port time division multiplexing (TDM) configuration:
            // 0b = One data lane
            // 01b = One (ADS127L14) / two data lanes (ADS127L18)
            // 10b = Two (ADS127L14) / four data lanes (ADS127L18)
            // 11b = Four (ADS127L14) / eight data lanes (ADS127L18)
            // ---------------------------------
            // Data port daisy-chain mode. 
            configureDataPort(i, 0, 0, DP_CFG1_REG_DP_TDM_0, 0);

            // Set SPI controlled start mode
            setStartMode(i, true);
            
            // Set conversion resolution
            set24BitResolution(i);

            // Set external 32.7688 MHz oscillator mode
            setOscillatorMode(i, false);

            // Set oscillator divider and DCLK divider to f_{clk} / 1
            setOscillatorDividers(i, CLK_CFG_REG_CLK_DIV_0, DP_CFG2_REG_DCLK_DIV_0);

            // Set speed mode to high speed mode
            setSpeedMode(i, GEN_CFG2_REG_SPEED_MODE_2);

            // Set Over Sampling Ratio (OSR) for all channels. 32 is default
            setOverSamplingRatio(i, 32);

            // Status check
            getStatus(i);
        }

        // Set ADC #2 and #4 as daisy chained devices
        setDaisyChaing(2);

        if(usedAdcNum == 4)
            setDaisyChaing(4);

        /// --- Data Readout Initialization for the ADCs via I2S ---
        setVrefVolts(2.5);               // or your effective FS volts
        setDataJustificationLeft(true);  // ADS data often left-justified in 32-bit slot
        setWordsPerFrame(1);             // bump if you pack multiple words per FSYNC

        // Point to your ADC data-port pins: DCLK->BCK, FSYNC->WS, DOUT->DIN
        initAdcI2sRx((gpio_num_t)26, (gpio_num_t)25, (gpio_num_t)27, I2S_NUM_1);
    }
    public:
    bool initAdcI2sRx(gpio_num_t bck, gpio_num_t ws, gpio_num_t din, i2s_port_t port)
    {
        pin_bck_ = bck; pin_ws_ = ws; pin_din_ = din; adc_i2s_port_ = port;

        // Install driver only once for this port
        if (!adc_i2s_installed_) 
        {
            i2s_config_t cfg{};
            cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_RX);
            cfg.sample_rate = 48000; // ignored in SLAVE but must be non-zero
            cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT; // 32-bit words in DMA
            cfg.channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT; // single slot; we parse manually
            cfg.communication_format = I2S_COMM_FORMAT_STAND_MSB; // MSB-first standard
            cfg.intr_alloc_flags = 0;
            cfg.dma_buf_count = 8;
            cfg.dma_buf_len   = 256; // words per buffer
            cfg.use_apll = false;
        #if ESP_IDF_VERSION_MAJOR >= 5
            cfg.mclk_multiple = I2S_MCLK_MULTIPLE_DEFAULT;
            cfg.fixed_mclk = 0;
        #endif
            if (i2s_driver_install(adc_i2s_port_, &cfg, 0, nullptr) != ESP_OK) return false;
            adc_i2s_installed_ = true;
        }

        i2s_pin_config_t pins{};
        pins.bck_io_num   = pin_bck_;
        pins.ws_io_num    = pin_ws_;
        pins.data_out_num = I2S_PIN_NO_CHANGE; // RX only
        pins.data_in_num  = pin_din_;
    #if ESP_IDF_VERSION_MAJOR >= 4
        pins.mck_io_num   = I2S_PIN_NO_CHANGE;
    #endif
        if (i2s_set_pin(adc_i2s_port_, &pins) != ESP_OK) return false;

        // In SLAVE mode, WS/BCK are driven by the ADC; no further clocking setup.
        return true;
    }

    int32_t i2s32_to_int24(int32_t w)
    {
        if (left_justified_) 
            // [31:8] valid 24-bit two’s complement; arithmetic right shift keeps sign
            return (w >> 8);
        else 
        {
            // right-justified 24-bit in [23:0]
            int32_t s = (w & 0x00FFFFFF);
            if (s & 0x00800000) s |= 0xFF000000; // sign-extend
            return s;
        }
    }

    double code24_to_volts(int32_t code24) 
    {
        // Full-scale magnitude = 2^23 - 1
        constexpr double FS_CODE = 8388607.0;
        // If your ADS127L18 data-port FS differs (e.g., ±1.25*Vref), fold that into vref_volts_
        return (double)code24 * (vref_volts_ / FS_CODE);
    }

    size_t readAdcSamples(int32_t* dst, size_t max_words, TickType_t timeout)
    {
        if (!dst || max_words == 0) return 0;

        size_t bytes_read = 0;
        // Read directly into dst (will be overwritten with sign-extended values)
        esp_err_t err = i2s_read(adc_i2s_port_, (void*)dst,
                                max_words * sizeof(int32_t),
                                &bytes_read, timeout);
        if (err != ESP_OK || bytes_read == 0) return 0;

        size_t words = bytes_read / sizeof(int32_t);
        for (size_t i = 0; i < words; ++i)
            dst[i] = i2s32_to_int24(dst[i]);

        // If you enabled DP status/CRC or use TDM/daisy, you can enforce frame alignment here:
        // size_t trimmed = (words / words_per_frame_) * words_per_frame_;
        // return trimmed;
        return words;
    }

    size_t readAdcVolts(double* dst, size_t max_samples, TickType_t timeout)
    {
        if (!dst || max_samples == 0) return 0;

        // Chunked read to avoid huge stack buffers
        const static size_t tmp_max = 2048;
        int32_t tmp[tmp_max];
        size_t total = 0;

        while (total < max_samples) 
        {
            size_t to_get = (tmp_max < (max_samples - total)) ? tmp_max : (max_samples - total);
            size_t got = readAdcSamples(tmp, to_get, timeout);
            if (got == 0) break;

            for (size_t i = 0; i < got; ++i)
                dst[total + i] = code24_to_volts(tmp[i]);

            total += got;
        }
        return total;
    }

    // Config knobs you may tweak at runtime
    void setDataJustificationLeft(bool left) { left_justified_ = left; }
    void setVrefVolts(double v)              { vref_volts_ = v; }
    void setWordsPerFrame(int wpf)           { words_per_frame_ = (wpf > 0) ? wpf : 1; }


    /// @brief Hardware reset all adc.
    void resetAllADCHW(void)
    {
        adcExpander.writePort(MCP23017Port::B, 0b00000000);

        if(adcExpander.readPort(MCP23017Port::B) != 0x00)
        {
            currentErrorCode = 31;
            Serial.println("ADC reset error occured!");
        }
    }

    /// @brief Releases reset lines and pulls start line high
    void startAllADCHW(void)
    {
        adcExpander.writePort(MCP23017Port::B, 0b00111110);

        if(adcExpander.readPort(MCP23017Port::B) != 0b00111110)
        {
            currentErrorCode = 32;
            Serial.println("ADC start error occured!");
        }
    }

    /// @brief Pulls the /CSx pin low for the provided adc.
    /// @param adcId The adc id to pull /CS low.
    void pullADCCSDown(uint8_t adcId)
    {

        uint8_t currentSate = adcExpander.readPort(MCP23017Port::A);
        uint8_t cs = 0xFF;
        switch(adcId)
        {
            case 1: cs = 0b11110111; break;
            case 2: cs = 0b11111011; break;
            case 3: cs = 0b11111101; break;
            case 4: cs = 0b11111110; break;
            default: return;
        }
        adcExpander.writePort(MCP23017Port::A, currentSate & cs);
    }

    /// @brief Releases adc /CSx pin
    /// @param adcId Id of the adc to release /CS.
    void releaseADCCS(uint8_t adcId)
    {
        uint8_t currentState = adcExpander.readPort(MCP23017Port::A);
        uint8_t csMask;
        switch(adcId)
        {
            case 1: csMask = 0b00001000; break;  // bit 3
            case 2: csMask = 0b00000100; break;  // bit 2
            case 3: csMask = 0b00000010; break;  // bit 1
            case 4: csMask = 0b00000001; break;  // bit 0
            default: return;
        }
        adcExpander.writePort(MCP23017Port::A, currentState | csMask);
    }

    /// @brief Writes a register with the provided value.
    /// @param regAddress Address of the register which should be written.
    /// @param value Value that will be written to the register.
    /// @param adcId Id of the adc which we will write to.
    void writeRegister(uint8_t regAddress, uint8_t value, uint8_t adcId)
    {
        // Begin the SPI transaction
        SPI.beginTransaction(spiSettings);

        // Pull the /CS pin down for the specified ADC
        pullADCCSDown(adcId);

        // Read write operation is specified within the datasheet as 
        // First byte sent: 80h + register address [6:0]
        // Second byte sent: register data. The answere to this is the 00h byte (Fig. 7-46. in datasheet)
        // Third byte is the optional CRC byte
        uint8_t resp1 = SPI.transfer(OPCODE_WREG + (regAddress & 0x7F));
        uint8_t status = SPI.transfer(value);

        // Release the /CS pin of the specified ADC
        releaseADCCS(adcId);

        SPI.endTransaction();
    }

    /// @brief Reads the register of the provided address.
    /// @param regAddress Address of the register for read.
    /// @param adcId Id of the adc to use.
    /// @return The value of the provided register.
    uint8_t readRegister(uint8_t regAddress, uint8_t adcId)
    {
        // Begin the SPI transaction
        SPI.beginTransaction(spiSettings);

        // Pull the /CS down for the specified ADC
        pullADCCSDown(adcId);

        // Read write operation is specified within the datasheet as 
        // First byte sent: 00h + register address [6:0]
        // Second byte sent: don't care
        // Third byte is the optional CRC byte
        uint8_t resp = SPI.transfer(OPCODE_RREG | (regAddress & 0x7F));
        uint8_t dontCare = SPI.transfer(0x00);

        // Pull the /CS high for the specified ADC
        releaseADCCS(adcId);

        SPI.endTransaction();

        return resp;
    }

    /// @brief Checks the value of the provided register agains the command written to it.
    /// @param adcId The adc id to check.
    /// @param command The command that was written to the register previously.
    /// @param regAddress The address of the register to check.
    /// @param errorCode The error code, if check fails.
    void checkRegisterValue(uint8_t adcId, uint8_t command, uint8_t regAddress, uint16_t errorCode)
    {
        uint8_t check = readRegister(regAddress, adcId);
        if(check != command)
        {
            currentErrorCode = errorCode;
            Serial.println(errorCodes.at(currentErrorCode));
            Serial.printf("Command: %d, Check value: %d, ADC id: %d \n", command, check, adcId);
        }
    }

    /// @brief Enables the status register for the specified ADC.
    /// @param adcId The id of the ADC which's status byte will be enabled.
    void enableStatus(uint8_t adcId)
    {
        uint8_t command = GEN_CFG3_REG_SPI_STAT_EN_MASK;
        writeRegister(GEN_CFG3_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, GEN_CFG3_REG_ADDRESS, 315);
    }

    /// @brief Resets the adc with the predefined special command for reset.
    /// @param adcId The id of the adc to reset.
    void reset(uint8_t adcId)
    {
        uint8_t command = 0b01011000;
        writeRegister(CONTROL_REG_ADDRESS, command, adcId);
    }

    /// @brief Gets the status of the adc, main purpose is error checking.
    /// @param adcId The id of the adc to get the status of.
    void getStatus(uint8_t adcId)
    {
        uint8_t status = readRegister(STATUS_REG_ADDRESS, adcId);
        Serial.printf("Status: %d\n", status);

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

    /// @brief Returns the hardcoded device id of the adc.
    /// @param adcId The id of the adc which device id is returned.
    void getDeviceId(uint8_t adcId)
    {
        uint8_t deviceId = readRegister(DEV_ID_REG_ADDRESS, adcId);

        if(deviceId != 0b00000110)
        {
            currentErrorCode = 36;
            Serial.printf("ADC device id error. Should be 0b00000110. Current:%d \n", deviceId); 
        }
        else Serial.printf("Read device ID: %d\n", deviceId);
    }

    /// @brief Configures the specified adc's channel parameters
    /// @param adcId The id of the adc.
    /// @param inpRange The input range bit. Should be either 0 or 1.
    /// @param exRange The external range bit. Should be either 0 or 1.
    /// @param bufn Use of negative input buffers bit. Should be either 0 or 1.
    /// @param bufp Use of positive input buffers bit. Should be either 0 or 1.
    /// @param pwdn Power down bit. Shoul be either 0 or 1.
    /// @param filter Choice of filter. Should be of the predefined filter types. This also specifies adc conversion rate.
    void configADCChannels(uint8_t adcId, uint8_t inpRange = 0, uint8_t exRange = 0, uint8_t bufn = 0, uint8_t bufp = 0,
                           uint8_t pwdn = 0, uint8_t filter = CH0_CFG2_REG_CH0_FLTR_0)
    {
        if(inpRange > 1 || exRange > 1 || bufn > 1 || bufp > 1 || pwdn > 1)
        {
            currentErrorCode = 314;
            Serial.println("Invalid channel configuration bits!");
        }

        // --- Config 1 ---
        uint8_t config1 = (inpRange << 3 | exRange << 2 | bufn << 1 | bufp) & ~CH0_CFG1_REG_CH0_MUX_MASK;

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
        uint8_t config2 = (pwdn << 5 | filter) & (CH0_CFG2_REG_CH0_PWDN_MASK | CH0_CFG2_REG_CH0_FLTR_MASK);

        writeRegister(CH0_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH1_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH2_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH3_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH4_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH5_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH6_CFG2_REG_ADDRESS, config2, adcId);
        writeRegister(CH7_CFG2_REG_ADDRESS, config2, adcId);
    }

    /// @brief Configures the general config3 register.
    /// @param adcId The adc id to set Config3 to.
    /// @param outDrv Digital output drive selection. Select the digital output driver strength. Full drive strength increases the slew rate of the output signal.
    /// 0 - full power, 1 - half power.
    /// @param data  Data resolution selection. This bit selects the output data resolution. 0 - 24bit | 1 - 16 bit.
    /// @param clkCntEn  Clock counter enable. This bit enables the ADC clock counter register. 0 - disabled | 1 - enabled.
    /// @param spiStatusEn  SPI status byte output enable. This bit enables the STATUS register value in the SPI output. 0 - disabled | 1 - enabled.
    /// @param spiAddrEn SPI register address enable. This bit enables the SPI address verification. The ADDR_ERR bit of the STATUS register sets if the register read or write address is invalid.
    /// @param sclkCntEn SCLK count enable. This bit enables the SPI SCLK count verification. The SCLK_ERR bit of the STATUS register sets if the number of SCLK cycles in a frame are not multiples of 8.
    /// @param spiCrcEn SPI CRC enable. This bit enables the SPI CRC output byte and the input data CRC check. The SPI_ERR bit of the STATUS byte sets if the input CRC is in error. Write 1b to the SPI_ERR bit to clear the error.
    /// @param regCrcEn Register map CRC enable. This bit enables the register map CRC error verification. The REG_ERR bit of the STATUS byte sets if the CRC value is not correct.
    void config3ADC(uint8_t adcId, uint8_t outDrv = 0, uint8_t data = 0, uint8_t clkCntEn = 0, uint8_t spiStatusEn = 0, 
                    uint8_t spiAddrEn = 0, uint8_t sclkCntEn = 0, uint8_t spiCrcEn = 0, uint8_t regCrcEn = 0)
    {
        uint8_t command = outDrv << 7 | data << 6 | clkCntEn << 5 | spiStatusEn << 4 |
                          spiAddrEn << 3 | sclkCntEn << 2 | spiCrcEn << 1 | regCrcEn;
        writeRegister(GEN_CFG3_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, GEN_CFG3_REG_ADDRESS, (uint16_t)327);
    }

    /// @brief Configures the data port for the adc. Datasheet table 8-13.
    /// @param adcId The adc id to configure dataport.
    /// @param dpCrcEn Data port CRC byte enable. This bit enables the data port CRC byte. A CRC byte is appended to the end of the channel data. 0 - disabled, 1 - eanbled
    /// @param dpStatEn Data port status byte enable. This bit enables the data port status byte. The status byte is prefixed to the beginning of the channel data. 0 - disabled, 1 - enabled
    /// @param dpTdm Data port time division multiplexing (TDM) configuration. These bits select the number of data lanes. See the Time Division Multiplexing section for details.
    /// @param dpDaisy  Data port daisy-chain mode. This bit selects daisy-chain or repeat data modes. 
    /// 0b = TDM data mode. DINx data are shifted-in and appended to the original channel data.
    /// 1b = Repeat data mode. Original channel data are repeated and DINx data are ignored.
    void configureDataPort(uint8_t adcId, uint8_t dpCrcEn = 0, uint8_t dpStatEn = 0, uint8_t dpTdm = DP_CFG1_REG_DP_TDM_0,
                           uint8_t dpDaisy = 0)
    {
        uint8_t command = dpCrcEn << 7 | dpStatEn << 6;
        command |= dpTdm & DP_CFG1_REG_DP_TDM_MASK;
        command |= dpDaisy << 1;

        writeRegister(DP_CFG1_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId,command, DP_CFG1_REG_ADDRESS, 328);
    }

    /// @brief Starts conversion on the specified adc via SPI command
    /// @param adcId The id of the adc which should start conversion.
    void startConversion(uint8_t adcId)
    {
        uint8_t command = CONTROL_REG_START_1 | CONTROL_REG_STOP_0;
        writeRegister(CONTROL_REG_ADDRESS, command, adcId);
    }

    /// @brief Stops conversion for the given adc.
    /// @param adcId The id of the adc to stop conversion.
    void stopConversion(uint8_t adcId)
    {
        uint8_t command = CONTROL_REG_START_0 | CONTROL_REG_STOP_1;
        writeRegister(CONTROL_REG_ADDRESS, command, adcId);
    }   

    /// @brief Stops conversion for all adcs
    void stopAllAdc() { for(int i = 1; i < usedAdcNum + 1; i++) stopConversion(i);}

    /// @brief Set the adc's DINx pin to receive data in daisy chain (end adcs)
    /// @param adcId The adc id to set the daisy chain operation.
    void setDaisyChaing(uint8_t adcId)
    {
        uint8_t command = readRegister(DP_CFG1_REG_ADDRESS, adcId) | DP_CFG1_REG_DP_DAISY_MASK;
        writeRegister(DP_CFG1_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, DP_CFG1_REG_ADDRESS, 322);
    }

    /// @brief Sets the ADC conversion resolution to 24 bit mode.
    /// @param adcId The adc id to set the resolution.
    void set24BitResolution(uint8_t adcId)
    {
        uint8_t currentRegisterState = readRegister(GEN_CFG3_REG_ADDRESS, adcId);
        uint8_t command = currentRegisterState & (~GEN_CFG3_REG_DATA_MASK);

        writeRegister(GEN_CFG3_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, GEN_CFG3_REG_ADDRESS, 316);
    }

    /// @brief Sets the ADC's clock mode to the internal 25.6 MHz oscillator or external 32.768 MHz oscillator.
    /// @param adcId The adc id to set clock mode.
    /// @param internal True to use internal oscillator, false to use external oscillator.
    void setOscillatorMode(uint8_t adcId, bool internal = false)
    {
        uint8_t command = (internal ? 0b00000000 : 0b00001000) & CLK_CFG_REG_CLK_SEL_MASK;
        writeRegister(CLK_CFG_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, CLK_CFG_REG_ADDRESS, 317);
    }

    /// @brief Sets the clock dividers for standard oscillator and DCLK frequency.
    /// @param adcId The adc is to set clock dividers.
    /// @param oscDivValue Standard oscillator divider value. Must be of the predefined values.
    /// @param dclkDivValue DCLK divider value. Must be of the predefined values.
    void setOscillatorDividers(uint8_t adcId, uint8_t oscDivValue = CLK_CFG_REG_CLK_DIV_0, uint8_t dclkDivValue = DP_CFG2_REG_DCLK_DIV_0)
    {
        oscDivValue &= CLK_CFG_REG_CLK_DIV_MASK;
        dclkDivValue &= DP_CFG2_REG_DCLK_DIV_MASK;

        uint8_t clockDividerCommand = readRegister(CLK_CFG_REG_ADDRESS, adcId) | (0b00000111 & oscDivValue);
        uint8_t dclkDividerCommand = readRegister(DP_CFG2_REG_ADDRESS, adcId) | (0b01100000 & dclkDivValue);

        writeRegister(CLK_CFG_REG_ADDRESS, clockDividerCommand, adcId);
        writeRegister(DP_CFG2_REG_ADDRESS, dclkDividerCommand, adcId);

        checkRegisterValue(adcId, clockDividerCommand, CLK_CFG_REG_ADDRESS, 318);
        checkRegisterValue(adcId, dclkDividerCommand, DP_CFG2_REG_ADDRESS, 319);
    }

    /// @brief Sets the speed mode of the ADC.
    /// @param adcId The adc id to set speed mode.
    /// @param speedMode The speed mode selection. Must be of predefined values. (Datasheet Table 8-11)
    void setSpeedMode(uint8_t adcId, uint8_t speedMode = GEN_CFG2_REG_SPEED_MODE_2)
    {
        if(speedMode != GEN_CFG2_REG_AVG_MODE_0 ||
           speedMode != GEN_CFG2_REG_AVG_MODE_1 ||
           speedMode != GEN_CFG2_REG_AVG_MODE_2 ||
           speedMode != GEN_CFG2_REG_AVG_MODE_3)
        {
            currentErrorCode = 324;
            Serial.println(errorCodes.at(currentErrorCode));
            speedMode = GEN_CFG2_REG_AVG_MODE_2;
        }

        uint8_t command = readRegister(GEN_CFG2_REG_ADDRESS, adcId) | (speedMode & GEN_CFG2_REG_SPEED_MODE_MASK);
        writeRegister(GEN_CFG2_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, GEN_CFG2_REG_ADDRESS, 323);
    }

    /// @brief Sets the start mode of the adc.
    /// @param adcId The id of the adc to set start mode.
    /// @param startStop True for SPI controlled Start mode, false for hardware controlled start mode.
    void setStartMode(uint8_t adcId, bool startStop = true)
    {
        uint8_t startStopMode = (startStop) ? GEN_CFG2_REG_START_MODE_0 : GEN_CFG2_REG_START_MODE_2;
        uint8_t command = readRegister(GEN_CFG2_REG_ADDRESS, adcId) | (startStopMode & GEN_CFG2_REG_START_MODE_MASK);

        writeRegister(GEN_CFG2_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, GEN_CFG2_REG_ADDRESS, 325);
    }

    /// @brief Sets the Over Sampling Ratio (OSR) for all channels on the given adc.
    /// @param adcId The adc id to set OSR.
    /// @param osr The osr value to set. Must be of powers of 2 from 32 to 4096 for wideband filter.
    /// It is not made possible to use SINCx filters!
    void setOverSamplingRatio(uint8_t adcId, uint8_t osr = 32)
    {
        uint8_t osrMask = 0b00011111;
        uint8_t command;
        switch(osr)
        {
            case 32:  command = 0b00000000; break;
            case 64:  command = 0b00000001; break;
            case 128: command = 0b00000010; break;
            case 256: command = 0b00000011; break;
            case 512: command = 0b00000100; break;
            case 1024:command = 0b00000101; break;
            case 2048:command = 0b00000110; break;
            case 4096:command = 0b00000111; break;
            default: command = 0b00000000; break;
        }
        command &= osrMask;

        writeRegister(CH0_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH1_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH2_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH3_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH4_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH5_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH6_CFG2_REG_ADDRESS, command, adcId);
        writeRegister(CH7_CFG2_REG_ADDRESS, command, adcId);

        checkRegisterValue(adcId, command, CH0_CFG2_REG_ADDRESS, 3260);
        checkRegisterValue(adcId, command, CH1_CFG2_REG_ADDRESS, 3261);
        checkRegisterValue(adcId, command, CH2_CFG2_REG_ADDRESS, 3262);
        checkRegisterValue(adcId, command, CH3_CFG2_REG_ADDRESS, 3263);
        checkRegisterValue(adcId, command, CH4_CFG2_REG_ADDRESS, 3264);
        checkRegisterValue(adcId, command, CH5_CFG2_REG_ADDRESS, 3265);
        checkRegisterValue(adcId, command, CH6_CFG2_REG_ADDRESS, 3266);
        checkRegisterValue(adcId, command, CH7_CFG2_REG_ADDRESS, 3267);
    }

    /// @brief Reads data from last conserion. Before read must start and end the appropriate ADC conversion.
    /// Take care to only use 1-2 or 3-4 ADCs and do not enable them (1-2 and 3-4 as well) simultenously. 
    /// Performs a blocking read on the configured FSYNC port, which is the I2S peripherial 
    /// configured to the predefined pins - FSYNC, DCLK, DOUT. Reads all 2*8 channels of data,
    /// stores them in the object buffer. To convert the binary value to floating point voltage
    /// use the convertInt32ToDouble(...) function.
    void readData()
    {
        samplesCounter = 0; // reset buffer index each capture
        i2s_read(I2S_ADC_PORT, (char*)adc_buf, sizeof(adc_buf), &bytes_read, portMAX_DELAY);

        if (bytes_read > 0)
        {
            // parse N 24-bit words from adc_buf into samples[]
            const int words = bytes_read / 3;        // 24-bit packed
            for (int w = 0; w < words && samplesCounter < (int)(sizeof(samples)/sizeof(samples[0])); ++w)
            {
                int base = w * 3;
                int32_t s =  ((int32_t)adc_buf[base + 0] << 16) |
                            ((int32_t)adc_buf[base + 1] << 8 ) |
                            ((int32_t)adc_buf[base + 2]      );
                if (s & 0x00800000) s |= 0xFF000000;  // sign-extend 24→32
                samples[samplesCounter++] = s;
            }
        }
    }

    double convertInt32ToDouble(int32_t sampleValue)
    {   
        return ((double)sampleValue) * (scaleFs25Percent ? 1.25 * vref : vref) / 8388608.0;  
    }

    double* readAndConvertData()
    {
        readData();
        const int n = samplesCounter;
        double* out = new double[n];
        for (int i = 0; i < n; ++i)
            out[i] = convertInt32ToDouble(samples[i]);
        return out;
    }

    /// @brief Performs a single-shot measurement on 16 channels, by pulsing the SPI Start and reading data on the FSYNC port. 
    /// @param adc_12 True to use adc 1-2 for the single-shot measurement, false for adc 3-4.
    /// @return Returns a 16 long double array of the measured values. Take care to free the memory after use!
    double* oneShotMeasurement(bool adc_12 = true)
    {
        uint8_t adc1Id = adc_12 ? 1 : 3;
        uint8_t adc2Id = adc_12 ? 2 : 4;

        // Start conversion for the first two adcs
        startConversion(adc1Id);
        startConversion(adc2Id);
        
        // Stop conversion for the first two adcs
        stopConversion(adc1Id);
        stopConversion(adc2Id);

        // Blocking read the conversion result (reads only 16 channels)
        readData();

        uint8_t numSamples = 16;

        double* samples = new double[numSamples];

        for(int i = 0; i < numSamples; i++)
            samples[i] = convertInt32ToDouble(adc_buf[i]);

        return samples;
    }


    public:

    double* fullMeasurement(void)
    {
        // Empty storage
        memset(adc_buf, 0, sizeof(adc_buf));

        // Stop any ongoing conversion
        stopAllAdc();

        // Start conversion for the first two adcs
        startConversion(1);
        startConversion(2);

        // Blocking read the conversion result
        readData();

        // Stop conversion for the first two adcs
        stopConversion(1);
        stopConversion(2);

        if(usedAdcNum == 4)
        {
            startConversion(3);
            startConversion(4);
            readData();
            stopConversion(3);
            stopConversion(4);
        }

        uint8_t numSamples = (usedAdcNum == 2 ? 16 : 32);

        double* samples = new double[numSamples];

        for(int i = 0; i < numSamples; i++)
            samples[i] = convertInt32ToDouble(adc_buf[i]);

        return samples;
    }
};

#endif /*_WITH_AD127L18_*/

#endif /*_ANALOGDIGITALCONVERTERS_HPP_*/