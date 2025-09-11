#ifndef _AD7768_HPP_
#define _AD7768_HPP_

#pragma once
#include <Arduino.h>
#include <SPI.h>
#include "driver/i2s.h"
#include "MCP23017.h"
#include "configurations.hpp"

#ifdef _WITH_AD7768_

extern MCP23017 adcExpander;
/**
 * AD7768 digital interface quick facts we rely on (with datasheet anchors):
 * - SPI control port uses 16-bit frames; a READ returns data on the *next* 16-bit frame
 *   after you issue the read command ("off-frame" readback). Soft reset over SPI is a
 *   two-write sequence: write 0x03 to SPI_RESET, then 0x02. The device answers the next
 *   SPI command with 0x0E00 to acknowledge a reset. (Register 0x06 details)  [DS p.84-85]
 * - DCLK is derived from MCLK using DCLK_DIV, and must be >= ODR × channelsPerDout × 32
 *   to carry the full 32-bit (8-bit header + 24-bit sample) for each active channel. [DS p.54, p.65, p.71-72]
 * - In single-line format (FORMATx=10/11), **all 8 channels** are time-division-multiplexed on DOUT0:
 *   each channel contributes a 32-bit word = 8-bit status header + 24-bit two’s-complement data. [DS p.68]
 * - With MCLK=32.768 MHz and single DOUT0, the *maximum* ODR that satisfies the DCLK budget
 *   is 128 kSPS (because 128k × 8 × 32 = 32.768 MHz = MCLK). That meets your “≤200 kSPS” goal. [DS p.65, p.71-72]
 *
 * Key registers (AD7768, SPI control mode):
 *   0x01 Channel Mode A      (filter+decimation)                   [DS p.81]
 *   0x02 Channel Mode B      (filter+decimation)                   [DS p.82]
 *   0x03 Channel Mode Select (map channels to A/B)                 [DS p.82]
 *   0x04 Power Mode Select   (POWER_MODE[5:4], MCLK_DIV[1:0])      [DS p.82]
 *   0x05 General Config      (e.g., CLK_QUAL_DIS)                  [DS p.82-83]
 *   0x06 Data Control        (SPI_RESET, SPI_SYNC, SINGLE_SHOT)    [DS p.83-84]
 *   0x07 Interface Config    (CRC_SELECT[3:2], DCLK_DIV[1:0])      [DS p.86]
 *   0x09 Device Status       (NO_CLOCK_ERROR etc.)                 [DS p.85-86]
 *   0x0A Revision ID         (reset value typically 0x06)          [DS p.85-86]
 *
 * Citations: AD7768/AD7768-4 Rev.D datasheet.  [DS]  
 */

/// @brief Pulls /CSx LOW (selects the given AD7768 on the SPI bus).
/// @param adcId ADC index in [1..4]. Any other value is ignored.
static void pullADCCSDown(uint8_t adcId)
{
    // Read full 8-bit GPIO state of Port A; we will clear exactly one CS bit.
    uint8_t currentState = adcExpander.readPort(MCP23017Port::A);

    // Start from all HIGH (0xFF) then clear the one bit we want LOW.
    // The constants below are pre-cleared masks for each ADC.
    uint8_t preClearedMask = 0xFF;
    switch (adcId)
    {
        case 1: preClearedMask = 0b11110111; break; // clear bit3  -> CS1 LOW
        case 2: preClearedMask = 0b11111011; break; // clear bit2  -> CS2 LOW
        case 3: preClearedMask = 0b11111101; break; // clear bit1  -> CS3 LOW
        case 4: preClearedMask = 0b11111110; break; // clear bit0  -> CS4 LOW
        default: return; // invalid id -> do nothing
    }

    // Keep every other pin’s current state; force the chosen CS line LOW.
    adcExpander.writePort(MCP23017Port::A, currentState & preClearedMask);

    delayMicroseconds(50);
}

/// @brief Releases /CSx HIGH (deselects the given AD7768).
/// @param adcId ADC index in [1..4]. Any other value is ignored.
static void releaseADCCS(uint8_t adcId)
{
    // Read current Port A state; we will set exactly one CS bit to HIGH.
    uint8_t currentState = adcExpander.readPort(MCP23017Port::A);

    // Isolated bit mask for the given ADC’s CS pin.
    uint8_t csMask = 0x00;
    switch (adcId)
    {
        case 1: csMask = 0b00001000; break; // set bit3 -> CS1 HIGH
        case 2: csMask = 0b00000100; break; // set bit2 -> CS2 HIGH
        case 3: csMask = 0b00000010; break; // set bit1 -> CS3 HIGH
        case 4: csMask = 0b00000001; break; // set bit0 -> CS4 HIGH
        default: return; // invalid id -> do nothing
    }

    // Preserve other pins; drive only this CS line HIGH (inactive).
    adcExpander.writePort(MCP23017Port::A, currentState | csMask);

    delayMicroseconds(50);  
}


namespace AD7768 
{
    static void initAdcExpander()
    {
        static bool inited = false;

        if(inited) 
            return;

        adcExpander.init(); 

        // Set CS pins as OUTPUT and default HIGH (deselect all ADCs)
        uint8_t dir = adcExpander.readRegister(MCP23017Register::IODIR_A);
        dir &= ~0b00001111;   // bits 3..0 outputs for CS4..CS1 per your mask map
        adcExpander.writeRegister(MCP23017Register::IODIR_A, dir);

        // Drive them HIGH initially (inactive)
        uint8_t gpio = adcExpander.readPort(MCP23017Port::A);
        gpio |= 0b00001111;
        adcExpander.writePort(MCP23017Port::A, gpio);

        inited = true;
    }

    /**
     * Status/header from the top byte of each 32-bit word.
     * This mirrors the datasheet header bits to self-document the stream.
     */
    struct HeaderStatus 
    {
        bool hasChipError;          // sticky error (see deviceStatus register for detail)
        bool isFilterNotSettled;    // digital filter has not yet settled after config/sync
        bool isRepeatedData;        // this slot repeats a previous sample (lower ODR mapping)
        bool isSinc5Filter;         // 1: Sinc5 in use; 0: Wideband
        bool isFilterSaturated;     // saturation occurred
        uint8_t channelIndex;       // 0..7 (per-device channel id)
    };

    inline HeaderStatus decodeHeader(uint8_t b) 
    {
        HeaderStatus h{};
        h.hasChipError       = (b >> 7) & 1;
        h.isFilterNotSettled = (b >> 6) & 1;
        h.isRepeatedData     = (b >> 5) & 1;
        h.isSinc5Filter      = (b >> 4) & 1;
        h.isFilterSaturated  = (b >> 3) & 1;
        h.channelIndex       =  b & 0x07;
        return h;
    }

    inline int32_t signExtend24(uint32_t w24)
    {
        int32_t s = int32_t(w24 & 0x00FFFFFFu);
        if (s & 0x00800000)
            s |= 0xFF000000;
        return s;
    }

    /** One decoded sample from the daisy chain, tagged with device + channel IDs. */
    struct CombinedSample 
    {
        uint8_t deviceIndex;     // 0 = upstream/first device in chain, 1 = downstream/second device
        uint8_t channelIndex;    // 0..7
        HeaderStatus header;
        int32_t signedCode24;    // Sign-extended 24-bit two's complement
    };

    /** Small register map we touch (addresses only). */
    struct Reg 
    {
        static constexpr uint8_t channelStandby    = 0x00;
        static constexpr uint8_t channelModeA      = 0x01;
        static constexpr uint8_t channelModeB      = 0x02;
        static constexpr uint8_t channelModeSelect = 0x03;
        static constexpr uint8_t powerMode         = 0x04; // POWER_MODE[5:4], MCLK_DIV[1:0]
        static constexpr uint8_t dataControl       = 0x06; // SPI_RESET[1:0], SPI_SYNC(bit7)
        static constexpr uint8_t interfaceConfig   = 0x07; // CRC_SELECT[3:2], DCLK_DIV[1:0]
        static constexpr uint8_t deviceStatus      = 0x09;
        static constexpr uint8_t revisionId        = 0x0A;
    };

    // Enumerations match the AD7768 bit fields explicitly (camelCase).
    enum class PowerMode : uint8_t { LowPower=0b00,     Median=0b10,    Fast=0b11 };
    enum class MclkDiv   : uint8_t { Div32=0b00,        Div16=0b01,     Div8=0b10,      Div4=0b11 };
    enum class DclkDiv   : uint8_t { DivideBy8=0b00,    DivideBy4=0b01, DivideBy2=0b10, NoDivide=0b11 };
    enum class CrcSelect : uint8_t { Off=0b00,          Every4=0b01,    Every16=0b10,   Every16Alt=0b11 };
    enum class FilterType: uint8_t { Wideband=0,        Sinc5=1 };
    enum class Decimation: uint8_t { X32=0b000,         X64=0b001,      X128=0b010,     X256=0b011, X512=0b100, X1024=0b101 };

} // namespace AD7768

/**
 * Ad7768DaisyChainPair
 * --------------------
 * Configures two AD7768s that are **daisy-chained on one serial data line** and
 * captures combined frames of **16 32-bit words** (8 channels × 2 devices).
 *
 * Electrical/data-path expectation (single data line):
 *  - Both devices share MCLK, DCLK, DRDY (and SYNC net as designed).
 *  - The upstream device’s serial output feeds the downstream device’s serial input
 *    (DIN/DOUT chaining per datasheet); the **downstream device’s DOUT0** goes to the MCU I²S DIN.
 *  - MCU I²S: BCK ← DCLK, WS/FSYNC ← DRDY, DIN ← DOUT0 (from last device).
 *
 * Timing/ODR choice (why 64 kSPS here):
 *  - For one device on one data line, DCLK_min = ODR × (8 channels) × 32 bits.
 *  - For TWO devices on that SAME line, the stream doubles:
 *          DCLK_min = ODR × (8 × 2) × 32 = ODR × 512.
 *  - With your MCLK=32.768 MHz and DCLK set to MCLK (NoDivide), the *max* ODR that fits is:
 *          ODR_max = 32.768e6 / 512 = 64 kSPS per channel.
 *  - Therefore we program: Power=Median, MCLK_DIV=/8 → fMOD=4.096 MHz, Decim ×64 → ODR=64 kSPS.
 *
 * Syncing a daisy chain:
 *  - After configuration, apply **two successive SYNC pulses** (via SPI_SYNC bit)
 *    to guarantee both devices are aligned frame-by-frame. The constructor does this.
 *
 * Constructor prints: SPI health for both devices (revision IDs), config steps,
 * I²S bring-up status, and a first-frame read check (expect 16 words).
 */

class Ad7768DaisyChainPair 
{
public:
    struct ChannelHeader 
    {
        bool hasChipError;
        bool isFilterNotSettled;
        bool isRepeatedData;
        bool isSinc5Filter;
        bool isFilterSaturated;
        uint8_t channelIndex; // 0..7
    };

    struct CombinedSample 
    {
        uint8_t deviceIndex;    // 0 or 1
        uint8_t channelIndex;   // 0..7
        ChannelHeader header;
        int32_t signedCode24;   // Sign-extended 24-bit value
    };

    struct SampleRatePlan 
    {
        uint32_t targetOdrHz;     // requested
        uint32_t achievedOdrHz;   // chosen ODR (legal)
        uint32_t fmodHz;          // MCLK / mclkDiv
        uint32_t dclkHz;          // MCLK / dclkDiv
        uint8_t  powerModeBits;   // 0b00=Low, 0b10=Median, 0b11=Fast (0x04[5:4])
        uint8_t  mclkDivBits;     // 0:/32, 1:/16, 2:/8, 3:/4          (0x04[1:0])
        uint8_t  dclkDivBits;     // 0:/8,  1:/4,  2:/2, 3:/1          (0x07[1:0])
        uint8_t  decimBits;       // 000:×32, 001:×64, … 101:×1024     (0x01/0x02[2:0])
    };

    /**
     * @brief Construct a chained pair. Both devices are configured identically.
     * By default we request ~32 kSPS; with MCLK=32.768 MHz & 2 devices on one line.
     */
    Ad7768DaisyChainPair(uint8_t adcIdFirst,
                        uint8_t adcIdSecond,
                        gpio_num_t i2sBckPin,
                        gpio_num_t i2sWsFsyncPin,
                        gpio_num_t i2sDinPin,
                        i2s_port_t i2sPort = I2S_NUM_1,
                        uint32_t mclkHz = 32768000,
                        uint32_t targetOdrHz = 32000)
    : adcIdFirst(adcIdFirst), adcIdSecond(adcIdSecond),
      i2sPort(i2sPort), i2sBckPin(i2sBckPin), i2sWsFsyncPin(i2sWsFsyncPin), i2sDinPin(i2sDinPin),
      mclkHz(mclkHz)
    {
        AD7768::initAdcExpander();

        Serial.println(F("[AD7768-DC] Bring-up: two-device chain on one DOUT stream"));

        // 0) Soft reset both + read rev to ensure SPI is alive (off-frame protocol).
        if (!softResetAndCheck(adcIdFirst) || !softResetAndCheck(adcIdSecond)) 
        {
            Serial.println(F("[AD7768-DC][ERROR] SPI link not healthy on one/both devices."));
            return;
        }
        setTargetOdrWithMaxDclk(/*targetOdrHz*/ 8000, /*maxDclkHz*/ 8500000);
        //// 1) Plan a legal common ODR for two devices on one 8-ch stream.
        //if (!planSampleRate(targetOdrHz, /*channelsPerDout=*/8, /*devices=*/2, plan))
        //{
        //    Serial.println(F("[AD7768-DC][ERROR] Could not find a legal sample-rate plan."));
        //    return;
        //}
        //Serial.printf("[AD7768-DC] Target ODR %lu Hz -> Achieved %lu Hz | fMOD=%lu | DCLK=%lu\n",
        //            plan.targetOdrHz, plan.achievedOdrHz, plan.fmodHz, plan.dclkHz);
//
        //// 2) Apply the plan to both devices (CRC off; all chans -> Mode A; Sinc5 by default).
        //applyPlanToDevice(adcIdFirst,  plan);
        //applyPlanToDevice(adcIdSecond, plan);
//
        //// 3) Two SYNC pulses to both devices (multi-ADC alignment); then allow settling.
        //syncOnce(adcIdFirst);  syncOnce(adcIdSecond);
        //syncOnce(adcIdFirst);  syncOnce(adcIdSecond);
        // allow a few frames to settle; header bit6 indicates "filter not settled" 
        delay(2); // tiny guard; streaming alignment happens with DRDY framing

        // 4) Start I²S RX slave: BCK=DCLK, WS=DRDY(falling-edge frame), DIN=DOUT0(last in chain).
        if (!beginI2sReceiver()) 
        {
            Serial.println(F("[AD7768-DC][ERROR] I2S receiver init failed."));
            return;
        }
        Serial.println(F("[AD7768-DC] I2S RX ready (BCK=DCLK, WS=DRDY, DIN=DOUT0 of downstream device)"));

        // 5) Probe one 16-word frame quickly (sanity only).
        CombinedSample first[16];
        size_t got = readCombinedFrame(first, 16, pdMS_TO_TICKS(50), /*firstDeviceFirstInStream=*/true);
        if (got == 16) 
            Serial.println(F("[AD7768-DC] First combined frame captured (16 words)."));
        else
        {
            Serial.println(F("[AD7768-DC][WARN] Could not validate first combined frame. Check FORMAT straps / CRC / DRDY. \n GOT = " ));
            Serial.print(got);Serial.println();
        }
    }

    /** @brief Change the target ODR at runtime (reconfigures both devices identically). */
    bool setTargetOdrHz(uint32_t newTargetOdrHz) 
    {
        SampleRatePlan newPlan{};
        if (!planSampleRate(newTargetOdrHz, 8, 2, newPlan)) return false;
        plan = newPlan;

        applyPlanToDevice(adcIdFirst,  plan);
        applyPlanToDevice(adcIdSecond, plan);

        // re-sync both devices after any config change
        syncOnce(adcIdFirst);  syncOnce(adcIdSecond);
        syncOnce(adcIdFirst);  syncOnce(adcIdSecond);

        Serial.printf("[AD7768-DC] New ODR %lu Hz -> Achieved %lu Hz | fMOD=%lu | DCLK=%lu\n",
                    plan.targetOdrHz, plan.achievedOdrHz, plan.fmodHz, plan.dclkHz);
        return true;
    }

    /** @brief Read one chained frame = 16×32-bit words (8 ch × 2 devices). */
    size_t readCombinedFrame(CombinedSample* out,
                            size_t expectedWords = 16,
                            TickType_t timeoutTicks = portMAX_DELAY,
                            bool firstDeviceFirstInStream = true)
    {
        if (out == nullptr || expectedWords < 16) 
            return 0;

        uint32_t raw[16];
        size_t got = readRawWords(raw, 16, timeoutTicks);

        if (got != 16) 
            return 0;

        for (size_t i=0; i<16; ++i) 
        {
            uint32_t w = raw[i];
            uint8_t header = uint8_t((w >> 24) & 0xFF);
            out[i].header = decodeHeader(header);
            out[i].signedCode24 = signExtend24(w);

            uint8_t half = (i < 8) ? 0 : 1;
            uint8_t idx  = (uint8_t)(i % 8);

            if (firstDeviceFirstInStream) 
                out[i].deviceIndex  = half;   // 0 then 1
            else 
                out[i].deviceIndex  = (half == 0) ? 1 : 0;
            
            out[i].channelIndex = idx;
        }
        return 16;
    }

    const SampleRatePlan& getCurrentPlan() const { return plan; }

    private:
    // ---------------- Low-level helpers (datasheet-correct) ----------------

    static inline ChannelHeader decodeHeader(uint8_t b) 
    {
        ChannelHeader h{};
        h.hasChipError       = (b >> 7) & 1;
        h.isFilterNotSettled = (b >> 6) & 1;
        h.isRepeatedData     = (b >> 5) & 1;
        h.isSinc5Filter      = (b >> 4) & 1;
        h.isFilterSaturated  = (b >> 3) & 1;
        h.channelIndex       =  b & 0x07;
        return h;
    }

    static inline int32_t signExtend24(uint32_t w24) 
    {
        int32_t s = int32_t(w24 & 0x00FFFFFFu);
        if (s & 0x00800000) 
            s |= 0xFF000000;
        return s;
    }

    /// ---------------------- SPI helpers scoped to an adcId ----------------------

    void writeRegister(uint8_t adcId, uint8_t address, uint8_t data) 
    {
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        pullADCCSDown(adcId);                                   // CS ↓
        uint16_t cmd = (uint16_t(address & 0x7F) << 8) | data;  // [15]=0 for write
        SPI.transfer16(cmd);
        releaseADCCS(adcId);                                    // CS ↑  (END FRAME)
        SPI.endTransaction();
    }

    uint8_t readRegister(uint8_t adcId, uint8_t address) 
    {
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));

        // Frame 1: Issue READ command
        pullADCCSDown(adcId);                              // CS ↓
        uint16_t readCmd = (1u << 15) | (uint16_t(address & 0x7F) << 8); // [15]=1 read
        SPI.transfer16(readCmd);
        releaseADCCS(adcId);                               // CS ↑  (END FRAME)

        // Frame 2: clock out response
        pullADCCSDown(adcId);                              // CS ↓
        uint16_t resp = SPI.transfer16(0x0000);            // 16 clocks to receive
        releaseADCCS(adcId);                               // CS ↑  (END FRAME)

        SPI.endTransaction();
        return uint8_t(resp & 0xFF);                       // Data is in the low byte
    }

    bool softResetAndCheck(uint8_t adcId) 
    {
        writeRegister(adcId, 0x06, 0x03); // SPI_RESET: first
        writeRegister(adcId, 0x06, 0x02); // SPI_RESET: second
        delayMicroseconds(200);

        // dummy frame to flush reset ack (per off-frame behavior) 
        SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
        pullADCCSDown(adcId); 

        SPI.transfer16(0x0000); 

        releaseADCCS(adcId);
        SPI.endTransaction();

        uint8_t rev = readRegister(adcId, 0x0A); // Revision ID (expect 0x06)
        Serial.printf("[AD7768-DC] ADC #%u RevID=0x%02X\n", adcId, rev);
        return (rev != 0x00 && rev != 0xFF);
    }

    // ---------------- Sample-rate planner  ----------------

    static inline bool fmodInRange(uint32_t fmodHz, uint8_t powerModeBits) 
    {
        // Recommended fMOD ranges per power mode (AN-1384)
        switch (powerModeBits) 
        {
            case 0b00: return (fmodHz >=  36000 && fmodHz <= 1024000);  // Low
            case 0b10: return (fmodHz >= 1024000 && fmodHz <= 4096000); // Median
            case 0b11: return (fmodHz >= 4096000 && fmodHz <= 8192000); // Fast
            default:   return false;
        }
    }
    static inline uint8_t bitsForMclkDiv(uint32_t div) 
    {
        if (div==32) 
            return 0b00;
        if (div==16)
            return 0b01;
        if (div==8) 
            return 0b10;
        if (div==4) 
            return 0b11;
        return 0b10;
    }
    static inline uint8_t bitsForDclkDiv(uint32_t div) 
    {
        if (div==8) 
            return 0b00; 
        if (div==4) 
            return 0b01; 
        if (div==2) 
            return 0b10; 
        if (div==1) 
            return 0b11; 
        return 0b11;
    }
    static inline uint8_t bitsForDecim(uint32_t dec) 
    {
        switch (dec) 
        { 
            case 32:   return 0b000;
            case 64:   return 0b001;
            case 128:  return 0b010;
            case 256:  return 0b011; 
            case 512:  return 0b100; 
            case 1024: return 0b101; 
            default:   return 0b011;
        }
    }
    static inline uint8_t powerModeFor(uint32_t fmodHz) 
    {
        if (fmodHz >= 4096000) 
            return 0b11;
        if (fmodHz >= 1024000)
            return 0b10;
            
        return 0b00;
    }

    bool planSampleRate(uint32_t targetOdrHz, uint8_t channelsPerDout, uint8_t devices, SampleRatePlan& out) const 
    {
        const uint32_t mclkDivs[] = {32,16,8,4};
        const uint32_t dclkDivs[] = {1,2,4,8};                  // Prefer fastest DCLK first
        const uint32_t decims[]   = {32,64,128,256,512,1024};   // Legal WB/Sinc5 choices
        uint32_t bestErr = 0xFFFFFFFF; 
        bool found = false;

        for (uint32_t mdiv : mclkDivs) 
        {
            uint32_t fmod = mclkHz / mdiv;
            uint8_t  pm   = powerModeFor(fmod);
            if (!fmodInRange(fmod, pm))
                continue;

            for (uint32_t dec : decims) 
            {
                uint32_t odr = fmod / dec; 
                if (!odr)
                    continue;

                // DCLK must carry 32 bits × channels × devices every 1/ODR seconds.
                uint32_t requiredDclk = odr * channelsPerDout * devices * 32;

                for (uint32_t ddiv : dclkDivs) 
                {
                    uint32_t dclk = mclkHz / ddiv;
                    if (dclk < requiredDclk) 
                        continue; // cannot carry stream

                    uint32_t err = (odr > targetOdrHz) ? (odr - targetOdrHz) : (targetOdrHz - odr);
                    if (err < bestErr) 
                    {
                        bestErr = err; found = true;
                        out.targetOdrHz   = targetOdrHz;
                        out.achievedOdrHz = odr;
                        out.fmodHz        = fmod;
                        out.dclkHz        = dclk;
                        out.powerModeBits = pm;
                        out.mclkDivBits   = bitsForMclkDiv(mdiv);
                        out.dclkDivBits   = bitsForDclkDiv(ddiv);
                        out.decimBits     = bitsForDecim(dec);
                    }
                    break; // Once requirement met, keep the fastest DCLK
                }
            }
        }
        return found;
    }

    void applyPlanToDevice(uint8_t adcId, const SampleRatePlan& p) 
    {
        // POWER_MODE (0x04): [5:4]=power mode, [1:0]=MCLK_DIV
        uint8_t power = (p.powerModeBits << 4) | (p.mclkDivBits & 0x3);
        writeRegister(adcId, 0x04, power);

        // INTERFACE_CONFIG (0x07): CRC off [3:2]=00, DCLK_DIV [1:0]
        uint8_t ifcfg = (0u << 2) | (p.dclkDivBits & 0x3);
        writeRegister(adcId, 0x07, ifcfg);

        // MODE A/B (0x01/0x02): [3]=1 (Sinc5), [2:0]=decim
        uint8_t mode = (1u << 3) | (p.decimBits & 0x7);
        writeRegister(adcId, 0x01, mode);
        writeRegister(adcId, 0x02, mode);

        // Map all channels to Mode A; enable all channels
        writeRegister(adcId, 0x03, 0x00); // Mode Select: all -> A
        writeRegister(adcId, 0x00, 0x00); // Standby mask: 0=enabled
    }
public:
    /**
     * @brief Slow the DCLK line while keeping a legal ODR for a 2-device, 1-line chain.
     *
     * @param targetOdrHz   Your desired ODR (e.g., 8000 for 8 kSPS).
     * @param maxDclkHz     Hard cap for DCLK to ease SI (e.g., 8'500'000 for ~8.2 MHz).
     * @return true if a valid plan was found and applied to both devices.
     */
    bool setTargetOdrWithMaxDclk(uint32_t targetOdrHz, uint32_t maxDclkHz)
    {
        // ---- Search legal combinations (datasheet: decimations ×32..×1024; DCLK_DIV ∈ {1,2,4,8}) ----
        const uint32_t mclk = mclkHz;                   // e.g., 32'768'000
        const uint32_t mclkDivs[] = {32,16,8,4};        // 0x04[1:0] enc: 00:/32, 01:/16, 10:/8, 11:/4
        const uint32_t dclkDivs[] = {8,4,2,1};          // we’ll try *slower* DCLK first to honor maxDclkHz
        const uint32_t decims[]   = {32,64,128,256,512,1024};

        auto fmodInRange = [](uint32_t fmod, uint8_t pmBits)->bool 
        {
            // Recommended fMOD ranges per power mode (AD app notes)
            if (pmBits == 0b11) 
                return (fmod >= 4096000 && fmod <= 8192000);  // Fast
            if (pmBits == 0b10) 
                return (fmod >= 1024000 && fmod <= 4096000);  // Median
            if (pmBits == 0b00) 
                return (fmod >=   36000 && fmod <= 1024000);  // Low
            return false;
        };
        auto pmForFmod = [](uint32_t fmod)->uint8_t 
        {
            if (fmod >= 4096000) 
                return 0b11; 
            if (fmod >= 1024000) 
                return 0b10; 
            return 0b00;
        };
        auto bitsForMclkDiv = [](uint32_t div)->uint8_t 
        {
            if (div == 32) 
                return 0b00; 
            if (div == 16) 
                return 0b01; 
            if (div == 8) 
                return 0b10; 
            return 0b11; // /4
        };
        auto bitsForDclkDiv = [](uint32_t div)->uint8_t 
        {
            // 0x07[1:0] encoding per DS: 00:/8, 01:/4, 10:/2, 11:/1
            if (div == 8) 
                return 0b00; 
            if (div == 4) 
                return 0b01; 
            if (div == 2) 
                return 0b10; 
            return 0b11;
        };
        auto bitsForDecim = [](uint32_t dec)->uint8_t 
        {
            switch (dec) 
            {
                case 32:   return 0b000;
                case 64:   return 0b001;
                case 128:  return 0b010;
                case 256:  return 0b011; 
                case 512:  return 0b100; 
                case 1024: return 0b101; 
                default:   return 0b011; 
            }
        };

        const uint32_t streamBitsPerSample = 32u * 8u * 2u; // 32-bit word × 8 ch × 2 devices = 512 bits, per DS. :contentReference[oaicite:4]{index=4}

        struct Plan { uint32_t odr, fmod, dclk; uint8_t pm, mdivBits, ddivBits, decBits; };
        bool found = false; 
        Plan best{}; 
        uint32_t bestErr = 0xFFFFFFFF;

        // Try slowest DCLK first (8→4→2→1) so we really reduce edge rate, but never exceed maxDclkHz.
        for (uint32_t ddiv : dclkDivs) 
        {
            uint32_t dclk = mclk / ddiv;
            if (dclk > maxDclkHz) 
                continue; // honor user's cap

            for (uint32_t mdiv : mclkDivs) 
            {
                uint32_t fmod = mclk / mdiv;
                uint8_t pm = pmForFmod(fmod);

                if (!fmodInRange(fmod, pm)) 
                    continue;

                for (uint32_t dec : decims) 
                {
                    uint32_t odr = fmod / dec;
                    if (odr == 0) 
                        continue;

                    // Throughput rule (datasheet): DCLK >= ODR * 512 (8ch × 2dev × 32b words). 
                    uint64_t required = uint64_t(odr) * streamBitsPerSample;
                    if (uint64_t(dclk) < required)
                        continue; // cannot carry stream at this DCLK

                    // Scores by closeness to target; prefer slower DCLK already by loop order
                    uint32_t err = (odr > targetOdrHz) ? (odr - targetOdrHz) : (targetOdrHz - odr);
                    if (err < bestErr) 
                    {
                        bestErr = err; found = true;
                        best = { odr, fmod, dclk, pm, bitsForMclkDiv(mdiv), bitsForDclkDiv(ddiv), bitsForDecim(dec) };
                    }
                }
            }
        }

        if (!found) 
        {
            Serial.println(F("[AD7768-DC] No legal combo meets maxDclk & throughput. Relax limits."));
            return false;
        }

        // ---- Apply to BOTH devices (off-frame SPI; CRC off; single DOUT format assumed) ----
        auto applyPlan = [&](uint8_t id)
        {
            // POWER_MODE (0x04): [5:4]=pm, [1:0]=MCLK_DIV
            uint8_t power = (best.pm << 4) | (best.mdivBits & 0x3);
            writeRegister(id, 0x04, power);

            // INTERFACE_CONFIG (0x07): [3:2]=CRC=00(off), [1:0]=DCLK_DIV
            uint8_t ifcfg = (0u << 2) | (best.ddivBits & 0x3);
            writeRegister(id, 0x07, ifcfg);

            // MODE A/B (0x01/0x02): [3]=filter (1=Sinc5 ok), [2:0]=decimation bits
            uint8_t mode = (1u << 3) | (best.decBits & 0x7);
            writeRegister(id, 0x01, mode);                                        
            writeRegister(id, 0x02, mode);

            // Map all channels to Mode A; enable all channels
            writeRegister(id, 0x03, 0x00); // Mode Select: all → A
            writeRegister(id, 0x00, 0x00); // Standby: 0 = enabled
        };
        applyPlan(adcIdFirst);
        applyPlan(adcIdSecond);

        // Two SYNC pulses for multi-ADC alignment (datasheet), then tiny guard.
        syncOnce(adcIdFirst);  syncOnce(adcIdSecond);
        syncOnce(adcIdFirst);  syncOnce(adcIdSecond);
        delay(2);

        Serial.printf("[AD7768-DC] ODR=%lu Hz, fMOD=%lu, DCLK=%lu (DIV=%u) | PM=%s | DEC set\n",
                        best.odr, best.fmod, best.dclk,
                        (best.ddivBits==0b00?8:best.ddivBits==0b01?4:best.ddivBits==0b10?2:1),
                        best.pm==0b11?"Fast":best.pm==0b10?"Median":"Low");

        // Optional: read back 0x04/0x07/0x01 to confirm (helpful if DCLK still scopes fast)
        auto rb = [&](uint8_t id, uint8_t a){ return readRegister(id,a); };
        uint8_t p1=rb(adcIdFirst,0x04),  p2=rb(adcIdSecond,0x04);
        uint8_t i1=rb(adcIdFirst,0x07),  i2=rb(adcIdSecond,0x07);
        uint8_t m1=rb(adcIdFirst,0x01),  m2=rb(adcIdSecond,0x01);
        Serial.printf("[AD7768-DC] RB ADC#%u 0x04=%02X 0x07=%02X 0x01=%02X | ADC#%u 0x04=%02X 0x07=%02X 0x01=%02X\n",
                        adcIdFirst, p1,i1,m1, adcIdSecond, p2,i2,m2);

        return true;
    }
private:
    void syncOnce(uint8_t adcId) 
    {
        uint8_t v0 = readRegister(adcId, 0x06) & ~0x80; // clear SPI_SYNC (bit7)
        writeRegister(adcId, 0x06, v0);
        writeRegister(adcId, 0x06, uint8_t(v0 | 0x80)); // set SPI_SYNC
    }

    // ---------------- One Shot Mode ----------------

    // Enable one-shot on both ADCs (0x06 bit4 = 1)
    void enableOneShotMode() 
    {
        auto setBit = [&](uint8_t id) 
        {
            uint8_t v = readRegister(id, 0x06);
            writeRegister(id, 0x06, uint8_t(v | 0x10)); // bit4: ONE_SHOT=1
        };
        setBit(adcIdFirst); 
        setBit(adcIdSecond);
    }

    // Disable one-shot (return to continuous streaming)
    void disableOneShotMode() 
    {
        auto clrBit = [&](uint8_t id) 
        {
            uint8_t v = readRegister(id, 0x06);
            writeRegister(id, 0x06, uint8_t(v & ~0x10)); // clear bit4
        };
        clrBit(adcIdFirst); 
        clrBit(adcIdSecond);
    }

    // Trigger a one-shot conversion on both devices via SPI_SYNC (bit7 toggle), then read 16 words.
    bool performSingleShotMeasurement(CombinedSample* out16, TickType_t timeoutTicks = pdMS_TO_TICKS(50)) 
    {
        if (!out16) 
            return false;

        // Put both devices into one-shot mode
        enableOneShotMode();

        // Issue a SYNC pulse (0x06 bit7 0->1) on both devices to start the conversion
        auto syncOnce = [&](uint8_t id) 
        {
            uint8_t v0 = readRegister(id, 0x06) & ~0x80;  // clear SPI_SYNC
            writeRegister(id, 0x06, v0);
            writeRegister(id, 0x06, uint8_t(v0 | 0x80)); // set SPI_SYNC -> starts 1-shot
        };
        syncOnce(adcIdFirst); 
        syncOnce(adcIdSecond);

        // Wait a little for filter settle (datasheet: DRDY pulses when settled; depends on decimation/ODR)
        // You can simply block on DRDY GPIO here; we just proceed to read with a timeout.
        size_t got = readCombinedFrame(out16, 16, timeoutTicks, /*firstDeviceFirstInStream=*/true);

        // Leave one-shot enabled if you plan to call again; otherwise return to continuous:
        disableOneShotMode();

        return (got == 16);
    }

    // ---------------- I²S RX (slave) ----------------

    bool beginI2sReceiver() 
    {
        i2s_config_t cfg{};
        cfg.mode = i2s_mode_t(I2S_MODE_SLAVE | I2S_MODE_RX);
        cfg.sample_rate = 48000;                                    // Ignored in slave
        cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;            // 8b header + 24b data (MSB first)
        cfg.channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT;            // Single stream; we parse slots
        //cfg.communication_format = I2S_COMM_FORMAT_STAND_MSB;     // MSB-first
        cfg.communication_format = I2S_COMM_FORMAT_STAND_PCM_SHORT; // ESP-IDF supports a 1-BCLK WS pulse
        cfg.intr_alloc_flags = 0; 
        cfg.dma_buf_count = 8; 
        cfg.dma_buf_len = 256; 
        cfg.use_apll = false;

    #if ESP_IDF_VERSION_MAJOR >= 5
        cfg.fixed_mclk = 0;
    #endif
        i2s_pin_config_t pins{};
        pins.bck_io_num   = i2sBckPin;                              // DCLK from ADCs
        pins.ws_io_num    = i2sWsFsyncPin;                          // DRDY (falling-edge frame start) 
        pins.data_out_num = I2S_PIN_NO_CHANGE;
        pins.data_in_num  = i2sDinPin;                              // DOUT0 of downstream device

        if (i2s_driver_install(i2sPort, &cfg, 0, nullptr) != ESP_OK) 
            return false;
        if (i2s_set_pin(i2sPort, &pins) != ESP_OK) 
            return false;
        return true;
    }

    size_t readRawWords(uint32_t* dst, size_t words, TickType_t timeoutTicks) 
    {
        if (dst == nullptr || !words)
            return 0;
        
        size_t bytesRead = 0;
        
        if (i2s_read(i2sPort, dst, words*sizeof(uint32_t), &bytesRead, timeoutTicks) != ESP_OK)
            return 0;

        return bytesRead / sizeof(uint32_t);
    }

private:
    uint8_t   adcIdFirst, adcIdSecond;
    i2s_port_t  i2sPort;
    gpio_num_t  i2sBckPin, i2sWsFsyncPin, i2sDinPin;
    uint32_t  mclkHz;
    SampleRatePlan plan{};
};

// ======== Software capture with DRDY ISR + DCLK polling (rising - edge) ========
static volatile bool gFrameRequested = false;

static void IRAM_ATTR drdyIsrHandler(void* arg) 
{
    // DRDY falling edge: request a frame read in the main task asap
    gFrameRequested = true;
}

static bool beginSoftwareCapture(gpio_num_t dclkPin, gpio_num_t drdyPin, gpio_num_t doutPin)
{
    // Configure pins as inputs
    pinMode(dclkPin, INPUT);
    pinMode(doutPin, INPUT);
    pinMode(drdyPin, INPUT);

    // Install ISR on DRDY falling edge
    attachInterruptArg(drdyPin, drdyIsrHandler, nullptr, FALLING); // DRDY frames data (falling edge).
    return true;
}

// Busy-waits a single rising edge on DCLK with a simple timeout.
static inline bool waitForDclkRise(gpio_num_t dclkPin, uint32_t timeoutCycles)
{
    uint32_t t = 0;
    int prev = digitalRead(dclkPin);
    while (t < timeoutCycles) 
    {
        int now = digitalRead(dclkPin);
        if (now == 1 && prev == 0) 
            return true;
        prev = now; ++t;
    }
    return false;
}

// Collect one combined frame: 16 x 32-bit words (2 devices * 8 channels)
static bool readCombinedFrameViaSoftware(uint32_t outWords[16], gpio_num_t dclkPin, gpio_num_t doutPin, uint32_t dclkTimeoutCycles = 2000)
{
    // For each 32-bit word: sample MSB first on rising DCLK
    for (int w = 0; w < 16; ++w) 
    {
            uint32_t acc = 0;
            for (int bit = 0; bit < 32; ++bit) 
            {
                if (!waitForDclkRise(dclkPin, dclkTimeoutCycles)) 
                    return false;

                acc = (acc << 1) | (uint32_t)digitalRead(doutPin);
            }
            outWords[w] = acc;
    }
    return true;
}

/**
 * @brief Convert raw signed 24-bit AD7768 sample to voltage (double), given VREF (± range).
 *
 * @param rawCode   Signed 32-bit code from AD7768 with sign-extended 24-bit data.
 * @param vRef      Full-scale reference voltage (positive), e.g. 4.096 for ±4.096 V.
 * @return          Input voltage in volts (AIN+ − AIN−), range ≈ ±VREF.
 */
static inline double convertAdcCodeToVoltage(int32_t rawCode, double vRef) 
{
    constexpr double midscale = 8388608.0;              // 2^23
    constexpr double denom = 16777216.0;                // 2^24
    double code = static_cast<double>(rawCode);
    return ((code - midscale) * 2.0 * vRef) / denom;
}

static double* loopReadOnceSoftware(Ad7768DaisyChainPair& pair, gpio_num_t dclkPin, gpio_num_t drdyPin, gpio_num_t doutPin)
{
    static bool inited = false;
    if (!inited) 
    {
        beginSoftwareCapture(dclkPin, drdyPin, doutPin);
        inited = true;
    }

    if (!gFrameRequested) 
        return nullptr;      // wait for DRDY ISR to flag
    gFrameRequested = false;

    uint32_t raw[16];
    if (!readCombinedFrameViaSoftware(raw, dclkPin, doutPin)) 
    {
        Serial.println(F("[AD7768-DC][SW-CAP] Timeout waiting DCLK edges."));
        return nullptr;
    }

    double* frames = new double[16];
    // Parse words -> headers + signed 24-bit, like your I²S path does
    for (int i = 0; i < 16; ++i) 
    {
        uint8_t header = (raw[i] >> 24) & 0xFF;    // 8-bit header first
        int32_t code =  (raw[i] & 0x00FFFFFF);
        if (code & 0x00800000) 
            code |= 0xFF000000; // sign-extend 24->32
        frames[i] = convertAdcCodeToVoltage(code, 2.96);

        //Serial.printf("Frame[%d]= %d; Voltage = %f\n", i, code, convertAdcCodeToVoltage(code, 4.096));
    }

    return frames;
}

#endif /*_WITH_AD7768_*/


#endif /*AD7786_HPP_*/