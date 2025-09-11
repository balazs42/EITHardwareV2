#ifndef _MEASUREMENT_HPP_
#define _MEASUREMENT_HPP_

#include "Arduino.h"
#include "AnalogDigitalConverters.hpp"
#include "AD7768.hpp"
#include "multiplexers.hpp"

void measurementTask(void *pvParam);
void sendMeasurementsViaSerial(double** measurements);

/// @brief ExcitationGroundPair object is used to hold a pair of channels, which specify the current
/// excitation and sink channels.
class ExcitationGroundIdPair
{
    public:
    uint8_t excitationChannel;  // Exciation channel id
    uint8_t groundChannel;      // Ground channel id
    ExcitationGroundIdPair(uint8_t e, uint8_t g) : excitationChannel(e), groundChannel(g){}
    ExcitationGroundIdPair() : excitationChannel(0), groundChannel(0){}
};

/// @brief ExcitationPattern is used to hold all excitation data for a full measurement cycle.
class ExcitationPattern
{
private: 
    ExcitationGroundIdPair* pattern;    // Array of excitation ground id pairs
    uint8_t numPatterns;                // Number of pairs
    uint8_t currentPatternIndex;        // Circular indexer of the current pair
public: 

    ExcitationPattern(ExcitationGroundIdPair* p) : pattern(p), numPatterns(NUM_ELECTRODES), currentPatternIndex(0) {}
    
    /// @brief Gets the next pattern instance from the array.
    /// @return Returns the next ExitationGroundIdPair instance.
    ExcitationGroundIdPair GetNextPattern()
    {
        if(currentPatternIndex == numPatterns)
            currentPatternIndex = 0;

        ExcitationGroundIdPair p = pattern[currentPatternIndex];
        currentPatternIndex++;

        return p;
    }
};

/// --------------------------------------------------
/// --------- Excitation Pattern Definitions ---------
/// --------------------------------------------------

/// @brief Adjecent excitation pattern generation.
static auto adjecentLambda = []() 
{
    ExcitationGroundIdPair* pattern = new ExcitationGroundIdPair[NUM_ELECTRODES];
    for(uint8_t i = 0; i < NUM_ELECTRODES; i++)
        pattern[i] = *(new ExcitationGroundIdPair((i % NUM_ELECTRODES), ((i + 1) % NUM_ELECTRODES)));
    return pattern;
};

const static ExcitationPattern adjecentPattern = ExcitationPattern(adjecentLambda());

/// @brief Opposite excitation pattern generation.
static auto oppositeLambda = []() 
{
    ExcitationGroundIdPair* pattern = new ExcitationGroundIdPair[NUM_ELECTRODES];
    for(uint8_t i = 0; i < NUM_ELECTRODES; i++)
        pattern[i] = *(new ExcitationGroundIdPair((i % NUM_ELECTRODES), ((i + (NUM_ELECTRODES / 2)) % NUM_ELECTRODES)));
    return pattern;
};

const static ExcitationPattern oppositePattern = ExcitationPattern(oppositeLambda());
#endif /*_MEASUREMENT_HPP_*/