#include "measurement.hpp"

using namespace ADG1408Multiplexers;

/// @brief Prints the measurement matrix 
/// @param measurements Measurement matrix of double values
/// @param measurementNum Id of the measurement in the current operation.
void sendMeasurementsViaSerial(double** measurements, int32_t measurementNum)
{
    Serial.printf("--- Measurement %d ---\n", measurementNum);
    for(uint8_t i = 0; i < NUM_ELECTRODES; i++)
    {
        for(uint8_t j = 0; j < NUM_ELECTRODES; j++)
            Serial.printf("%lf|", measurements[i, j]);
        Serial.println();
    }
    Serial.printf("--- End of measurement frames ---\n");
}

/// @brief Fills the provided measurement matrix with 0.0 values.
/// @param measurementFrames The measurement matrix to fill.
/// @param fillValue Value to fill the matrix with.
void resetMeasurementMatrix(double** measurementFrames, double fillValue = 0.0)
{
    for(uint8_t i = 0; i < NUM_ELECTRODES; i++)
        for(uint8_t j = 0; j < NUM_ELECTRODES; j++)
            measurementFrames[i][j] = fillValue;
}

void measurementTask(void* pvParam)
{
    // Measurement counter will hold the virtual id for the measurements
    int32_t measurementCounter = 0;

    // Create new objects for the measurements
    SignalDemultiplexers multiplexers = SignalDemultiplexers();

    Ad7768DaisyChainPair pair1( /*First ADC /CS*/ 1, 
                                /*Second ADC /CS*/2, 
                                (gpio_num_t)PIN_I2S_BCK, 
                                (gpio_num_t)PIN_I2S_WS, 
                                (gpio_num_t)PIN_I2S_DI,
                                I2S_NUM_1,
                                /*MCLK=*/32768000,
                                /*Desired Sampling Freq=*/8000);
    delayMicroseconds(5);
    //Ad7768DaisyChainPair pair2(/*first*/3, /*second*/4, (gpio_num_t)PIN_I2S_BCK, (gpio_num_t)PIN_I2S_WS, (gpio_num_t)PIN_I2S_DI);
    
    
    Ad7768DaisyChainPair::CombinedSample frame[16];

    // Set excitation pattern to adjecent drive
    ExcitationPattern excitationPattern = adjecentPattern;

    // Allocate memory for the measurements
    double** measurementFrames = new double*[32];
    for(int i = 0; i < 32; i++)
        measurementFrames[i] = new double[32];

    // Frame counter helps index the measurementFrames measurement matrix
    uint8_t frameCounter = 0;

    while(1)
    {   
        // Get the next excitation channels from the specified excitation pattern
        ExcitationGroundIdPair currentPair = excitationPattern.GetNextPattern();
    
        uint8_t excitationChannel = currentPair.excitationChannel;
        uint8_t groundChannel = currentPair.groundChannel;

        // Set the new excitation channels
        multiplexers.setChannels(excitationChannel, groundChannel);

        double* currentFrame = loopReadOnceSoftware(pair1, (gpio_num_t)PIN_I2S_BCK, (gpio_num_t)PIN_I2S_WS, (gpio_num_t)PIN_I2S_DI);

        // Measurements via ADCs
        while(currentFrame == nullptr)
            currentFrame = loopReadOnceSoftware(pair1, (gpio_num_t)PIN_I2S_BCK, (gpio_num_t)PIN_I2S_WS, (gpio_num_t)PIN_I2S_DI);

        // Copy measurement result to local placeholder
        for(int i = 0; i < NUM_ELECTRODES; i++)
            measurementFrames[frameCounter][i] = currentFrame[i];

        // Increment frame counter and exciation channel counter
        frameCounter++;

        // If we have reached the max number of frames 
        if(frameCounter == NUM_ELECTRODES)
        {
            // Reset frame counter for next measurement cycle
            frameCounter = 0;

            // Send results via serial communication
            sendMeasurementsViaSerial(measurementFrames, measurementCounter);
            
            // Reset measurement result holder
            resetMeasurementMatrix(measurementFrames);

            measurementCounter++;
        }

        // Free the allocated memory
        delete[] currentFrame;

        vTaskDelay(1000 / portTICK_RATE_MS);
    }
}