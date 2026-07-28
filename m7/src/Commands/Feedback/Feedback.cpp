#include "../../Config.h"
#include "macros.h"

#include <array>
#include <utility>

#include "FunctionRegistry/FunctionRegistryArgumentParser.h"
#include "FunctionRegistry/FunctionRegistryHelpers.h"
#include "Peripherals/ADC/ADCController.h"
#include "Commands/BufferRamps/BufferRampCommon.h"
#include "PeripheralCommsController.h"
#include "Utils/FastGpio.h"
#include "Utils/TimingUtil.h"
#include "shared_memory.h"

#include <vector>
#include <cmath>
#include <algorithm>
#include <deque>
#include <Peripherals/DAC/DACController.h>


namespace {
    volatile bool adcDataReady = false;

    void adcReadDataReadyISR() {
        adcDataReady = true;
        __SEV();
    }


    OperationResult beginFeedback(double k_p, double k_i,
                              double conversion_time_us,
                              double target_voltage, double I_zone) {
    
        const double dt_microseconds = conversion_time_us;

        clearWorkerStopRequest();
        adcDataReady = false;

        FastGpio::digitalWrite(adc_sync, LOW);

        OperationResult timingResult =
            ADCController::setConversionTime(0, conversion_time_us);
        if (!timingResult.isSuccess()) {
            return timingResult;
        }

        ADCController::startContinuousConversion(0);
        ADCController::unsetRDYFN(0);

        attachInterrupt(
            digitalPinToInterrupt(drdy[0]),
            adcReadDataReadyISR,
            FALLING);

        FastGpio::digitalWrite(adc_sync, HIGH);

        OperationResult result = OperationResult::Success();



        //creates the number of max samples within I_zone and bounds max_samples between 1 and I_zone/conversion time (prevents divide by 0 error)
        const size_t maxSamples = std::max<size_t>(1, static_cast<size_t>(std::floor(I_zone / conversion_time_us)));

        //creates array of doubles of size max_samples; 
        double* errorBuffer = new double[maxSamples]();

        //index
        size_t indx = 0;

        //current amount of samples
        size_t num_samples = 0;

        double integral = 0;

        uint32_t telemCounter =0;

        while (!isWorkerStopRequested()) {
            // Consume the flag before performing SPI operations so that an
            // interrupt occurring during the read is not erased afterward.
            __disable_irq();
            const bool ready = adcDataReady;
            adcDataReady = false;
            __enable_irq();

            if (!ready) {
                __WFE();
                continue;
            }

            const double voltage = ADCController::getVoltageData(0);
            const double error = voltage - target_voltage;


            //checks if num_samples >= maxSamples. if it is then it subtracts the contribution of the older samples from the integral
            //if not, then it just adds one to num_samples
            if (num_samples >= maxSamples) {
                integral -= errorBuffer[indx] * dt_microseconds;
            } else {
                num_samples++;
            }

            //updates the integral
            integral += error * dt_microseconds;


            //this just assigns a slot in errorBuffer to the new error.
            errorBuffer[indx] = error;

            //this just increments the index but since it is modulo it does a wraparound (indx <-- indx mod maxSamples)
            indx = (indx + 1) % maxSamples;




            const double proportional = k_p * error;
            const double integralOutput = k_i * integral;
            const double unconstrainedOutput =
                proportional + integralOutput;

            const double lower = DACController::getLowerBound(0);
            const double upper = DACController::getUpperBound(0);
            const double dacOutput =
                std::fmin(upper, std::fmax(lower, unconstrainedOutput));

            OperationResult dacResult = DACController::setVoltage(
                0, static_cast<float>(dacOutput));
 
            if (!dacResult.isSuccess()) {
                result = dacResult;
                break;
            }

            // Optional ADC telemetry:
            if (++telemCounter >= 100) {
                telemCounter = 0;
                float packet[4] = {
                    static_cast<float>(voltage),
                    static_cast<float>(proportional),
                    static_cast<float>(integralOutput),
                    static_cast<float>(dacOutput)
                };
                sendFloatResponseToGateway(packet, 4);
            }
            
            
        }

        FastGpio::digitalWrite(adc_sync, LOW);
        detachInterrupt(digitalPinToInterrupt(drdy[0]));
        ADCController::idleMode(0);
        adcDataReady = false;
        clearWorkerStopRequest();

        return result;
    }

    COMMAND("BEGIN_FEEDBACK", beginFeedback);
}


