#include "C:\Users\Alex Russano\OneDrive\Documents\PlatformIO\Projects\SQUID feedback\gatekeeper-firmware\m7\src\Config.h"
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

namespace {

    //setup a flag that is triggered by data ready drdy active
    volatile bool adcDataReady = false;

    void adcReadDataReadyISR() {
        adcDataReady = true;
        __SEV();
    }

    OperationResult beginFeedback() {
        // set adc channel 0 conversion time to 82 us
        ADCController::setConversionTime(0, 82);
        // enable adc channel 0 continuous conversion mode
        ADCController::startContinuousConversion(0);
        // set sync active
        FastGpio::digitalWrite(adc_sync, LOW);


        //registers the adcDataReadyISR function
        attachInterrupt(digitalPinToInterrupt(drdy[0]), adcReadDataReadyISR, FALLING);


        // reads data from conversion
        double packets[1] = {0};

        while(!isWorkerStopRequested()) {
            if (!adcDataReady) {
                __WFE();
                continue;
            }

            // add line data ready false?

            //prints data
            double v = ADCController::getVoltageData(0);
            packets[0] = v;
            sendVoltageFrameToGateway(packets, 1);

        }
        return OperationResult::Success();
    }
    COMMAND("BEGIN_FEEDBACK", beginFeedback);
} // namespace



    