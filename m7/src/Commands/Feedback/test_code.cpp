//first iteration of circular buffer. didnt really work ig.

// namespace {
//     volatile bool adcDataReady = false;

//     void adcReadDataReadyISR() {
//         adcDataReady = true;
//         __SEV();
//     }


//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage, double I_zone) {
    
//         const double dt_microseconds = conversion_time_us;

//         clearWorkerStopRequest();
//         adcDataReady = false;

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();



//         //creates the number of max samples within I_zone and bounds max_samples between 1 and I_zone/conversion time (prevents divide by 0 error)
//         const size_t maxSamples = std::max<size_t>(1, static_cast<size_t>(std::floor(I_zone / conversion_time_us)));

//         //creates array of doubles of size max_samples; 
//         double* errorBuffer = new double[maxSamples]();

//         //index
//         size_t indx = 0;

//         //current amount of samples
//         size_t num_samples = 0;

//         double integral = 0;


//         while (!isWorkerStopRequested()) {
//             // Consume the flag before performing SPI operations so that an
//             // interrupt occurring during the read is not erased afterward.
//             __disable_irq();
//             const bool ready = adcDataReady;
//             adcDataReady = false;
//             __enable_irq();

//             if (!ready) {
//                 __WFE();
//                 continue;
//             }

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;


//             //checks if num_samples >= maxSamples. if it is then it subtracts the contribution of the older samples from the integral
//             //if not, then it just adds one to num_samples
//             if (num_samples >= maxSamples) {
//                 integral -= errorBuffer[indx] * dt_microseconds;
//             } else {
//                 num_samples++;
//             }

//             //updates the integral
//             integral += error * dt_microseconds;


//             //this just assigns a slot in errorBuffer to the new error.
//             errorBuffer[indx] = error;

//             //this just increments the index but since it is modulo it does a wraparound (indx <-- indx mod maxSamples)
//             indx = (indx + 1) % maxSamples;




//             const double proportional = k_p * error;
//             const double integralOutput = k_i * integral;
//             const double unconstrainedOutput =
//                 proportional + integralOutput;

//             const double lower = DACController::getLowerBound(0);
//             const double upper = DACController::getUpperBound(0);
//             const double dacOutput =
//                 std::fmin(upper, std::fmax(lower, unconstrainedOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
 
//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // Optional ADC telemetry:
//             double packet[1] = {integral};
//             sendVoltageFrameToGateway(packet, 1);
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         adcDataReady = false;
//         clearWorkerStopRequest();

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }





// most recent of the code; does work for the sine wave for certain frequencies. integrates from t-I_zone to t but doesn ot have cicular buffer.
// namespace {
//     volatile bool adcDataReady = false;

//     void adcReadDataReadyISR() {
//         adcDataReady = true;
//         __SEV();
//     }

//     // BEGIN_FEEDBACK,0.001,0.002,100,0,500 is optimal for 10 HZ
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage, double I_zone) {
    
//         const double dt_microseconds = conversion_time_us;

//         clearWorkerStopRequest();
//         adcDataReady = false;

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const size_t maxSamples = static_cast<size_t>(std::floor(I_zone / dt_microseconds));
//         std::deque<double> integralWindow;
//         double integral = 0;

//         while (!isWorkerStopRequested()) {
//             // Consume the flag before performing SPI operations so that an
//             // interrupt occurring during the read is not erased afterward.
//             __disable_irq();
//             const bool ready = adcDataReady;
//             adcDataReady = false;
//             __enable_irq();

//             if (!ready) {
//                 __WFE();
//                 continue;
//             }

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;


//             integralWindow.push_back(error);
//             integral += error * dt_microseconds;

//             while (integralWindow.size() > maxSamples) {
//                 integral -= integralWindow.front() * dt_microseconds;
//                 integralWindow.pop_front();
//             }

//             const double proportional = k_p * error;
//             const double integralOutput = k_i * integral;
//             const double unconstrainedOutput =
//                 proportional + integralOutput;

//             const double lower = DACController::getLowerBound(0);
//             const double upper = DACController::getUpperBound(0);
//             const double dacOutput =
//                 std::fmin(upper, std::fmax(lower, unconstrainedOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
 
//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // Optional ADC telemetry:
//             double packet[1] = {integral};
//             sendVoltageFrameToGateway(packet, 1);
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         adcDataReady = false;
//         clearWorkerStopRequest();

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }






//             integralWindow.push_back(error);
//             integral += error * dt_microseconds;

//             while (integralWindow.size() > maxSamples) {
//                 integral -= integralWindow.front() * dt_microseconds;
//                 integralWindow.pop_front();
//             }

//             const double proportional = k_p * error;
//             const double integralOutput = k_i * integral;
//             const double unconstrainedOutput =
//                 proportional + integralOutput;

//             const double lower = DACController::getLowerBound(0);
//             const double upper = DACController::getUpperBound(0);
//             const double dacOutput =
//                 std::fmin(upper, std::fmax(lower, unconstrainedOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
 
//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // Optional ADC telemetry:
//             double packet[1] = {integral};
//             sendVoltageFrameToGateway(packet, 1);
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         adcDataReady = false;
//         clearWorkerStopRequest();

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }





// namespace {
//     volatile bool adcDataReady = false;

//     void adcReadDataReadyISR() {
//         adcDataReady = true;
//         __SEV();
//     }

    
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage) {
//     double integral = 0.0;
//     const double dt_seconds = conversion_time_us * 1.0e-6;

//     clearWorkerStopRequest();
//     adcDataReady = false;

//     FastGpio::digitalWrite(adc_sync, LOW);

//     OperationResult timingResult =
//         ADCController::setConversionTime(0, conversion_time_us);
//     if (!timingResult.isSuccess()) {
//         return timingResult;
//     }

//     ADCController::startContinuousConversion(0);
//     ADCController::unsetRDYFN(0);

//     attachInterrupt(
//         digitalPinToInterrupt(drdy[0]),
//         adcReadDataReadyISR,
//         FALLING);

//     FastGpio::digitalWrite(adc_sync, HIGH);

//     OperationResult result = OperationResult::Success();

//         while (!isWorkerStopRequested()) {
//             // Consume the flag before performing SPI operations so that an
//             // interrupt occurring during the read is not erased afterward.
//             __disable_irq();
//             const bool ready = adcDataReady;
//             adcDataReady = false;
//             __enable_irq();

//             if (!ready) {
//                 __WFE();
//                 continue;
//             }

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = target_voltage - voltage;

//             integral += error * dt_seconds;

//             const double proportional = k_p * error;
//             const double integralOutput = k_i * integral;
//             const double unconstrainedOutput =
//                 proportional + integralOutput;

//             const double lower = DACController::getLowerBound(0);
//             const double upper = DACController::getUpperBound(0);
//             const double dacOutput =
//                 std::fmin(upper, std::fmax(lower, unconstrainedOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
 
//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // Optional ADC telemetry:
//             double packet[1] = {voltage};
//             sendVoltageFrameToGateway(packet, 1);
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         adcDataReady = false;
//         clearWorkerStopRequest();

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }


/* most recent version of the code (not ai) */
    // OperationResult beginFeedback(double k_p, double k_i, double conversion_time, double target_voltage) {
    //     double integral = 0;
    //     double delta_t = conversion_time;


    //     // set adc channel 0 conversion time to whatever conversion_time us
    //     ADCController::setConversionTime(0, conversion_time);
    //     // enable adc channel 0 continuous conversion mode
    //     ADCController::startContinuousConversion(0);
    //     // set sync active
    //     FastGpio::digitalWrite(adc_sync, HIGH);


    //     //registers the adcDataReadyISR function
    //     attachInterrupt(digitalPinToInterrupt(drdy[0]), adcReadDataReadyISR, FALLING);


    //     // reads data from conversion
    //     double packets[1] = {0};


    //     while(!isWorkerStopRequested()) {
    //         if (!adcDataReady) {
    //             __WFE();
    //             continue;
    //         }

    //         double voltage = ADCController::getVoltageData(0);
    //         double error = target_voltage - voltage;
            
    //         integral += error * delta_t;

    //         double p_gain = k_p * error;
    //         double i_gain = k_i * integral;
            
    //         double dac_output = p_gain + i_gain;

    //         if (dac_output > 10) {
    //             dac_output = 10;
    //         }
    //         if (dac_output < -10) {
    //             dac_output = -10;
    //         }


    //         DACController::setVoltage(0, dac_output);
    //     }
    //     return OperationResult::Success();
    // }




// OperationResult beginFeedback(double conversion_time) {
//         double integral = 0;
//         double delta_t = conversion_time;


//         // set adc channel 0 conversion time to whatever conversion_time us
//         ADCController::setConversionTime(0, conversion_time);
//         // enable adc channel 0 continuous conversion mode
//         ADCController::startContinuousConversion(0);
//         // set sync active
//         FastGpio::digitalWrite(adc_sync, HIGH);


//         //registers the adcDataReadyISR function
//         attachInterrupt(digitalPinToInterrupt(drdy[0]), adcReadDataReadyISR, FALLING);


//         // reads data from conversion
//         double packets[1] = {0};


//         while(!isWorkerStopRequested()) {
//             if (!adcDataReady) {
//                 __WFE();
//                 continue;
//             }

//             double voltage = ADCController::getVoltageData(0);

//             DACController::setVoltage(0, voltage);
//         }
//         return OperationResult::Success();
//     }








// namespace {

//     //setup a flag that is triggered by data ready drdy active
//     volatile bool adcDataReady = false;

//     void adcReadDataReadyISR() {
//         adcDataReady = true;
//         __SEV();
//     }

//     OperationResult beginFeedback() {
//         // set adc channel 0 conversion time to 82 us
//         ADCController::setConversionTime(0, 82);
//         // enable adc channel 0 continuous conversion mode
//         ADCController::startContinuousConversion(0);
//         // set sync active
//         FastGpio::digitalWrite(adc_sync, HIGH);


//         //registers the adcDataReadyISR function
//         attachInterrupt(digitalPinToInterrupt(drdy[0]), adcReadDataReadyISR, FALLING);


//         // reads data from conversion
//         double packets[1] = {0};

//         int numSamples = 1000; // for testing
//         int i = 0;

//         while(i <= numSamples && !isWorkerStopRequested()) {
//             if (!adcDataReady) {
//                 __WFE();
//                 continue;
//             }
//             //prints data
//             double v = ADCController::getVoltageData(0);
//             packets[0] = v;
//             sendVoltageFrameToGateway(packets, 1); 
            
//             // add line data ready false?
//             adcDataReady = false;
//             i++;
//         }
//         return OperationResult::Success();
//     }


//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// } // namespace







// //VERSION 1 pid loop code; has errors, review
// namespace {
//     volatile bool adcDataReady = false;

//     void adcReadDataReadyISR() {
//         adcDataReady = true;
//         __SEV();
//     }


//     double integral = 0;

//     double prop_gain(double k_p, double current_voltage, double target_voltage) {
//         return k_p * (target_voltage - current_voltage);
//     }

//     double int_gain(double k_i, std::vector<double> adc_readings, double conversion_time, double target_voltage) {
//         double delta_t = conversion_time;

//         for (int i = 0; i < adc_readings.size(); i++) {
//             float error = target_voltage - adc_readings[i];
//             integral += delta_t * error;
//         }

//         return k_i * integral;
//     }

//     OperationResult beginFeedback(double k_p, double k_i, double conversion_time, double target_voltage) {
//         // set adc channel 0 conversion time to whatever conversion_time us
//         ADCController::setConversionTime(0, conversion_time);
//         // enable adc channel 0 continuous conversion mode
//         ADCController::startContinuousConversion(0);
//         // set sync active
//         FastGpio::digitalWrite(adc_sync, HIGH);


//         //registers the adcDataReadyISR function
//         attachInterrupt(digitalPinToInterrupt(drdy[0]), adcReadDataReadyISR, FALLING);


//         // reads data from conversion
//         double packets[1] = {0};

//         std::vector<double> adc_readings;

//         while(!isWorkerStopRequested()) {
//             if (!adcDataReady) {
//                 __WFE();
//                 continue;
//             }
//             //prints data
//             double v = ADCController::getVoltageData(0);
//             packets[0] = v;
            
//             adc_readings.push_back(v);

//             double p_gain = prop_gain(k_p, v, target_voltage);
//             double i_gain = int_gain(k_i, adc_readings, conversion_time, target_voltage);
//             double dac_output = p_gain + i_gain;
//             dac_output = std::clamp(dac_output, DACController::getLowerBound(0), DACController::getUpperBound(0));
//             DACController::setVoltage(0, dac_output);            

//             // add line data ready false?
//             adcDataReady = false;
//         }
//         return OperationResult::Success();
//     }

// }
