//most recent working claude version, tested 08242026
// #include "../../Config.h"
// #include "macros.h"

// #include <array>
// #include <utility>

// #include "FunctionRegistry/FunctionRegistryArgumentParser.h"
// #include "FunctionRegistry/FunctionRegistryHelpers.h"
// #include "Peripherals/ADC/ADCController.h"
// #include "Commands/BufferRamps/BufferRampCommon.h"
// #include "PeripheralCommsController.h"
// #include "Utils/FastGpio.h"
// #include "Utils/TimingUtil.h"
// #include "shared_memory.h"

// #include <vector>
// #include <cmath>
// #include <algorithm>
// #include <cstdio>
// #include <cstring>
// #include <Peripherals/DAC/DACController.h>


// namespace {
//     // Counts every ADC conversion, even ones the main loop is too busy to
//     // process, so integral time and the correction phase can never slip.
//     volatile uint32_t adcSampleCount = 0;

//     void adcReadDataReadyISR() {
//         adcSampleCount++;
//         __SEV();
//     }

//     // =========================== how this works ===========================
//     // Layer 1 -- incremental PI. Each sample the DAC output STEPS by
//     //     k_i * error + k_p * (error - previous error).
//     // Because the step (not the output) is proportional to the error, this
//     // is a true integrator: any persistent error keeps pushing the output
//     // until it is gone. k_i is dimensionless -- the fraction of the
//     // remaining error removed per sample. Stability requires roughly
//     // (k_i + k_p) * G < 1; there is no benefit past that, and a first-order
//     // loop leaves a residual of about (2*pi*f*Ts/k_i) of the disturbance at
//     // frequency f (Ts = conversion time).
//     //
//     // Layer 2 -- repetitive feedforward, enabled with k_rep > 0. To beat the
//     // first-order rolloff for PERIODIC disturbances, the period is measured
//     // from zero crossings of the reconstructed disturbance
//     //     ref = error + (last DAC output)  ~  G*A,
//     // which stays visible even after the error has been cancelled (unlike
//     // the error itself). One correction slot is kept per sample of the
//     // period, and each slot is nudged by k_rep * error every pass, so after
//     // a few tens of periods the buffer holds whatever waveform -- sine,
//     // square, anything periodic -- cancels the disturbance. The correction
//     // is played rep_lead_us early to compensate total loop delay.
//     //
//     // Noise handling: a "gear-shift" factor (errAmp / refAmp, clamped to
//     // [0.05, 1]) throttles the learning rate, phase resync, and period
//     // tracking as the residual approaches the noise floor, so ADC noise is
//     // not endlessly copied into the correction buffer and crossing jitter
//     // stops modulating the phase. It shifts back up on its own whenever the
//     // disturbance changes and the error regrows.
//     // ======================================================================

//     // Longest learnable period in samples (64 KB of float slots).
//     // At 82 us conversion time this reaches down to ~0.8 Hz.
//     constexpr size_t kMaxPeriodSamples = 16384;
//     // Longest period accepted at lock. The tracker may follow generator
//     // drift up to +10% past the locked period before re-measuring, so:
//     // kMaxLockPeriod * 1.10 + 2 <= kMaxPeriodSamples.
//     constexpr size_t kMaxLockPeriod = (kMaxPeriodSamples - 2) * 100 / 110;
//     // Crossing-to-crossing intervals that must agree before locking.
//     constexpr size_t kIntervalsNeeded = 8;
//     // Learning is spread over 5 adjacent slots (binomial weights) so it
//     // rolls off at high harmonics, where loop phase lag would turn learning
//     // into ringing -- the dominant square-wave noise source.
//     constexpr double kQ[5] = {1.0/16, 4.0/16, 6.0/16, 4.0/16, 1.0/16};
//     // Per-period decay of stored slots: bleeds off accumulated noise at the
//     // cost of a steady-state residual ~(leak/k_rep) of the disturbance.
//     constexpr float kLeakPerPeriod = 5e-4f;

//     // On stop, the command's result message reports the mean absolute
//     // distance of the ADC reading from the target (in mV) and its variance
//     // (in mV^2), computed over the ENTIRE run: every conversion from the
//     // moment the command starts until stop.

//     // Rail-latch watchdog. Under an honest measurement, "DAC pinned at a
//     // rail while the error keeps pushing it further into that rail" resolves
//     // itself within milliseconds (the integrator steps back the moment the
//     // error changes sign). If it persists, the measurement chain is
//     // saturated or sign-flipped (e.g. the preamp overdriven by the railed
//     // DAC) and the loop is latched in positive feedback -- the only escape
//     // is to reset the controller state and start over.
//     constexpr double kRailLatchSeconds = 0.3;

//     // Glitch guard. A single reading whose error exceeds kGlitchMult times
//     // the recent typical error (errAmp) is more plausibly a corrupted
//     // transfer (e.g. a torn SPI read racing a conversion update) than
//     // physics -- on any plant, not just this preamp setup. The controller
//     // (PI, learner, wave detection) acts on a copy of the error bounded to
//     // that limit; the metric, the rolling capture, and the streamed frames
//     // all keep the raw value so glitches stay visible in the data. Genuine
//     // large changes reopen the clamp within ~20 ms because errAmp keeps
//     // tracking the raw |error|. kGlitchFloor keeps the loop responsive at
//     // startup before errAmp has built up.
//     constexpr double kGlitchMult = 8.0;
//     constexpr double kGlitchFloor = 0.01;  // volts

//     // Telemetry for host-side collection (data = da.begin_feedback()): the
//     // first kTelemFrames conversions each send one binary voltage frame of
//     // [adc_voltage, dac_output, monitor_voltage] to the gateway, which
//     // forwards it as 3 x float32 (little-endian) on USB. After kTelemFrames
//     // frames the control loop keeps running but nothing more is streamed.
//     // The host must read kTelemFrames * 3 * 4 bytes.
//     constexpr uint32_t kTelemFrames = 100000;

//     // Second ADC channel streamed alongside the loop, purely as a monitor
//     // (it never feeds the controller). It lives on the SECOND ADC board,
//     // which converts independently of board 0, so the control loop keeps
//     // its full one-conversion-per-sample rate. The shared sync pulse each
//     // iteration restarts both boards together; the monitor's data register
//     // is read whenever channel 0's conversion completes, so at equal
//     // conversion times it is at most one conversion stale.
//     constexpr int kMonitorChannel = 4;

//     // The LAST kArrayReadings ADC readings (a rolling buffer, so the most
//     // recent ~0.25 s at 82 us) are printed when the run stops as a
//     // copy/pastable Python-style array (adc_readings = [...]) right before
//     // the mean/variance result line, oldest reading first.
//     constexpr uint32_t kArrayReadings = 3000;

//     // Arguments:
//     // k_p:         dimensionless, step gain on the CHANGE in error. Extra
//     //              kick on fast edges. 0 is fine; keep k_p + k_i < ~0.5.
//     // k_i:         dimensionless, fraction of the remaining error removed
//     //              per sample. The main knob. Start 0.1.
//     // k_rep:       repetitive learning rate per period. 0 disables the
//     //              learning layer (plain PI). Start 0.05.
//     // rep_lead_us: how many us early the learned correction is played, to
//     //              compensate total loop delay. A property of the loop, NOT
//     //              of the wave -- tune once (start ~2x conversion time,
//     //              sweep for minimum residual).
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage,
//                               double k_rep, double rep_lead_us) {

//         const bool repEnabled = (k_rep != 0.0);
//         const double leadSamples =
//             std::fmax(0.0, rep_lead_us) / conversion_time_us;

//         clearWorkerStopRequest();

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }
//         timingResult =
//             ADCController::setConversionTime(kMonitorChannel,
//                                              conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::startContinuousConversion(kMonitorChannel);
//         ADCController::unsetRDYFN(0);

//         adcSampleCount = 0;
//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const double lower = DACController::getLowerBound(0);
//         const double upper = DACController::getUpperBound(0);

//         // --- incremental PI state ---
//         double u = 0.0;             // PI accumulator (integrator output)
//         double prevError = 0.0;

//         // --- disturbance reconstruction / period detection state ---
//         double prevDac = 0.0;
//         double refMean = 0.0;       // slow EMA removes any DC offset of ref
//         double refAmp = 0.0;        // EMA of |ref - refMean|
//         double errAmp = 0.0;        // EMA of |error|, drives the gear-shift
//         bool armed = false;
//         uint32_t samplesSinceCross = 0;
//         uint32_t intervals[kIntervalsNeeded] = {0};
//         size_t numIntervals = 0;

//         // --- repetitive controller state ---
//         std::vector<float> corr(repEnabled ? kMaxPeriodSamples : 0, 0.0f);
//         bool locked = false;
//         double period = 0.0;        // tracked period, fractional samples
//         double lockedPeriod = 0.0;  // period at lock time
//         double phase = 0.0;
//         double leadF = 0.0;
//         uint32_t badResyncs = 0;

//         uint32_t lastCount = 0;
//         uint32_t telemFramesSent = 0;

//         // --- rolling ADC capture for the end-of-run array printout ---
//         std::vector<float> capBuf(kArrayReadings, 0.0f);
//         uint32_t capIdx = 0;         // next write position
//         bool capFull = false;        // wrapped at least once?

//         // --- whole-run error metric ---
//         double absErrSum = 0.0;
//         double absErrSqSum = 0.0;    // for the variance of |error|
//         uint64_t metricCount = 0;    // conversions accumulated into the sum

//         // --- rail-latch watchdog state ---
//         const uint32_t railLimit = static_cast<uint32_t>(
//             kRailLatchSeconds * 1.0e6 / conversion_time_us);
//         uint32_t railSamples = 0;
//         uint32_t railResets = 0;

//         while (!isWorkerStopRequested()) {
//             const uint32_t delta = adcSampleCount - lastCount;
//             if (delta == 0) {
//                 __WFE();
//                 continue;
//             }

//             lastCount += delta;

//             FastGpio::digitalWrite(adc_sync, LOW);
//             delayMicroseconds(20);
//             FastGpio::digitalWrite(adc_sync, HIGH);

//             const double voltage = ADCController::getVoltageData(0);
//             const double monitorVoltage =
//                 ADCController::getVoltageData(kMonitorChannel);
//             const double error = voltage - target_voltage;

//             // rolling capture: always holds the last kArrayReadings readings
//             capBuf[capIdx++] = static_cast<float>(voltage);
//             if (capIdx >= kArrayReadings) {
//                 capIdx = 0;
//                 capFull = true;
//             }

//             // ---- whole-run metric: every conversion, start to stop ----
//             {
//                 const double absErr = std::fabs(error);
//                 absErrSum += absErr * static_cast<double>(delta);
//                 absErrSqSum += absErr * absErr * static_cast<double>(delta);
//                 metricCount += delta;
//             }

//             // ---- glitch guard: bounded copy of the error for control ----
//             // (errAmp here is last iteration's value; one sample stale is
//             // fine for a plausibility bound)
//             const double errLimit = kGlitchMult * errAmp + kGlitchFloor;
//             const double cErr =
//                 std::fmin(errLimit, std::fmax(-errLimit, error));

//             // ---- Layer 1: incremental PI ----
//             // delta weights the integral step by conversions actually
//             // elapsed, so a busy loop iteration still integrates the right
//             // amount of time. Clamping the accumulator to the DAC range is
//             // the whole anti-windup story in this form.
//             u += k_i * cErr * static_cast<double>(delta)
//                + k_p * (cErr - prevError);
//             prevError = cErr;
//             u = std::fmin(upper, std::fmax(lower, u));

//             double repOutput = 0.0;

//             // ---- wave detection (drives the learning layer) ----
//             // Reconstructed disturbance: does NOT shrink as the loop
//             // converges, so crossings keep marking periods forever.
//             const double ref = cErr + prevDac;
//             refMean += (ref - refMean) * (1.0 / 32768.0);
//             const double refC = ref - refMean;
//             refAmp += (std::fabs(refC) - refAmp) * (1.0 / 256.0);
//             errAmp += (std::fabs(error) - errAmp) * (1.0 / 256.0);

//             // rising-crossing detector with hysteresis
//             const double hyst = std::fmax(0.3 * refAmp, 1e-4);
//             bool crossing = false;
//             if (refC < -hyst) {
//                 armed = true;
//             } else if (armed && refC > hyst) {
//                 armed = false;
//                 crossing = true;
//             }
//             if (samplesSinceCross < 0xF0000000) samplesSinceCross += delta;

//             if (repEnabled) {
//                 // Gear-shift: while the residual is large (acquisition, or
//                 // the waveform just changed) run at full speed. As the
//                 // residual converges toward the noise floor, throttle the
//                 // learning rate, the phase resync, and the period tracking
//                 // together -- so ADC noise stops being copied into the
//                 // correction buffer and detection jitter stops kicking the
//                 // phase. Recovers automatically when the error regrows.
//                 const double gear = std::fmax(0.05, std::fmin(
//                     1.0, errAmp / (0.05 * refAmp + 1e-9)));

//                 if (!locked) {
//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         if (interval >= 8 && interval <= kMaxLockPeriod) {
//                             intervals[numIntervals % kIntervalsNeeded] = interval;
//                             numIntervals++;
//                             if (numIntervals >= kIntervalsNeeded) {
//                                 uint32_t mn = intervals[0], mx = intervals[0];
//                                 uint64_t sum = 0;
//                                 for (size_t i = 0; i < kIntervalsNeeded; i++) {
//                                     mn = std::min(mn, intervals[i]);
//                                     mx = std::max(mx, intervals[i]);
//                                     sum += intervals[i];
//                                 }
//                                 // all intervals within ~12% of each other
//                                 if (mx * 100 <= mn * 112) {
//                                     period = static_cast<double>(sum) /
//                                              kIntervalsNeeded;
//                                     lockedPeriod = period;
//                                     const size_t cap = std::min(
//                                         kMaxPeriodSamples,
//                                         static_cast<size_t>(
//                                             std::ceil(period * 1.10)) + 2);
//                                     std::fill(corr.begin(),
//                                               corr.begin() + cap, 0.0f);
//                                     leadF = std::fmod(leadSamples, period);
//                                     phase = 0.0;  // at a crossing right now
//                                     badResyncs = 0;
//                                     locked = true;
//                                 }
//                             }
//                         } else {
//                             numIntervals = 0;
//                         }
//                     }
//                 } else {
//                     // advance phase by conversions actually elapsed
//                     phase += static_cast<double>(delta);
//                     while (phase >= period) phase -= period;

//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         const double ratio =
//                             static_cast<double>(interval) / period;
//                         if (ratio > 0.7 && ratio < 1.3) {
//                             badResyncs = 0;
//                             // track slow generator drift
//                             period += 0.1 * gear *
//                                       (static_cast<double>(interval) -
//                                        period);
//                             if (std::fabs(period - lockedPeriod) >
//                                 0.10 * lockedPeriod) {
//                                 // period moved too far: re-measure cleanly
//                                 locked = false;
//                                 numIntervals = 0;
//                             } else {
//                                 // crossings happen every period, so a half-
//                                 // step resync converges fast while still
//                                 // averaging out detection jitter
//                                 const double d =
//                                     (phase <= 0.5 * period)
//                                         ? phase
//                                         : phase - period;
//                                 phase -= 0.5 * gear * d;
//                                 if (phase < 0.0) phase += period;
//                                 if (phase >= period) phase -= period;
//                             }
//                         } else if (interval >= 8 && ++badResyncs >= 4) {
//                             // frequency changed outright: re-measure
//                             locked = false;
//                             numIntervals = 0;
//                         }
//                     }

//                     if (locked) {
//                         const int L = static_cast<int>(std::ceil(period));
//                         const int li = static_cast<int>(phase);

//                         // leak: each slot decays once per period. Scaled by
//                         // gear so the leak-vs-learning balance (and thus the
//                         // steady-state residual) is gear-independent.
//                         corr[static_cast<size_t>(li)] *= static_cast<float>(
//                             1.0 - kLeakPerPeriod * gear);

//                         // smoothed learning, clamped to the DAC range
//                         for (int o = -2; o <= 2; ++o) {
//                             const size_t j = static_cast<size_t>(
//                                 (li + o + L) % L);
//                             const double updated =
//                                 corr[j] + kQ[o + 2] * k_rep * gear * cErr;
//                             corr[j] = static_cast<float>(std::fmin(
//                                 upper, std::fmax(lower, updated)));
//                         }

//                         // play the correction leadF samples early,
//                         // interpolating between slots
//                         double po = phase + leadF;
//                         while (po >= period) po -= period;
//                         const int i0 = static_cast<int>(po);
//                         const int i1 = (i0 + 1 < L) ? i0 + 1 : 0;
//                         const double frac = po - static_cast<double>(i0);
//                         repOutput =
//                             corr[static_cast<size_t>(i0)] * (1.0 - frac) +
//                             corr[static_cast<size_t>(i1)] * frac;
//                     }
//                 }
//             }

//             const double dacOutput = std::fmin(
//                 upper, std::fmax(lower, u + repOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
//             prevDac = dacOutput;

//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // ---- rail-latch watchdog ----
//             const bool pushingIntoRail =
//                 (dacOutput >= upper && error > 0.0) ||
//                 (dacOutput <= lower && error < 0.0);
//             if (pushingIntoRail) {
//                 railSamples += delta;
//             } else {
//                 railSamples = 0;
//             }
//             if (railSamples > railLimit) {
//                 railSamples = 0;
//                 railResets++;
//                 // Full controller reset: integrator, learned correction,
//                 // wave lock, and the reconstruction's DC estimate (which
//                 // absorbed the bogus railed readings and would suppress
//                 // crossing detection for seconds if kept).
//                 u = 0.0;
//                 if (repEnabled) {
//                     std::fill(corr.begin(), corr.end(), 0.0f);
//                 }
//                 locked = false;
//                 numIntervals = 0;
//                 badResyncs = 0;
//                 refMean = 0.0;
//                 armed = false;
//                 samplesSinceCross = 0;
//                 // Only send the warning once binary telemetry has finished
//                 // streaming: the gateway puts text and voltage frames on the
//                 // same USB stream, so text sent mid-stream would be parsed by
//                 // the host as float32 garbage. During streaming the latch is
//                 // still counted and reported in the end-of-run summary.
//                 if (telemFramesSent >= kTelemFrames) {
//                     static const char kLatchMsg[] =
//                         "FEEDBACK: rail latch detected (DAC pinned while the "
//                         "error kept pushing into the rail) - controller reset. "
//                         "Check preamp/ADC input range.";
//                     sendTextToGateway(kLatchMsg, sizeof(kLatchMsg));
//                 }
//             }

//             // sends the first kTelemFrames points to the gateway so that
//             // when the host calls da.begin_feedback(params) it receives
//             // kTelemFrames frames of
//             // [voltage (adc reading), dacOutput, monitorVoltage (ch 1)]
//             if (telemFramesSent < kTelemFrames) {
//                 const double frame[3] = {voltage, dacOutput, monitorVoltage};
//                 if (sendVoltageFrameToGateway(frame, 3)) {
//                     telemFramesSent++;
//                 }
//             }
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         ADCController::idleMode(kMonitorChannel);
//         clearWorkerStopRequest();

//         // ---- print the last captured ADC readings as a copy/pastable
//         // array, oldest first. Multi-line, but valid Python as-is: paste
//         // everything from "adc_readings = [" through "]" into a script. ----
//         const uint32_t capCount = capFull ? kArrayReadings : capIdx;
//         if (capCount > 0) {
//             auto sendLine = [](const char* s) {
//                 const size_t len = strlen(s) + 1;
//                 // the gateway drains within microseconds; bounded retries so
//                 // a stalled gateway can't hang the command forever
//                 for (uint32_t tries = 0; tries < 1000000; ++tries) {
//                     if (sendTextToGateway(s, len)) return;
//                 }
//             };
//             sendLine("adc_readings = [");
//             char line[224];
//             const uint32_t start = capFull ? capIdx : 0;
//             uint32_t pos = 0;
//             while (pos < capCount) {
//                 size_t off = 0;
//                 while (pos < capCount && off < 200) {
//                     const uint32_t idx = (start + pos) % kArrayReadings;
//                     off += snprintf(line + off, sizeof(line) - off, "%.6f,",
//                                     static_cast<double>(capBuf[idx]));
//                     pos++;
//                 }
//                 sendLine(line);
//             }
//             sendLine("]");
//         }

//         if (result.isSuccess()) {
//             if (metricCount > 0) {
//                 const double n = static_cast<double>(metricCount);
//                 const double meanV = absErrSum / n;
//                 // population variance of |error|; clamped at 0 to absorb
//                 // floating-point rounding. Converted V^2 -> mV^2.
//                 const double varMv2 = std::fmax(
//                     0.0, absErrSqSum / n - meanV * meanV) * 1.0e6;
//                 String msg =
//                     String("the absolute average distance (in milivolts) is: ") +
//                     String(meanV * 1000.0, 4) +
//                     String(", the variance (in milivolts^2) is: ") +
//                     String(varMv2, 4);
//                 if (railResets > 0) {
//                     msg += String(", WARNING: ") + String(railResets) +
//                            String(" rail-latch reset(s) occurred");
//                 }
//                 result = OperationResult::Success(msg);
//             } else {
//                 result = OperationResult::Success(
//                     "the absolute average distance (in milivolts) is: "
//                     "not measured (no conversions processed)");
//             }
//         }

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }

//mark code fixup - get graphs for your code and then try marks code (onnly if u understand the changes made) - then stats compare

// namespace {
//     // Counts every ADC conversion, even ones the main loop is too busy to
//     // process, so integral time and the correction phase can never slip.
//     volatile uint32_t adcSampleCount = 0;

//     void adcReadDataReadyISR() {
//         adcSampleCount++;
//         __SEV();
//     }

//     // =========================== how this works ===========================
    
//     // Layer 1 -- incremental PI. Each sample the DAC output STEPS by
//     //     k_i * error + k_p * (error - previous error).
//     // Because the step (not the output) is proportional to the error, this
//     // is a true integrator: any persistent error keeps pushing the output
//     // until it is gone. k_i is dimensionless -- the fraction of the
//     // remaining error removed per sample. Stability requires roughly
//     // (k_i + k_p) * G < 1; there is no benefit past that, and a first-order
//     // loop leaves a residual of about (2*pi*f*Ts/k_i) of the disturbance at
//     // frequency f (Ts = conversion time).
//     //
//     // Layer 2 -- repetitive feedforward, enabled with k_rep > 0. To beat the
//     // first-order rolloff for PERIODIC disturbances, the period is measured
//     // from zero crossings of the reconstructed disturbance
//     //     ref = error + (last DAC output)  ~  G*A,
//     // which stays visible even after the error has been cancelled (unlike
//     // the error itself). One correction slot is kept per sample of the
//     // period, and each slot is nudged by k_rep * error every pass, so after
//     // a few tens of periods the buffer holds whatever waveform -- sine,
//     // square, anything periodic -- cancels the disturbance. The correction
//     // is played rep_lead_us early to compensate total loop delay.
//     //
//     // Noise handling: a "gear-shift" factor (errAmp / refAmp, clamped to
//     // [0.05, 1]) throttles the learning rate, phase resync, and period
//     // tracking as the residual approaches the noise floor, so ADC noise is
//     // not endlessly copied into the correction buffer and crossing jitter
//     // stops modulating the phase. It shifts back up on its own whenever the
//     // disturbance changes and the error regrows.
//     // ======================================================================

//     // Longest learnable period in samples (64 KB of float slots).
//     // At 82 us conversion time this reaches down to ~0.8 Hz.
//     constexpr size_t kMaxPeriodSamples = 16384;
//     // Longest period accepted at lock. The tracker may follow generator
//     // drift up to +10% past the locked period before re-measuring, so:
//     // kMaxLockPeriod * 1.10 + 2 <= kMaxPeriodSamples.
//     constexpr size_t kMaxLockPeriod = (kMaxPeriodSamples - 2) * 100 / 110;
//     // Crossing-to-crossing intervals that must agree before locking.
//     constexpr size_t kIntervalsNeeded = 8;
//     // Learning is spread over 5 adjacent slots (binomial weights) so it
//     // rolls off at high harmonics, where loop phase lag would turn learning
//     // into ringing -- the dominant square-wave noise source.
//     constexpr double kQ[5] = {1.0/16, 4.0/16, 6.0/16, 4.0/16, 1.0/16};
//     // Per-period decay of stored slots: bleeds off accumulated noise at the
//     // cost of a steady-state residual ~(leak/k_rep) of the disturbance.
//     constexpr float kLeakPerPeriod = 5e-4f;

//     // Telemetry packet for real-time plotting, sent every 100th sample:
//     //   [0] adc voltage  = what the ADC reads (should converge to target)
//     //   [1] dac_out      = what was written to the DAC

//     // On stop, the command's result message reports the mean absolute
//     // distance of the ADC reading from the target (in mV) and its variance
//     // (in mV^2), computed over the ENTIRE run: every conversion from the
//     // moment the command starts until stop.

//     // Rail-latch watchdog. Under an honest measurement, "DAC pinned at a
//     // rail while the error keeps pushing it further into that rail" resolves
//     // itself within milliseconds (the integrator steps back the moment the
//     // error changes sign). If it persists, the measurement chain is
//     // saturated or sign-flipped (e.g. the preamp overdriven by the railed
//     // DAC) and the loop is latched in positive feedback -- the only escape
//     // is to reset the controller state and start over.
//     constexpr double kRailLatchSeconds = 0.3;

//     // Glitch guard. A single reading whose error exceeds kGlitchMult times
//     // the recent typical error (errAmp) is more plausibly a corrupted
//     // transfer (e.g. a torn SPI read racing a conversion update) than
//     // physics -- on any plant, not just this preamp setup. The controller
//     // (PI, learner, wave detection) acts on a copy of the error bounded to
//     // that limit; the metric, the rolling capture, and the streamed frames
//     // all keep the raw value so glitches stay visible in the data. Genuine
//     // large changes reopen the clamp within ~20 ms because errAmp keeps
//     // tracking the raw |error|. kGlitchFloor keeps the loop responsive at
//     // startup before errAmp has built up.
//     constexpr double kGlitchMult = 8.0;
//     constexpr double kGlitchFloor = 0.01;  // volts

//     // Telemetry for host-side collection (data = da.begin_feedback()):
//     // every 100th conversion, one binary voltage frame of
//     // [adc_voltage, dac_output] goes to the gateway, which forwards it as
//     // 2 x float32 (little-endian) on USB. Streaming stops for good after
//     // kTelemFrames frames (kTelemFrames * 2 float32s = 48000 bytes total,
//     // spanning ~49 s at 82 us); the control loop itself keeps running.
//     constexpr uint32_t kTelemFrames = 100000;

//     // The LAST kArrayReadings ADC readings (a rolling buffer, so the most
//     // recent ~0.25 s at 82 us) are printed when the run stops as a
//     // copy/pastable Python-style array (adc_readings = [...]) right before
//     // the mean/variance result line, oldest reading first.
//     constexpr uint32_t kArrayReadings = 3000;

//     // Arguments:
//     // k_p:         dimensionless, step gain on the CHANGE in error. Extra
//     //              kick on fast edges. 0 is fine; keep k_p + k_i < ~0.5.
//     // k_i:         dimensionless, fraction of the remaining error removed
//     //              per sample. The main knob. Start 0.1.
//     // k_rep:       repetitive learning rate per period. 0 disables the
//     //              learning layer (plain PI). Start 0.05.
//     // rep_lead_us: how many us early the learned correction is played, to
//     //              compensate total loop delay. A property of the loop, NOT
//     //              of the wave -- tune once (start ~2x conversion time,
//     //              sweep for minimum residual).
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage,
//                               double k_rep, double rep_lead_us) {

//         const bool repEnabled = (k_rep != 0.0);
//         const double leadSamples =
//             std::fmax(0.0, rep_lead_us) / conversion_time_us;

//         clearWorkerStopRequest();

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         adcSampleCount = 0;
//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const double lower = DACController::getLowerBound(0);
//         const double upper = DACController::getUpperBound(0);

//         // --- incremental PI state ---
//         double u = 0.0;             // PI accumulator (integrator output)
//         double prevError = 0.0;

//         // --- disturbance reconstruction / period detection state ---
//         double prevDac = 0.0;
//         double refMean = 0.0;       // slow EMA removes any DC offset of ref
//         double refAmp = 0.0;        // EMA of |ref - refMean|
//         double errAmp = 0.0;        // EMA of |error|, drives the gear-shift
//         bool armed = false;
//         uint32_t samplesSinceCross = 0;
//         uint32_t intervals[kIntervalsNeeded] = {0};
//         size_t numIntervals = 0;

//         // --- repetitive controller state ---
//         std::vector<float> corr(repEnabled ? kMaxPeriodSamples : 0, 0.0f);
//         bool locked = false;
//         double period = 0.0;        // tracked period, fractional samples
//         double lockedPeriod = 0.0;  // period at lock time
//         double phase = 0.0;
//         double leadF = 0.0;
//         uint32_t badResyncs = 0;

//         uint32_t lastCount = 0;
//         uint32_t telemCounter = 0;
//         uint32_t telemFramesSent = 0;

//         // --- rolling ADC capture for the end-of-run array printout ---
//         std::vector<float> capBuf(kArrayReadings, 0.0f);
//         uint32_t capIdx = 0;         // next write position
//         bool capFull = false;        // wrapped at least once?

//         // --- whole-run error metric ---
//         double absErrSum = 0.0;
//         double absErrSqSum = 0.0;    // for the variance of |error|
//         uint64_t metricCount = 0;    // conversions accumulated into the sum

//         // --- rail-latch watchdog state ---
//         const uint32_t railLimit = static_cast<uint32_t>(
//             kRailLatchSeconds * 1.0e6 / conversion_time_us);
//         uint32_t railSamples = 0;
//         uint32_t railResets = 0;

//         while (!isWorkerStopRequested()) {
//             __WFE();
//             delayMicroseconds(10);
//             const uint32_t delta = adcSampleCount - lastCount;
//             // if (delta == 0) {
//             //     __WFE();
//             //     continue;
//             // }
//             lastCount += delta;

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;

//             // rolling capture: always holds the last kArrayReadings readings
//             capBuf[capIdx++] = static_cast<float>(voltage);
//             if (capIdx >= kArrayReadings) {
//                 capIdx = 0;
//                 capFull = true;
//             }

//             // ---- whole-run metric: every conversion, start to stop ----
//             {
//                 const double absErr = std::fabs(error);
//                 absErrSum += absErr * static_cast<double>(delta);
//                 absErrSqSum += absErr * absErr * static_cast<double>(delta);
//                 metricCount += delta;
//             }

//             // ---- glitch guard: bounded copy of the error for control ----
//             // (errAmp here is last iteration's value; one sample stale is
//             // fine for a plausibility bound)
//             const double errLimit = kGlitchMult * errAmp + kGlitchFloor;
//             const double cErr =
//                 std::fmin(errLimit, std::fmax(-errLimit, error));

//             // ---- Layer 1: incremental PI ----
//             // delta weights the integral step by conversions actually
//             // elapsed, so a busy loop iteration still integrates the right
//             // amount of time. Clamping the accumulator to the DAC range is
//             // the whole anti-windup story in this form.
//             u += k_i * cErr * static_cast<double>(delta)
//                + k_p * (cErr - prevError);
//             prevError = cErr;
//             u = std::fmin(upper, std::fmax(lower, u));

//             double repOutput = 0.0;

//             // ---- wave detection (drives the learning layer) ----
//             // Reconstructed disturbance: does NOT shrink as the loop
//             // converges, so crossings keep marking periods forever.
//             const double ref = cErr + prevDac;
//             refMean += (ref - refMean) * (1.0 / 32768.0);
//             const double refC = ref - refMean;
//             refAmp += (std::fabs(refC) - refAmp) * (1.0 / 256.0);
//             errAmp += (std::fabs(error) - errAmp) * (1.0 / 256.0);

//             // rising-crossing detector with hysteresis
//             const double hyst = std::fmax(0.3 * refAmp, 1e-4);
//             bool crossing = false;
//             if (refC < -hyst) {
//                 armed = true;
//             } else if (armed && refC > hyst) {
//                 armed = false;
//                 crossing = true;
//             }
//             if (samplesSinceCross < 0xF0000000) samplesSinceCross += delta;

//             if (repEnabled) {
//                 // Gear-shift: while the residual is large (acquisition, or
//                 // the waveform just changed) run at full speed. As the
//                 // residual converges toward the noise floor, throttle the
//                 // learning rate, the phase resync, and the period tracking
//                 // together -- so ADC noise stops being copied into the
//                 // correction buffer and detection jitter stops kicking the
//                 // phase. Recovers automatically when the error regrows.
//                 const double gear = std::fmax(0.05, std::fmin(
//                     1.0, errAmp / (0.05 * refAmp + 1e-9)));

//                 if (!locked) {
//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         if (interval >= 8 && interval <= kMaxLockPeriod) {
//                             intervals[numIntervals % kIntervalsNeeded] = interval;
//                             numIntervals++;
//                             if (numIntervals >= kIntervalsNeeded) {
//                                 uint32_t mn = intervals[0], mx = intervals[0];
//                                 uint64_t sum = 0;
//                                 for (size_t i = 0; i < kIntervalsNeeded; i++) {
//                                     mn = std::min(mn, intervals[i]);
//                                     mx = std::max(mx, intervals[i]);
//                                     sum += intervals[i];
//                                 }
//                                 // all intervals within ~12% of each other
//                                 if (mx * 100 <= mn * 112) {
//                                     period = static_cast<double>(sum) /
//                                              kIntervalsNeeded;
//                                     lockedPeriod = period;
//                                     const size_t cap = std::min(
//                                         kMaxPeriodSamples,
//                                         static_cast<size_t>(
//                                             std::ceil(period * 1.10)) + 2);
//                                     std::fill(corr.begin(),
//                                               corr.begin() + cap, 0.0f);
//                                     leadF = std::fmod(leadSamples, period);
//                                     phase = 0.0;  // at a crossing right now
//                                     badResyncs = 0;
//                                     locked = true;
//                                 }
//                             }
//                         } else {
//                             numIntervals = 0;
//                         }
//                     }
//                 } else {
//                     // advance phase by conversions actually elapsed
//                     phase += static_cast<double>(delta);
//                     while (phase >= period) phase -= period;

//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         const double ratio =
//                             static_cast<double>(interval) / period;
//                         if (ratio > 0.7 && ratio < 1.3) {
//                             badResyncs = 0;
//                             // track slow generator drift
//                             period += 0.1 * gear *
//                                       (static_cast<double>(interval) -
//                                        period);
//                             if (std::fabs(period - lockedPeriod) >
//                                 0.10 * lockedPeriod) {
//                                 // period moved too far: re-measure cleanly
//                                 locked = false;
//                                 numIntervals = 0;
//                             } else {
//                                 // crossings happen every period, so a half-
//                                 // step resync converges fast while still
//                                 // averaging out detection jitter
//                                 const double d =
//                                     (phase <= 0.5 * period)
//                                         ? phase
//                                         : phase - period;
//                                 phase -= 0.5 * gear * d;
//                                 if (phase < 0.0) phase += period;
//                                 if (phase >= period) phase -= period;
//                             }
//                         } else if (interval >= 8 && ++badResyncs >= 4) {
//                             // frequency changed outright: re-measure
//                             locked = false;
//                             numIntervals = 0;
//                         }
//                     }

//                     if (locked) {
//                         const int L = static_cast<int>(std::ceil(period));
//                         const int li = static_cast<int>(phase);

//                         // leak: each slot decays once per period. Scaled by
//                         // gear so the leak-vs-learning balance (and thus the
//                         // steady-state residual) is gear-independent.
//                         corr[static_cast<size_t>(li)] *= static_cast<float>(
//                             1.0 - kLeakPerPeriod * gear);

//                         // smoothed learning, clamped to the DAC range
//                         for (int o = -2; o <= 2; ++o) {
//                             const size_t j = static_cast<size_t>(
//                                 (li + o + L) % L);
//                             const double updated =
//                                 corr[j] + kQ[o + 2] * k_rep * gear * cErr;
//                             corr[j] = static_cast<float>(std::fmin(
//                                 upper, std::fmax(lower, updated)));
//                         }

//                         // play the correction leadF samples early,
//                         // interpolating between slots
//                         double po = phase + leadF;
//                         while (po >= period) po -= period;
//                         const int i0 = static_cast<int>(po);
//                         const int i1 = (i0 + 1 < L) ? i0 + 1 : 0;
//                         const double frac = po - static_cast<double>(i0);
//                         repOutput =
//                             corr[static_cast<size_t>(i0)] * (1.0 - frac) +
//                             corr[static_cast<size_t>(i1)] * frac;
//                     }
//                 }
//             }

//             const double dacOutput = std::fmin(
//                 upper, std::fmax(lower, u + repOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
//             prevDac = dacOutput;

//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // ---- rail-latch watchdog ----
//             const bool pushingIntoRail =
//                 (dacOutput >= upper && error > 0.0) ||
//                 (dacOutput <= lower && error < 0.0);
//             if (pushingIntoRail) {
//                 railSamples += delta;
//             } else {
//                 railSamples = 0;
//             }
//             if (railSamples > railLimit) {
//                 railSamples = 0;
//                 railResets++;
//                 // Full controller reset: integrator, learned correction,
//                 // wave lock, and the reconstruction's DC estimate (which
//                 // absorbed the bogus railed readings and would suppress
//                 // crossing detection for seconds if kept).
//                 u = 0.0;
//                 if (repEnabled) {
//                     std::fill(corr.begin(), corr.end(), 0.0f);
//                 }
//                 locked = false;
//                 numIntervals = 0;
//                 badResyncs = 0;
//                 refMean = 0.0;
//                 armed = false;
//                 samplesSinceCross = 0;
//                 static const char kLatchMsg[] =
//                     "FEEDBACK: rail latch detected (DAC pinned while the "
//                     "error kept pushing into the rail) - controller reset. "
//                     "Check preamp/ADC input range.";
//                 sendTextToGateway(kLatchMsg, sizeof(kLatchMsg));
//             }

//             // sends the first 6000 (or whatever kTelemFrames is) points to the gateway so that when i call da.begin_feedback(params) it sends
//             //6000 values of votlage (adc reading) and dacOutput to the gateway
//             if (telemFramesSent < kTelemFrames) {
//                 const double frame[2] = {voltage, dacOutput};
//                 if (sendVoltageFrameToGateway(frame, 2)) {
//                     telemFramesSent++;
//                 }
//             }
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         clearWorkerStopRequest();

//         // ---- print the last captured ADC readings as a copy/pastable
//         // array, oldest first. Multi-line, but valid Python as-is: paste
//         // everything from "adc_readings = [" through "]" into a script. ----
//         const uint32_t capCount = capFull ? kArrayReadings : capIdx;
//         if (capCount > 0) {
//             auto sendLine = [](const char* s) {
//                 const size_t len = strlen(s) + 1;
//                 // the gateway drains within microseconds; bounded retries so
//                 // a stalled gateway can't hang the command forever
//                 for (uint32_t tries = 0; tries < 1000000; ++tries) {
//                     if (sendTextToGateway(s, len)) return;
//                 }
//             };
//             sendLine("adc_readings = [");
//             char line[224];
//             const uint32_t start = capFull ? capIdx : 0;
//             uint32_t pos = 0;
//             while (pos < capCount) {
//                 size_t off = 0;
//                 while (pos < capCount && off < 200) {
//                     const uint32_t idx = (start + pos) % kArrayReadings;
//                     off += snprintf(line + off, sizeof(line) - off, "%.6f,",
//                                     static_cast<double>(capBuf[idx]));
//                     pos++;
//                 }
//                 sendLine(line);
//             }
//             sendLine("]");
//         }

//         if (result.isSuccess()) {
//             if (metricCount > 0) {
//                 const double n = static_cast<double>(metricCount);
//                 const double meanV = absErrSum / n;
//                 // population variance of |error|; clamped at 0 to absorb
//                 // floating-point rounding. Converted V^2 -> mV^2.
//                 const double varMv2 = std::fmax(
//                     0.0, absErrSqSum / n - meanV * meanV) * 1.0e6;
//                 String msg =
//                     String("the absolute average distance (in milivolts) is: ") +
//                     String(meanV * 1000.0, 4) +
//                     String(", the variance (in milivolts^2) is: ") +
//                     String(varMv2, 4);
//                 if (railResets > 0) {
//                     msg += String(", WARNING: ") + String(railResets) +
//                            String(" rail-latch reset(s) occurred");
//                 }
//                 result = OperationResult::Success(msg);
//             } else {
//                 result = OperationResult::Success(
//                     "the absolute average distance (in milivolts) is: "
//                     "not measured (no conversions processed)");
//             }
//         }

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }






//best claude version of the code dated 081826

// namespace {
//     // Counts every ADC conversion, even ones the main loop is too busy to
//     // process, so integral time and the correction phase can never slip.
//     volatile uint32_t adcSampleCount = 0;

//     void adcReadDataReadyISR() {
//         adcSampleCount++;
//         __SEV();
//     }

//     // =========================== how this works ===========================
//     // Setup: the preamp output is  v = G * (A - B), where A is the external
//     // disturbance (function generator) and B is our DAC output. Driving v to
//     // `target_voltage` means making B reproduce A. G is the preamp gain; it
//     // multiplies every loop gain below.
//     //
//     // Layer 1 -- incremental PI. Each sample the DAC output STEPS by
//     //     k_i * error + k_p * (error - previous error).
//     // Because the step (not the output) is proportional to the error, this
//     // is a true integrator: any persistent error keeps pushing the output
//     // until it is gone. k_i is dimensionless -- the fraction of the
//     // remaining error removed per sample. Stability requires roughly
//     // (k_i + k_p) * G < 1; there is no benefit past that, and a first-order
//     // loop leaves a residual of about (2*pi*f*Ts/k_i) of the disturbance at
//     // frequency f (Ts = conversion time).
//     //
//     // Layer 2 -- repetitive feedforward, enabled with k_rep > 0. To beat the
//     // first-order rolloff for PERIODIC disturbances, the period is measured
//     // from zero crossings of the reconstructed disturbance
//     //     ref = error + (last DAC output)  ~  G*A,
//     // which stays visible even after the error has been cancelled (unlike
//     // the error itself). One correction slot is kept per sample of the
//     // period, and each slot is nudged by k_rep * error every pass, so after
//     // a few tens of periods the buffer holds whatever waveform -- sine,
//     // square, anything periodic -- cancels the disturbance. The correction
//     // is played rep_lead_us early to compensate total loop delay.
//     //
//     // Noise handling: a "gear-shift" factor (errAmp / refAmp, clamped to
//     // [0.05, 1]) throttles the learning rate, phase resync, and period
//     // tracking as the residual approaches the noise floor, so ADC noise is
//     // not endlessly copied into the correction buffer and crossing jitter
//     // stops modulating the phase. It shifts back up on its own whenever the
//     // disturbance changes and the error regrows.
//     // ======================================================================

//     // Longest learnable period in samples (64 KB of float slots).
//     // At 82 us conversion time this reaches down to ~0.8 Hz.
//     constexpr size_t kMaxPeriodSamples = 16384;
//     // Longest period accepted at lock. The tracker may follow generator
//     // drift up to +10% past the locked period before re-measuring, so:
//     // kMaxLockPeriod * 1.10 + 2 <= kMaxPeriodSamples.
//     constexpr size_t kMaxLockPeriod = (kMaxPeriodSamples - 2) * 100 / 110;
//     // Crossing-to-crossing intervals that must agree before locking.
//     constexpr size_t kIntervalsNeeded = 8;
//     // Learning is spread over 5 adjacent slots (binomial weights) so it
//     // rolls off at high harmonics, where loop phase lag would turn learning
//     // into ringing -- the dominant square-wave noise source.
//     constexpr double kQ[5] = {1.0/16, 4.0/16, 6.0/16, 4.0/16, 1.0/16};
//     // Per-period decay of stored slots: bleeds off accumulated noise at the
//     // cost of a steady-state residual ~(leak/k_rep) of the disturbance.
//     constexpr float kLeakPerPeriod = 5e-4f;

//     // On stop, the command's result message reports the mean absolute
//     // distance of the ADC reading from the target (in mV) and its variance
//     // (in mV^2), computed over the ENTIRE run: every conversion from the
//     // moment the command starts until stop.

//     // Rail-latch watchdog. Under an honest measurement, "DAC pinned at a
//     // rail while the error keeps pushing it further into that rail" resolves
//     // itself within milliseconds (the integrator steps back the moment the
//     // error changes sign). If it persists, the measurement chain is
//     // saturated or sign-flipped (e.g. the preamp overdriven by the railed
//     // DAC) and the loop is latched in positive feedback -- the only escape
//     // is to reset the controller state and start over.
//     constexpr double kRailLatchSeconds = 0.3;

//     // Glitch guard. A single reading whose error exceeds kGlitchMult times
//     // the recent typical error (errAmp) is more plausibly a corrupted
//     // transfer (e.g. a torn SPI read racing a conversion update) than
//     // physics -- on any plant, not just this preamp setup. The controller
//     // (PI, learner, wave detection) acts on a copy of the error bounded to
//     // that limit; the metric, the rolling capture, and the streamed frames
//     // all keep the raw value so glitches stay visible in the data. Genuine
//     // large changes reopen the clamp within ~20 ms because errAmp keeps
//     // tracking the raw |error|. kGlitchFloor keeps the loop responsive at
//     // startup before errAmp has built up.
//     constexpr double kGlitchMult = 8.0;
//     constexpr double kGlitchFloor = 0.01;  // volts

//     // Telemetry for host-side collection (data = da.begin_feedback()): the
//     // first kTelemFrames conversions each send one binary voltage frame of
//     // [adc_voltage, dac_output] to the gateway, which forwards it as
//     // 2 x float32 (little-endian) on USB. After kTelemFrames frames the
//     // control loop keeps running but nothing more is streamed. The host
//     // must read kTelemFrames * 2 * 4 bytes.
//     constexpr uint32_t kTelemFrames = 100000;

//     // The LAST kArrayReadings ADC readings (a rolling buffer, so the most
//     // recent ~0.25 s at 82 us) are printed when the run stops as a
//     // copy/pastable Python-style array (adc_readings = [...]) right before
//     // the mean/variance result line, oldest reading first.
//     constexpr uint32_t kArrayReadings = 3000;

//     // Arguments:
//     // k_p:         dimensionless, step gain on the CHANGE in error. Extra
//     //              kick on fast edges. 0 is fine; keep k_p + k_i < ~0.5.
//     // k_i:         dimensionless, fraction of the remaining error removed
//     //              per sample. The main knob. Start 0.1.
//     // k_rep:       repetitive learning rate per period. 0 disables the
//     //              learning layer (plain PI). Start 0.05.
//     // rep_lead_us: how many us early the learned correction is played, to
//     //              compensate total loop delay. A property of the loop, NOT
//     //              of the wave -- tune once (start ~2x conversion time,
//     //              sweep for minimum residual).
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage,
//                               double k_rep, double rep_lead_us) {

//         const bool repEnabled = (k_rep != 0.0);
//         const double leadSamples =
//             std::fmax(0.0, rep_lead_us) / conversion_time_us;

//         clearWorkerStopRequest();

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         adcSampleCount = 0;
//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const double lower = DACController::getLowerBound(0);
//         const double upper = DACController::getUpperBound(0);

//         // --- incremental PI state ---
//         double u = 0.0;             // PI accumulator (integrator output)
//         double prevError = 0.0;

//         // --- disturbance reconstruction / period detection state ---
//         double prevDac = 0.0;
//         double refMean = 0.0;       // slow EMA removes any DC offset of ref
//         double refAmp = 0.0;        // EMA of |ref - refMean|
//         double errAmp = 0.0;        // EMA of |error|, drives the gear-shift
//         bool armed = false;
//         uint32_t samplesSinceCross = 0;
//         uint32_t intervals[kIntervalsNeeded] = {0};
//         size_t numIntervals = 0;

//         // --- repetitive controller state ---
//         std::vector<float> corr(repEnabled ? kMaxPeriodSamples : 0, 0.0f);
//         bool locked = false;
//         double period = 0.0;        // tracked period, fractional samples
//         double lockedPeriod = 0.0;  // period at lock time
//         double phase = 0.0;
//         double leadF = 0.0;
//         uint32_t badResyncs = 0;

//         uint32_t lastCount = 0;
//         uint32_t telemFramesSent = 0;

//         // --- rolling ADC capture for the end-of-run array printout ---
//         std::vector<float> capBuf(kArrayReadings, 0.0f);
//         uint32_t capIdx = 0;         // next write position
//         bool capFull = false;        // wrapped at least once?

//         // --- whole-run error metric ---
//         double absErrSum = 0.0;
//         double absErrSqSum = 0.0;    // for the variance of |error|
//         uint64_t metricCount = 0;    // conversions accumulated into the sum

//         // --- rail-latch watchdog state ---
//         const uint32_t railLimit = static_cast<uint32_t>(
//             kRailLatchSeconds * 1.0e6 / conversion_time_us);
//         uint32_t railSamples = 0;
//         uint32_t railResets = 0;

//         while (!isWorkerStopRequested()) {
//             const uint32_t delta = adcSampleCount - lastCount;
//             if (delta == 0) {
//                 __WFE();
//                 continue;
//             }
//             lastCount += delta;

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;

//             // rolling capture: always holds the last kArrayReadings readings
//             capBuf[capIdx++] = static_cast<float>(voltage);
//             if (capIdx >= kArrayReadings) {
//                 capIdx = 0;
//                 capFull = true;
//             }

//             // ---- whole-run metric: every conversion, start to stop ----
//             {
//                 const double absErr = std::fabs(error);
//                 absErrSum += absErr * static_cast<double>(delta);
//                 absErrSqSum += absErr * absErr * static_cast<double>(delta);
//                 metricCount += delta;
//             }

//             // ---- glitch guard: bounded copy of the error for control ----
//             // (errAmp here is last iteration's value; one sample stale is
//             // fine for a plausibility bound)
//             const double errLimit = kGlitchMult * errAmp + kGlitchFloor;
//             const double cErr =
//                 std::fmin(errLimit, std::fmax(-errLimit, error));

//             // ---- Layer 1: incremental PI ----
//             // delta weights the integral step by conversions actually
//             // elapsed, so a busy loop iteration still integrates the right
//             // amount of time. Clamping the accumulator to the DAC range is
//             // the whole anti-windup story in this form.
//             u += k_i * cErr * static_cast<double>(delta)
//                + k_p * (cErr - prevError);
//             prevError = cErr;
//             u = std::fmin(upper, std::fmax(lower, u));

//             double repOutput = 0.0;

//             // ---- wave detection (drives the learning layer) ----
//             // Reconstructed disturbance: does NOT shrink as the loop
//             // converges, so crossings keep marking periods forever.
//             const double ref = cErr + prevDac;
//             refMean += (ref - refMean) * (1.0 / 32768.0);
//             const double refC = ref - refMean;
//             refAmp += (std::fabs(refC) - refAmp) * (1.0 / 256.0);
//             errAmp += (std::fabs(error) - errAmp) * (1.0 / 256.0);

//             // rising-crossing detector with hysteresis
//             const double hyst = std::fmax(0.3 * refAmp, 1e-4);
//             bool crossing = false;
//             if (refC < -hyst) {
//                 armed = true;
//             } else if (armed && refC > hyst) {
//                 armed = false;
//                 crossing = true;
//             }
//             if (samplesSinceCross < 0xF0000000) samplesSinceCross += delta;

//             if (repEnabled) {
//                 // Gear-shift: while the residual is large (acquisition, or
//                 // the waveform just changed) run at full speed. As the
//                 // residual converges toward the noise floor, throttle the
//                 // learning rate, the phase resync, and the period tracking
//                 // together -- so ADC noise stops being copied into the
//                 // correction buffer and detection jitter stops kicking the
//                 // phase. Recovers automatically when the error regrows.
//                 const double gear = std::fmax(0.05, std::fmin(
//                     1.0, errAmp / (0.05 * refAmp + 1e-9)));

//                 if (!locked) {
//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         if (interval >= 8 && interval <= kMaxLockPeriod) {
//                             intervals[numIntervals % kIntervalsNeeded] = interval;
//                             numIntervals++;
//                             if (numIntervals >= kIntervalsNeeded) {
//                                 uint32_t mn = intervals[0], mx = intervals[0];
//                                 uint64_t sum = 0;
//                                 for (size_t i = 0; i < kIntervalsNeeded; i++) {
//                                     mn = std::min(mn, intervals[i]);
//                                     mx = std::max(mx, intervals[i]);
//                                     sum += intervals[i];
//                                 }
//                                 // all intervals within ~12% of each other
//                                 if (mx * 100 <= mn * 112) {
//                                     period = static_cast<double>(sum) /
//                                              kIntervalsNeeded;
//                                     lockedPeriod = period;
//                                     const size_t cap = std::min(
//                                         kMaxPeriodSamples,
//                                         static_cast<size_t>(
//                                             std::ceil(period * 1.10)) + 2);
//                                     std::fill(corr.begin(),
//                                               corr.begin() + cap, 0.0f);
//                                     leadF = std::fmod(leadSamples, period);
//                                     phase = 0.0;  // at a crossing right now
//                                     badResyncs = 0;
//                                     locked = true;
//                                 }
//                             }
//                         } else {
//                             numIntervals = 0;
//                         }
//                     }
//                 } else {
//                     // advance phase by conversions actually elapsed
//                     phase += static_cast<double>(delta);
//                     while (phase >= period) phase -= period;

//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         const double ratio =
//                             static_cast<double>(interval) / period;
//                         if (ratio > 0.7 && ratio < 1.3) {
//                             badResyncs = 0;
//                             // track slow generator drift
//                             period += 0.1 * gear *
//                                       (static_cast<double>(interval) -
//                                        period);
//                             if (std::fabs(period - lockedPeriod) >
//                                 0.10 * lockedPeriod) {
//                                 // period moved too far: re-measure cleanly
//                                 locked = false;
//                                 numIntervals = 0;
//                             } else {
//                                 // crossings happen every period, so a half-
//                                 // step resync converges fast while still
//                                 // averaging out detection jitter
//                                 const double d =
//                                     (phase <= 0.5 * period)
//                                         ? phase
//                                         : phase - period;
//                                 phase -= 0.5 * gear * d;
//                                 if (phase < 0.0) phase += period;
//                                 if (phase >= period) phase -= period;
//                             }
//                         } else if (interval >= 8 && ++badResyncs >= 4) {
//                             // frequency changed outright: re-measure
//                             locked = false;
//                             numIntervals = 0;
//                         }
//                     }

//                     if (locked) {
//                         const int L = static_cast<int>(std::ceil(period));
//                         const int li = static_cast<int>(phase);

//                         // leak: each slot decays once per period. Scaled by
//                         // gear so the leak-vs-learning balance (and thus the
//                         // steady-state residual) is gear-independent.
//                         corr[static_cast<size_t>(li)] *= static_cast<float>(
//                             1.0 - kLeakPerPeriod * gear);

//                         // smoothed learning, clamped to the DAC range
//                         for (int o = -2; o <= 2; ++o) {
//                             const size_t j = static_cast<size_t>(
//                                 (li + o + L) % L);
//                             const double updated =
//                                 corr[j] + kQ[o + 2] * k_rep * gear * cErr;
//                             corr[j] = static_cast<float>(std::fmin(
//                                 upper, std::fmax(lower, updated)));
//                         }

//                         // play the correction leadF samples early,
//                         // interpolating between slots
//                         double po = phase + leadF;
//                         while (po >= period) po -= period;
//                         const int i0 = static_cast<int>(po);
//                         const int i1 = (i0 + 1 < L) ? i0 + 1 : 0;
//                         const double frac = po - static_cast<double>(i0);
//                         repOutput =
//                             corr[static_cast<size_t>(i0)] * (1.0 - frac) +
//                             corr[static_cast<size_t>(i1)] * frac;
//                     }
//                 }
//             }

//             const double dacOutput = std::fmin(
//                 upper, std::fmax(lower, u + repOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
//             prevDac = dacOutput;

//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // ---- rail-latch watchdog ----
//             const bool pushingIntoRail =
//                 (dacOutput >= upper && error > 0.0) ||
//                 (dacOutput <= lower && error < 0.0);
//             if (pushingIntoRail) {
//                 railSamples += delta;
//             } else {
//                 railSamples = 0;
//             }
//             if (railSamples > railLimit) {
//                 railSamples = 0;
//                 railResets++;
//                 // Full controller reset: integrator, learned correction,
//                 // wave lock, and the reconstruction's DC estimate (which
//                 // absorbed the bogus railed readings and would suppress
//                 // crossing detection for seconds if kept).
//                 u = 0.0;
//                 if (repEnabled) {
//                     std::fill(corr.begin(), corr.end(), 0.0f);
//                 }
//                 locked = false;
//                 numIntervals = 0;
//                 badResyncs = 0;
//                 refMean = 0.0;
//                 armed = false;
//                 samplesSinceCross = 0;
//                 static const char kLatchMsg[] =
//                     "FEEDBACK: rail latch detected (DAC pinned while the "
//                     "error kept pushing into the rail) - controller reset. "
//                     "Check preamp/ADC input range.";
//                 sendTextToGateway(kLatchMsg, sizeof(kLatchMsg));
//             }

//             // sends the first kTelemFrames points to the gateway so that
//             // when the host calls da.begin_feedback(params) it receives
//             // kTelemFrames frames of [voltage (adc reading), dacOutput]
//             if (telemFramesSent < kTelemFrames) {
//                 const double frame[2] = {voltage, dacOutput};
//                 if (sendVoltageFrameToGateway(frame, 2)) {
//                     telemFramesSent++;
//                 }
//             }
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         clearWorkerStopRequest();

//         // ---- print the last captured ADC readings as a copy/pastable
//         // array, oldest first. Multi-line, but valid Python as-is: paste
//         // everything from "adc_readings = [" through "]" into a script. ----
//         const uint32_t capCount = capFull ? kArrayReadings : capIdx;
//         if (capCount > 0) {
//             auto sendLine = [](const char* s) {
//                 const size_t len = strlen(s) + 1;
//                 // the gateway drains within microseconds; bounded retries so
//                 // a stalled gateway can't hang the command forever
//                 for (uint32_t tries = 0; tries < 1000000; ++tries) {
//                     if (sendTextToGateway(s, len)) return;
//                 }
//             };
//             sendLine("adc_readings = [");
//             char line[224];
//             const uint32_t start = capFull ? capIdx : 0;
//             uint32_t pos = 0;
//             while (pos < capCount) {
//                 size_t off = 0;
//                 while (pos < capCount && off < 200) {
//                     const uint32_t idx = (start + pos) % kArrayReadings;
//                     off += snprintf(line + off, sizeof(line) - off, "%.6f,",
//                                     static_cast<double>(capBuf[idx]));
//                     pos++;
//                 }
//                 sendLine(line);
//             }
//             sendLine("]");
//         }

//         if (result.isSuccess()) {
//             if (metricCount > 0) {
//                 const double n = static_cast<double>(metricCount);
//                 const double meanV = absErrSum / n;
//                 // population variance of |error|; clamped at 0 to absorb
//                 // floating-point rounding. Converted V^2 -> mV^2.
//                 const double varMv2 = std::fmax(
//                     0.0, absErrSqSum / n - meanV * meanV) * 1.0e6;
//                 String msg =
//                     String("the absolute average distance (in milivolts) is: ") +
//                     String(meanV * 1000.0, 4) +
//                     String(", the variance (in milivolts^2) is: ") +
//                     String(varMv2, 4);
//                 if (railResets > 0) {
//                     msg += String(", WARNING: ") + String(railResets) +
//                            String(" rail-latch reset(s) occurred");
//                 }
//                 result = OperationResult::Success(msg);
//             } else {
//                 result = OperationResult::Success(
//                     "the absolute average distance (in milivolts) is: "
//                     "not measured (no conversions processed)");
//             }
//         }

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }





//best claude version of the code dated 081726
// #include "../../Config.h"
// #include "macros.h"

// #include <array>
// #include <utility>

// #include "FunctionRegistry/FunctionRegistryArgumentParser.h"
// #include "FunctionRegistry/FunctionRegistryHelpers.h"
// #include "Peripherals/ADC/ADCController.h"
// #include "Commands/BufferRamps/BufferRampCommon.h"
// #include "PeripheralCommsController.h"
// #include "Utils/FastGpio.h"
// #include "Utils/TimingUtil.h"
// #include "shared_memory.h"

// #include <vector>
// #include <cmath>
// #include <algorithm>
// #include <cstdio>
// #include <cstring>
// #include <Peripherals/DAC/DACController.h>


// namespace {
//     // Counts every ADC conversion, even ones the main loop is too busy to
//     // process, so integral time and the correction phase can never slip.
//     volatile uint32_t adcSampleCount = 0;

//     void adcReadDataReadyISR() {
//         adcSampleCount++;
//         __SEV();
//     }

//     // =========================== how this works ===========================
//     // Setup: the preamp output is  v = G * (A - B), where A is the external
//     // disturbance (function generator) and B is our DAC output. Driving v to
//     // `target_voltage` means making B reproduce A. G is the preamp gain; it
//     // multiplies every loop gain below.
//     //
//     // Layer 1 -- incremental PI. Each sample the DAC output STEPS by
//     //     k_i * error + k_p * (error - previous error).
//     // Because the step (not the output) is proportional to the error, this
//     // is a true integrator: any persistent error keeps pushing the output
//     // until it is gone. k_i is dimensionless -- the fraction of the
//     // remaining error removed per sample. Stability requires roughly
//     // (k_i + k_p) * G < 1; there is no benefit past that, and a first-order
//     // loop leaves a residual of about (2*pi*f*Ts/k_i) of the disturbance at
//     // frequency f (Ts = conversion time).
//     //
//     // Layer 2 -- repetitive feedforward, enabled with k_rep > 0. To beat the
//     // first-order rolloff for PERIODIC disturbances, the period is measured
//     // from zero crossings of the reconstructed disturbance
//     //     ref = error + (last DAC output)  ~  G*A,
//     // which stays visible even after the error has been cancelled (unlike
//     // the error itself). One correction slot is kept per sample of the
//     // period, and each slot is nudged by k_rep * error every pass, so after
//     // a few tens of periods the buffer holds whatever waveform -- sine,
//     // square, anything periodic -- cancels the disturbance. The correction
//     // is played rep_lead_us early to compensate total loop delay.
//     //
//     // Noise handling: a "gear-shift" factor (errAmp / refAmp, clamped to
//     // [0.05, 1]) throttles the learning rate, phase resync, and period
//     // tracking as the residual approaches the noise floor, so ADC noise is
//     // not endlessly copied into the correction buffer and crossing jitter
//     // stops modulating the phase. It shifts back up on its own whenever the
//     // disturbance changes and the error regrows.
//     // ======================================================================

//     // Longest learnable period in samples (64 KB of float slots).
//     // At 82 us conversion time this reaches down to ~0.8 Hz.
//     constexpr size_t kMaxPeriodSamples = 16384;
//     // Longest period accepted at lock. The tracker may follow generator
//     // drift up to +10% past the locked period before re-measuring, so:
//     // kMaxLockPeriod * 1.10 + 2 <= kMaxPeriodSamples.
//     constexpr size_t kMaxLockPeriod = (kMaxPeriodSamples - 2) * 100 / 110;
//     // Crossing-to-crossing intervals that must agree before locking.
//     constexpr size_t kIntervalsNeeded = 8;
//     // Learning is spread over 5 adjacent slots (binomial weights) so it
//     // rolls off at high harmonics, where loop phase lag would turn learning
//     // into ringing -- the dominant square-wave noise source.
//     constexpr double kQ[5] = {1.0/16, 4.0/16, 6.0/16, 4.0/16, 1.0/16};
//     // Per-period decay of stored slots: bleeds off accumulated noise at the
//     // cost of a steady-state residual ~(leak/k_rep) of the disturbance.
//     constexpr float kLeakPerPeriod = 5e-4f;

//     // Telemetry packet for real-time plotting, sent every 100th sample:
//     //   [0] adc voltage  = what the ADC reads (should converge to target)
//     //   [1] dac_out      = what was written to the DAC

//     // On stop, the command's result message reports the mean absolute
//     // distance of the ADC reading from the target (in mV) and its variance
//     // (in mV^2), computed over the ENTIRE run: every conversion from the
//     // moment the command starts until stop.

//     // Rail-latch watchdog. Under an honest measurement, "DAC pinned at a
//     // rail while the error keeps pushing it further into that rail" resolves
//     // itself within milliseconds (the integrator steps back the moment the
//     // error changes sign). If it persists, the measurement chain is
//     // saturated or sign-flipped (e.g. the preamp overdriven by the railed
//     // DAC) and the loop is latched in positive feedback -- the only escape
//     // is to reset the controller state and start over.
//     constexpr double kRailLatchSeconds = 0.3;

//     // The LAST kArrayReadings ADC readings (a rolling buffer, so the most
//     // recent ~0.25 s at 82 us) are printed when the run stops as a
//     // copy/pastable Python-style array (adc_readings = [...]) right before
//     // the mean/variance result line, oldest reading first.
//     constexpr uint32_t kArrayReadings = 3000;

//     // Arguments:
//     // k_p:         dimensionless, step gain on the CHANGE in error. Extra
//     //              kick on fast edges. 0 is fine; keep k_p + k_i < ~0.5.
//     // k_i:         dimensionless, fraction of the remaining error removed
//     //              per sample. The main knob. Start 0.1.
//     // k_rep:       repetitive learning rate per period. 0 disables the
//     //              learning layer (plain PI). Start 0.05.
//     // rep_lead_us: how many us early the learned correction is played, to
//     //              compensate total loop delay. A property of the loop, NOT
//     //              of the wave -- tune once (start ~2x conversion time,
//     //              sweep for minimum residual).
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage,
//                               double k_rep, double rep_lead_us) {

//         const bool repEnabled = (k_rep != 0.0);
//         const double leadSamples =
//             std::fmax(0.0, rep_lead_us) / conversion_time_us;

//         clearWorkerStopRequest();

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         adcSampleCount = 0;
//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const double lower = DACController::getLowerBound(0);
//         const double upper = DACController::getUpperBound(0);

//         // --- incremental PI state ---
//         double u = 0.0;             // PI accumulator (integrator output)
//         double prevError = 0.0;

//         // --- disturbance reconstruction / period detection state ---
//         double prevDac = 0.0;
//         double refMean = 0.0;       // slow EMA removes any DC offset of ref
//         double refAmp = 0.0;        // EMA of |ref - refMean|
//         double errAmp = 0.0;        // EMA of |error|, drives the gear-shift
//         bool armed = false;
//         uint32_t samplesSinceCross = 0;
//         uint32_t intervals[kIntervalsNeeded] = {0};
//         size_t numIntervals = 0;

//         // --- repetitive controller state ---
//         std::vector<float> corr(repEnabled ? kMaxPeriodSamples : 0, 0.0f);
//         bool locked = false;
//         double period = 0.0;        // tracked period, fractional samples
//         double lockedPeriod = 0.0;  // period at lock time
//         double phase = 0.0;
//         double leadF = 0.0;
//         uint32_t badResyncs = 0;

//         uint32_t lastCount = 0;
//         uint32_t telemCounter = 0;

//         // --- rolling ADC capture for the end-of-run array printout ---
//         std::vector<float> capBuf(kArrayReadings, 0.0f);
//         uint32_t capIdx = 0;         // next write position
//         bool capFull = false;        // wrapped at least once?

//         // --- whole-run error metric ---
//         double absErrSum = 0.0;
//         double absErrSqSum = 0.0;    // for the variance of |error|
//         uint64_t metricCount = 0;    // conversions accumulated into the sum

//         // --- rail-latch watchdog state ---
//         const uint32_t railLimit = static_cast<uint32_t>(
//             kRailLatchSeconds * 1.0e6 / conversion_time_us);
//         uint32_t railSamples = 0;
//         uint32_t railResets = 0;

//         while (!isWorkerStopRequested()) {
//             const uint32_t delta = adcSampleCount - lastCount;
//             if (delta == 0) {
//                 __WFE();
//                 continue;
//             }
//             lastCount += delta;

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;

//             // rolling capture: always holds the last kArrayReadings readings
//             capBuf[capIdx++] = static_cast<float>(voltage);
//             if (capIdx >= kArrayReadings) {
//                 capIdx = 0;
//                 capFull = true;
//             }

//             // ---- whole-run metric: every conversion, start to stop ----
//             {
//                 const double absErr = std::fabs(error);
//                 absErrSum += absErr * static_cast<double>(delta);
//                 absErrSqSum += absErr * absErr * static_cast<double>(delta);
//                 metricCount += delta;
//             }

//             // ---- Layer 1: incremental PI ----
//             // delta weights the integral step by conversions actually
//             // elapsed, so a busy loop iteration still integrates the right
//             // amount of time. Clamping the accumulator to the DAC range is
//             // the whole anti-windup story in this form.
//             u += k_i * error * static_cast<double>(delta)
//                + k_p * (error - prevError);
//             prevError = error;
//             u = std::fmin(upper, std::fmax(lower, u));

//             double repOutput = 0.0;

//             // ---- wave detection (drives the learning layer) ----
//             // Reconstructed disturbance: does NOT shrink as the loop
//             // converges, so crossings keep marking periods forever.
//             const double ref = error + prevDac;
//             refMean += (ref - refMean) * (1.0 / 32768.0);
//             const double refC = ref - refMean;
//             refAmp += (std::fabs(refC) - refAmp) * (1.0 / 256.0);
//             errAmp += (std::fabs(error) - errAmp) * (1.0 / 256.0);

//             // rising-crossing detector with hysteresis
//             const double hyst = std::fmax(0.3 * refAmp, 1e-4);
//             bool crossing = false;
//             if (refC < -hyst) {
//                 armed = true;
//             } else if (armed && refC > hyst) {
//                 armed = false;
//                 crossing = true;
//             }
//             if (samplesSinceCross < 0xF0000000) samplesSinceCross += delta;

//             if (repEnabled) {
//                 // Gear-shift: while the residual is large (acquisition, or
//                 // the waveform just changed) run at full speed. As the
//                 // residual converges toward the noise floor, throttle the
//                 // learning rate, the phase resync, and the period tracking
//                 // together -- so ADC noise stops being copied into the
//                 // correction buffer and detection jitter stops kicking the
//                 // phase. Recovers automatically when the error regrows.
//                 const double gear = std::fmax(0.05, std::fmin(
//                     1.0, errAmp / (0.05 * refAmp + 1e-9)));

//                 if (!locked) {
//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         if (interval >= 8 && interval <= kMaxLockPeriod) {
//                             intervals[numIntervals % kIntervalsNeeded] = interval;
//                             numIntervals++;
//                             if (numIntervals >= kIntervalsNeeded) {
//                                 uint32_t mn = intervals[0], mx = intervals[0];
//                                 uint64_t sum = 0;
//                                 for (size_t i = 0; i < kIntervalsNeeded; i++) {
//                                     mn = std::min(mn, intervals[i]);
//                                     mx = std::max(mx, intervals[i]);
//                                     sum += intervals[i];
//                                 }
//                                 // all intervals within ~12% of each other
//                                 if (mx * 100 <= mn * 112) {
//                                     period = static_cast<double>(sum) /
//                                              kIntervalsNeeded;
//                                     lockedPeriod = period;
//                                     const size_t cap = std::min(
//                                         kMaxPeriodSamples,
//                                         static_cast<size_t>(
//                                             std::ceil(period * 1.10)) + 2);
//                                     std::fill(corr.begin(),
//                                               corr.begin() + cap, 0.0f);
//                                     leadF = std::fmod(leadSamples, period);
//                                     phase = 0.0;  // at a crossing right now
//                                     badResyncs = 0;
//                                     locked = true;
//                                 }
//                             }
//                         } else {
//                             numIntervals = 0;
//                         }
//                     }
//                 } else {
//                     // advance phase by conversions actually elapsed
//                     phase += static_cast<double>(delta);
//                     while (phase >= period) phase -= period;

//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         const double ratio =
//                             static_cast<double>(interval) / period;
//                         if (ratio > 0.7 && ratio < 1.3) {
//                             badResyncs = 0;
//                             // track slow generator drift
//                             period += 0.1 * gear *
//                                       (static_cast<double>(interval) -
//                                        period);
//                             if (std::fabs(period - lockedPeriod) >
//                                 0.10 * lockedPeriod) {
//                                 // period moved too far: re-measure cleanly
//                                 locked = false;
//                                 numIntervals = 0;
//                             } else {
//                                 // crossings happen every period, so a half-
//                                 // step resync converges fast while still
//                                 // averaging out detection jitter
//                                 const double d =
//                                     (phase <= 0.5 * period)
//                                         ? phase
//                                         : phase - period;
//                                 phase -= 0.5 * gear * d;
//                                 if (phase < 0.0) phase += period;
//                                 if (phase >= period) phase -= period;
//                             }
//                         } else if (interval >= 8 && ++badResyncs >= 4) {
//                             // frequency changed outright: re-measure
//                             locked = false;
//                             numIntervals = 0;
//                         }
//                     }

//                     if (locked) {
//                         const int L = static_cast<int>(std::ceil(period));
//                         const int li = static_cast<int>(phase);

//                         // leak: each slot decays once per period. Scaled by
//                         // gear so the leak-vs-learning balance (and thus the
//                         // steady-state residual) is gear-independent.
//                         corr[static_cast<size_t>(li)] *= static_cast<float>(
//                             1.0 - kLeakPerPeriod * gear);

//                         // smoothed learning, clamped to the DAC range
//                         for (int o = -2; o <= 2; ++o) {
//                             const size_t j = static_cast<size_t>(
//                                 (li + o + L) % L);
//                             const double updated =
//                                 corr[j] + kQ[o + 2] * k_rep * gear * error;
//                             corr[j] = static_cast<float>(std::fmin(
//                                 upper, std::fmax(lower, updated)));
//                         }

//                         // play the correction leadF samples early,
//                         // interpolating between slots
//                         double po = phase + leadF;
//                         while (po >= period) po -= period;
//                         const int i0 = static_cast<int>(po);
//                         const int i1 = (i0 + 1 < L) ? i0 + 1 : 0;
//                         const double frac = po - static_cast<double>(i0);
//                         repOutput =
//                             corr[static_cast<size_t>(i0)] * (1.0 - frac) +
//                             corr[static_cast<size_t>(i1)] * frac;
//                     }
//                 }
//             }

//             const double dacOutput = std::fmin(
//                 upper, std::fmax(lower, u + repOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
//             prevDac = dacOutput;

//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             // ---- rail-latch watchdog ----
//             const bool pushingIntoRail =
//                 (dacOutput >= upper && error > 0.0) ||
//                 (dacOutput <= lower && error < 0.0);
//             if (pushingIntoRail) {
//                 railSamples += delta;
//             } else {
//                 railSamples = 0;
//             }
//             if (railSamples > railLimit) {
//                 railSamples = 0;
//                 railResets++;
//                 // Full controller reset: integrator, learned correction,
//                 // wave lock, and the reconstruction's DC estimate (which
//                 // absorbed the bogus railed readings and would suppress
//                 // crossing detection for seconds if kept).
//                 u = 0.0;
//                 if (repEnabled) {
//                     std::fill(corr.begin(), corr.end(), 0.0f);
//                 }
//                 locked = false;
//                 numIntervals = 0;
//                 badResyncs = 0;
//                 refMean = 0.0;
//                 armed = false;
//                 samplesSinceCross = 0;
//                 static const char kLatchMsg[] =
//                     "FEEDBACK: rail latch detected (DAC pinned while the "
//                     "error kept pushing into the rail) - controller reset. "
//                     "Check preamp/ADC input range.";
//                 sendTextToGateway(kLatchMsg, sizeof(kLatchMsg));
//             }

//             if (++telemCounter >= 100) {
//                 telemCounter = 0;
//                 float packet[2] = {
//                     static_cast<float>(voltage),
//                     static_cast<float>(dacOutput)
//                 };
//                 sendFloatResponseToGateway(packet, 2);
//             }
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         clearWorkerStopRequest();

//         // ---- print the last captured ADC readings as a copy/pastable
//         // array, oldest first. Multi-line, but valid Python as-is: paste
//         // everything from "adc_readings = [" through "]" into a script. ----
//         const uint32_t capCount = capFull ? kArrayReadings : capIdx;
//         if (capCount > 0) {
//             auto sendLine = [](const char* s) {
//                 const size_t len = strlen(s) + 1;
//                 // the gateway drains within microseconds; bounded retries so
//                 // a stalled gateway can't hang the command forever
//                 for (uint32_t tries = 0; tries < 1000000; ++tries) {
//                     if (sendTextToGateway(s, len)) return;
//                 }
//             };
//             sendLine("adc_readings = [");
//             char line[224];
//             const uint32_t start = capFull ? capIdx : 0;
//             uint32_t pos = 0;
//             while (pos < capCount) {
//                 size_t off = 0;
//                 while (pos < capCount && off < 200) {
//                     const uint32_t idx = (start + pos) % kArrayReadings;
//                     off += snprintf(line + off, sizeof(line) - off, "%.6f,",
//                                     static_cast<double>(capBuf[idx]));
//                     pos++;
//                 }
//                 sendLine(line);
//             }
//             sendLine("]");
//         }

//         if (result.isSuccess()) {
//             if (metricCount > 0) {
//                 const double n = static_cast<double>(metricCount);
//                 const double meanV = absErrSum / n;
//                 // population variance of |error|; clamped at 0 to absorb
//                 // floating-point rounding. Converted V^2 -> mV^2.
//                 const double varMv2 = std::fmax(
//                     0.0, absErrSqSum / n - meanV * meanV) * 1.0e6;
//                 String msg =
//                     String("the absolute average distance (in milivolts) is: ") +
//                     String(meanV * 1000.0, 4) +
//                     String(", the variance (in milivolts^2) is: ") +
//                     String(varMv2, 4);
//                 if (railResets > 0) {
//                     msg += String(", WARNING: ") + String(railResets) +
//                            String(" rail-latch reset(s) occurred");
//                 }
//                 result = OperationResult::Success(msg);
//             } else {
//                 result = OperationResult::Success(
//                     "the absolute average distance (in milivolts) is: "
//                     "not measured (no conversions processed)");
//             }
//         }

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }


//best claude version of the code. dated 08112026
// #include "../../Config.h"
// #include "macros.h"

// #include <array>
// #include <utility>

// #include "FunctionRegistry/FunctionRegistryArgumentParser.h"
// #include "FunctionRegistry/FunctionRegistryHelpers.h"
// #include "Peripherals/ADC/ADCController.h"
// #include "Commands/BufferRamps/BufferRampCommon.h"
// #include "PeripheralCommsController.h"
// #include "Utils/FastGpio.h"
// #include "Utils/TimingUtil.h"
// #include "shared_memory.h"

// #include <vector>
// #include <cmath>
// #include <algorithm>
// #include <Peripherals/DAC/DACController.h>


// namespace {
//     // Counts every ADC conversion, even ones the main loop is too busy to
//     // process, so integral time and the correction phase can never slip.
//     volatile uint32_t adcSampleCount = 0;

//     void adcReadDataReadyISR() {
//         adcSampleCount++;
//         __SEV();
//     }

//     // =========================== how this works ===========================
//     // Setup: the preamp output is  v = G * (A - B), where A is the external
//     // disturbance (function generator) and B is our DAC output. Driving v to
//     // `target_voltage` means making B reproduce A. G is the preamp gain; it
//     // multiplies every loop gain below.
//     //
//     // Layer 1 -- incremental PI. Each sample the DAC output STEPS by
//     //     k_i * error + k_p * (error - previous error).
//     // Because the step (not the output) is proportional to the error, this
//     // is a true integrator: any persistent error keeps pushing the output
//     // until it is gone. k_i is dimensionless -- the fraction of the
//     // remaining error removed per sample. Stability requires roughly
//     // (k_i + k_p) * G < 1; there is no benefit past that, and a first-order
//     // loop leaves a residual of about (2*pi*f*Ts/k_i) of the disturbance at
//     // frequency f (Ts = conversion time).
//     //
//     // Layer 2 -- repetitive feedforward, enabled with k_rep > 0. To beat the
//     // first-order rolloff for PERIODIC disturbances, the period is measured
//     // from zero crossings of the reconstructed disturbance
//     //     ref = error + (last DAC output)  ~  G*A,
//     // which stays visible even after the error has been cancelled (unlike
//     // the error itself). One correction slot is kept per sample of the
//     // period, and each slot is nudged by k_rep * error every pass, so after
//     // a few tens of periods the buffer holds whatever waveform -- sine,
//     // square, anything periodic -- cancels the disturbance. The correction
//     // is played rep_lead_us early to compensate total loop delay.
//     // ======================================================================

//     // Longest learnable period in samples (64 KB of float slots).
//     // At 82 us conversion time this reaches down to ~0.8 Hz.
//     constexpr size_t kMaxPeriodSamples = 16384;
//     // Longest period accepted at lock. The tracker may follow generator
//     // drift up to +10% past the locked period before re-measuring, so:
//     // kMaxLockPeriod * 1.10 + 2 <= kMaxPeriodSamples.
//     constexpr size_t kMaxLockPeriod = (kMaxPeriodSamples - 2) * 100 / 110;
//     // Crossing-to-crossing intervals that must agree before locking.
//     constexpr size_t kIntervalsNeeded = 8;
//     // Learning is spread over 3 adjacent slots so it rolls off at high
//     // harmonics, where loop phase lag would turn learning into ringing.
//     constexpr double kQ[3] = {0.25, 0.5, 0.25};
//     // Per-period decay of stored slots: bleeds off accumulated noise at the
//     // cost of a steady-state residual ~(leak/k_rep) of the disturbance.
//     constexpr float kLeakPerPeriod = 5e-4f;

//     // Telemetry packet, sent every 100th processed sample:
//     //   [0] error        = ADC voltage - target (the signal being nulled)
//     //   [1] pi_out       = PI accumulator's part of the DAC output
//     //   [2] rep_out      = learned periodic correction's part
//     //   [3] dac_out      = what was actually written to the DAC
//     //   [4] freq_hz      = measured disturbance frequency (0 until locked)

//     // Arguments:
//     // k_p:         dimensionless, step gain on the CHANGE in error. Extra
//     //              kick on fast edges. 0 is fine; keep k_p + k_i < ~0.5.
//     // k_i:         dimensionless, fraction of the remaining error removed
//     //              per sample. The main knob. Start 0.1.
//     // k_rep:       repetitive learning rate per period. 0 disables the
//     //              learning layer (plain PI). Start 0.05.
//     // rep_lead_us: how many us early the learned correction is played, to
//     //              compensate total loop delay. A property of the loop, NOT
//     //              of the wave -- tune once (start ~2x conversion time,
//     //              sweep for minimum residual).
//     OperationResult beginFeedback(double k_p, double k_i,
//                               double conversion_time_us,
//                               double target_voltage,
//                               double k_rep, double rep_lead_us) {

//         const bool repEnabled = (k_rep != 0.0);
//         const double leadSamples =
//             std::fmax(0.0, rep_lead_us) / conversion_time_us;

//         clearWorkerStopRequest();

//         FastGpio::digitalWrite(adc_sync, LOW);

//         OperationResult timingResult =
//             ADCController::setConversionTime(0, conversion_time_us);
//         if (!timingResult.isSuccess()) {
//             return timingResult;
//         }

//         ADCController::startContinuousConversion(0);
//         ADCController::unsetRDYFN(0);

//         adcSampleCount = 0;
//         attachInterrupt(
//             digitalPinToInterrupt(drdy[0]),
//             adcReadDataReadyISR,
//             FALLING);

//         FastGpio::digitalWrite(adc_sync, HIGH);

//         OperationResult result = OperationResult::Success();

//         const double lower = DACController::getLowerBound(0);
//         const double upper = DACController::getUpperBound(0);

//         // --- incremental PI state ---
//         double u = 0.0;             // PI accumulator (integrator output)
//         double prevError = 0.0;

//         // --- disturbance reconstruction / period detection state ---
//         double prevDac = 0.0;
//         double refMean = 0.0;       // slow EMA removes any DC offset of ref
//         double refAmp = 0.0;        // EMA of |ref - refMean|
//         bool armed = false;
//         uint32_t samplesSinceCross = 0;
//         uint32_t intervals[kIntervalsNeeded] = {0};
//         size_t numIntervals = 0;

//         // --- repetitive controller state ---
//         std::vector<float> corr(repEnabled ? kMaxPeriodSamples : 0, 0.0f);
//         bool locked = false;
//         double period = 0.0;        // tracked period, fractional samples
//         double lockedPeriod = 0.0;  // period at lock time
//         double phase = 0.0;
//         double leadF = 0.0;
//         uint32_t badResyncs = 0;

//         uint32_t lastCount = 0;
//         uint32_t telemCounter = 0;

//         while (!isWorkerStopRequested()) {
//             const uint32_t delta = adcSampleCount - lastCount;
//             if (delta == 0) {
//                 __WFE();
//                 continue;
//             }
//             lastCount += delta;

//             const double voltage = ADCController::getVoltageData(0);
//             const double error = voltage - target_voltage;

//             // ---- Layer 1: incremental PI ----
//             // delta weights the integral step by conversions actually
//             // elapsed, so a busy loop iteration still integrates the right
//             // amount of time. Clamping the accumulator to the DAC range is
//             // the whole anti-windup story in this form.
//             u += k_i * error * static_cast<double>(delta)
//                + k_p * (error - prevError);
//             prevError = error;
//             u = std::fmin(upper, std::fmax(lower, u));

//             double repOutput = 0.0;
//             double freqHz = 0.0;

//             if (repEnabled) {
//                 // Reconstructed disturbance: does NOT shrink as the loop
//                 // converges, so crossings keep steering the phase forever.
//                 const double ref = error + prevDac;
//                 refMean += (ref - refMean) * (1.0 / 32768.0);
//                 const double refC = ref - refMean;
//                 refAmp += (std::fabs(refC) - refAmp) * (1.0 / 256.0);

//                 // rising-crossing detector with hysteresis
//                 const double hyst = std::fmax(0.3 * refAmp, 1e-4);
//                 bool crossing = false;
//                 if (refC < -hyst) {
//                     armed = true;
//                 } else if (armed && refC > hyst) {
//                     armed = false;
//                     crossing = true;
//                 }
//                 if (samplesSinceCross < 0xF0000000) samplesSinceCross += delta;

//                 if (!locked) {
//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         if (interval >= 8 && interval <= kMaxLockPeriod) {
//                             intervals[numIntervals % kIntervalsNeeded] = interval;
//                             numIntervals++;
//                             if (numIntervals >= kIntervalsNeeded) {
//                                 uint32_t mn = intervals[0], mx = intervals[0];
//                                 uint64_t sum = 0;
//                                 for (size_t i = 0; i < kIntervalsNeeded; i++) {
//                                     mn = std::min(mn, intervals[i]);
//                                     mx = std::max(mx, intervals[i]);
//                                     sum += intervals[i];
//                                 }
//                                 // all intervals within ~12% of each other
//                                 if (mx * 100 <= mn * 112) {
//                                     period = static_cast<double>(sum) /
//                                              kIntervalsNeeded;
//                                     lockedPeriod = period;
//                                     const size_t cap = std::min(
//                                         kMaxPeriodSamples,
//                                         static_cast<size_t>(
//                                             std::ceil(period * 1.10)) + 2);
//                                     std::fill(corr.begin(),
//                                               corr.begin() + cap, 0.0f);
//                                     leadF = std::fmod(leadSamples, period);
//                                     phase = 0.0;  // at a crossing right now
//                                     badResyncs = 0;
//                                     locked = true;
//                                 }
//                             }
//                         } else {
//                             numIntervals = 0;
//                         }
//                     }
//                 } else {
//                     // advance phase by conversions actually elapsed
//                     phase += static_cast<double>(delta);
//                     while (phase >= period) phase -= period;

//                     if (crossing) {
//                         const uint32_t interval = samplesSinceCross;
//                         samplesSinceCross = 0;
//                         const double ratio =
//                             static_cast<double>(interval) / period;
//                         if (ratio > 0.7 && ratio < 1.3) {
//                             badResyncs = 0;
//                             // track slow generator drift
//                             period += 0.1 * (static_cast<double>(interval) -
//                                              period);
//                             if (std::fabs(period - lockedPeriod) >
//                                 0.10 * lockedPeriod) {
//                                 // period moved too far: re-measure cleanly
//                                 locked = false;
//                                 numIntervals = 0;
//                             } else {
//                                 // crossings happen every period, so a half-
//                                 // step resync converges fast while still
//                                 // averaging out detection jitter
//                                 const double d =
//                                     (phase <= 0.5 * period)
//                                         ? phase
//                                         : phase - period;
//                                 phase -= 0.5 * d;
//                                 if (phase < 0.0) phase += period;
//                                 if (phase >= period) phase -= period;
//                             }
//                         } else if (interval >= 8 && ++badResyncs >= 4) {
//                             // frequency changed outright: re-measure
//                             locked = false;
//                             numIntervals = 0;
//                         }
//                     }

//                     if (locked) {
//                         const int L = static_cast<int>(std::ceil(period));
//                         const int li = static_cast<int>(phase);

//                         // leak: each slot decays once per period
//                         corr[static_cast<size_t>(li)] *=
//                             (1.0f - kLeakPerPeriod);

//                         // smoothed learning, clamped to the DAC range
//                         for (int o = -1; o <= 1; ++o) {
//                             const size_t j = static_cast<size_t>(
//                                 (li + o + L) % L);
//                             const double updated =
//                                 corr[j] + kQ[o + 1] * k_rep * error;
//                             corr[j] = static_cast<float>(std::fmin(
//                                 upper, std::fmax(lower, updated)));
//                         }

//                         // play the correction leadF samples early,
//                         // interpolating between slots
//                         double po = phase + leadF;
//                         while (po >= period) po -= period;
//                         const int i0 = static_cast<int>(po);
//                         const int i1 = (i0 + 1 < L) ? i0 + 1 : 0;
//                         const double frac = po - static_cast<double>(i0);
//                         repOutput =
//                             corr[static_cast<size_t>(i0)] * (1.0 - frac) +
//                             corr[static_cast<size_t>(i1)] * frac;

//                         freqHz = 1.0e6 / (period * conversion_time_us);
//                     }
//                 }
//             }

//             const double dacOutput = std::fmin(
//                 upper, std::fmax(lower, u + repOutput));

//             OperationResult dacResult = DACController::setVoltage(
//                 0, static_cast<float>(dacOutput));
//             prevDac = dacOutput;

//             if (!dacResult.isSuccess()) {
//                 result = dacResult;
//                 break;
//             }

//             if (++telemCounter >= 100) {
//                 telemCounter = 0;
//                 float packet[5] = {
//                     static_cast<float>(error),
//                     static_cast<float>(u),
//                     static_cast<float>(repOutput),
//                     static_cast<float>(dacOutput),
//                     static_cast<float>(freqHz)
//                 };
//                 sendFloatResponseToGateway(packet, 5);
//             }
//         }

//         FastGpio::digitalWrite(adc_sync, LOW);
//         detachInterrupt(digitalPinToInterrupt(drdy[0]));
//         ADCController::idleMode(0);
//         clearWorkerStopRequest();

//         return result;
//     }

//     COMMAND("BEGIN_FEEDBACK", beginFeedback);
// }



//first iteration of circular buffer. didnt really work ig. LAST SEMISTABLE VERSION.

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

//         uint32_t telemCounter =0;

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
//             if (++telemCounter >= 100) {
//                 telemCounter = 0;
//                 float packet[4] = {
//                     static_cast<float>(voltage),
//                     static_cast<float>(proportional),
//                     static_cast<float>(integralOutput),
//                     static_cast<float>(dacOutput)
//                 };
//                 sendFloatResponseToGateway(packet, 4);
//             }
            
            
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
