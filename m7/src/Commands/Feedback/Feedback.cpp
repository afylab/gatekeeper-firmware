#include "Config.h"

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


namespace {

  
  OperationResult beginFeedback() {
    return OperationResult::Success("Hello world!");
  }
  COMMAND("BEGIN_FEEDBACK", beginFeedback);



} // namespace
