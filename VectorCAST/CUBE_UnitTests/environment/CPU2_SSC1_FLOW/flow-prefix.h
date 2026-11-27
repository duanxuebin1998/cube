#include "main.h"
#include "app_interface_board_coordinator.h"
#include "app_interface_sensor.h"
#include "app_main.h"
#include "app_sensor_safe_hello_probe.h"
#include "system_parameter.h"
#include "motor_ctrl.h"
#include "power_monitor.h"
#include "encoder.h"
#include "Safety/Public/safety_runtime.h"
#include "Safety/Public/safety_position_coordinate.h"

static uint8_t Flow_Clock(void *, uint64_t *);
static SensorSafeResult Flow_Byte(uint8_t *, uint64_t *);
static SafetyRuntimeResult Flow_Runtime(const SafetyRuntimeEvent *, SafetyRuntime *, SafetyRuntimeAction *);
static uint32_t Flow_Motion(MotorCtrlMotionObservation *);
static uint8_t Flow_Position(EncoderPositionSample *);
static uint32_t Flow_Stop(void);
static bool Flow_Cancel(void) { return false; }

#define App_CaptureInterfaceMonotonicClock Flow_Clock
#define SensorSafeUart6_TakeHelloProbeByte Flow_Byte
#define SensorSafeUart6_IsActive() 1U
#define HasEffectiveCommandSwitchRequest Flow_Cancel
#define HAL_Delay(amount) ((void)(amount))
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(value) ((void)(value))
#define SafetyOutputAccess_CheckOrdinaryActivity(lease) SAFETY_OUTPUT_ACCESS_GRANTED
#define PowerMonitor_IsMotorInhibited() false
#define Encoder_HasLatchedFault() false
#define Encoder_ReadPositionSample(out) Flow_Position(out)
#define SafetyPositionCoordinate_Convert(c,raw,out) (*(out)=0, SAFETY_POSITION_COORDINATE_RESULT_OK)
#define MotorCtrl_ReadMotionObservation(clock,ctx,out) Flow_Motion(out)
#define MotorCtrl_RequestStopNoWait() Flow_Stop()
#define SafetyRuntime_TickObserved(current,event,next,action,obs) Flow_Runtime(event,next,action)
#define SafetyRuntime_Init(runtime) (memset(runtime,0,sizeof(*(runtime))), SAFETY_RUNTIME_RESULT_OK)
#define SafetyConfigSnapshot_Capture(out) (memset(out,0,sizeof(*(out))), SAFETY_CONFIG_SNAPSHOT_RESULT_OK)
#define SafetyConfigSnapshot_ProjectFixedFrequency(input,out) (memset(out,0,sizeof(*(out))), true)
