/******************************************************************************

 @file  main_freertos.c

 @brief main entry of the BLE stack sample application.

 Group: WCS, BTS
 Target Device: cc23xx

 ******************************************************************************
 
 Copyright (c) 2013-2026, Texas Instruments Incorporated
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions
 are met:

 *  Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

 *  Redistributions in binary form must reproduce the above copyright
    notice, this list of conditions and the following disclaimer in the
    documentation and/or other materials provided with the distribution.

 *  Neither the name of Texas Instruments Incorporated nor the names of
    its contributors may be used to endorse or promote products derived
    from this software without specific prior written permission.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

 ******************************************************************************
 
 
 *****************************************************************************/

/*******************************************************************************
 * INCLUDES
 */

/* RTOS header files */
#include <FreeRTOS.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <task.h>
#include <semphr.h>
#ifdef __ICCARM__
    #include <DLib_Threads.h>
#endif
#include <ti/drivers/Power.h>
#include <ti/drivers/GPIO.h>
#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/gpio.h)
#include DeviceFamily_constructPath(driverlib/hapi.h)
#include DeviceFamily_constructPath(driverlib/pmctl.h)
#include DeviceFamily_constructPath(driverlib/ioc.h)
#include DeviceFamily_constructPath(driverlib/uart.h)
#include DeviceFamily_constructPath(driverlib/adc.h)

#include <ti/drivers/power/PowerCC23X0.h>
#include <ti/drivers/dpl/ClockP.h>

#include "ti_drivers_config.h"

#include "ti/ble/stack_util/icall/app/icall.h"
#include "ti/ble/stack_util/health_toolkit/assert.h"
#include "ti/ble/stack_util/bcomdef.h"

#ifndef USE_DEFAULT_USER_CFG
#include "ti/ble/app_util/config/ble_user_config.h"
// BLE user defined configuration
icall_userCfg_t user0Cfg = BLE_USER_CFG;
#endif // USE_DEFAULT_USER_CFG

#ifdef MS_OAD
#include "ti/ble/profiles/oad/ms_oad_profile.h"
#endif


/*******************************************************************************
 * MACROS
 */

/*******************************************************************************
 * CONSTANTS
 */

/*******************************************************************************
 * TYPEDEFS
 */

/*******************************************************************************
 * LOCAL VARIABLES
 */

/*******************************************************************************
 * GLOBAL VARIABLES
 */

/*******************************************************************************
 * EXTERNS
 */
extern void appMain(void);
extern void AssertHandler(uint8 assertCause, uint8 assertSubcause);
/* Implemented in app/Profiles/app_data_stream.c - safely hands one
 * (time, current) sample off to BLEAppUtil_Task to send as a CMD 0x84
 * notification. Safe to call from any task. */
extern void SendChronoDataPacket(float timeS, float currentUA);
/* Implemented in app/Profiles/app_data_stream.c - asks the BLE stack to
 * move the active connection back to the SysConfig-desired (power-saving)
 * interval/latency. Safe to call from any task. */
extern void RequestPowerSavingConnParams(void);

/* Set to 1 to re-enable the DIO18 debug UART for development/debugging.
 * Set to 0 (default) for production/low-power builds: the UART0 power
 * dependency is never taken, and every DebugUart_print() call site
 * elsewhere in the code (main_freertos.c, app_data_stream.c, ...) becomes
 * a no-op - nothing needs to change at those call sites either way. */
#define DEBUG_UART_ENABLED 0

/* Power-isolation test: set to 0 to skip appMain() (BLE stack init/advertising)
 * entirely, so the baseline current with BLE fully off can be measured and
 * compared against the BLE-enabled baseline. Everything else (ADC pin setup,
 * ChronoSampleTask, scheduler) still runs normally either way. */
#define BLE_ENABLED 1

/*******************************************************************************
 * @fn          DebugUart_init
 *
 * @brief       Minimal polling-mode UART0 TX-only setup on DIO18 (UART0TXD,
 *              IOC peripheral function 3 per device pinout table). Bypasses
 *              the TI-Drivers UART2 abstraction entirely, so it does not
 *              depend on CONFIG_UART2_0 (which is on DIO20, used elsewhere
 *              as an ADC input) or on SysConfig. No-op when
 *              DEBUG_UART_ENABLED is 0 - the UART0 power dependency is
 *              never taken, so it costs nothing at run time.
 */
static void DebugUart_init(void)
{
#if DEBUG_UART_ENABLED
    ClockP_FreqHz freq;

    Power_setDependency(PowerLPF3_PERIPH_UART0);

    IOCSetConfigAndMux(18, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_PERIPH_FUNC3);

    ClockP_getCpuFreq(&freq);
    UARTConfigSetExpClk(UART0_BASE, freq.lo, 115200,
                         UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);
#endif
}

/*******************************************************************************
 * @fn          DebugUart_print
 *
 * @brief       Blocking, byte-by-byte string send over UART0 (DIO18).
 *              No-op when DEBUG_UART_ENABLED is 0.
 */
void DebugUart_print(const char *str)
{
#if DEBUG_UART_ENABLED
    while (*str)
    {
        UARTPutChar(UART0_BASE, (uint8_t)*str++);
    }
#else
    (void)str;
#endif
}


/*******************************************************************************
 * @fn          SetDIO3
 *
 * @brief       Drives DIO3 (CONFIG_GPIO_DIO3, configured as a GPIO output
 *              by SysConfig) high or low. DIO3 is used as a switch signal -
 *              call this from wherever that switch needs to change state.
 */
void SetDIO3(bool on)
{
    GPIO_write(CONFIG_GPIO_DIO3, on ? 1 : 0);
}

/* The ADC peripheral is shared between AdcPrintTask_fxn (runs every 1s)
 * and the BLE write handler (HandleReadAdcCmd, runs on BLEAppUtil_Task
 * whenever the phone sends a command). Without this mutex, both tasks
 * could poke the ADC registers at the same time and corrupt each
 * other's conversion, hanging ADCReadResult() forever - which hangs
 * BLEAppUtil_Task and looks like the BLE connection just dying as soon
 * as a command is written. */
static SemaphoreHandle_t adcMutex = NULL;

/* ADC_HOLD_POWER_ALWAYS_ON: set to 1 to keep the ADC0 power dependency
 * held permanently from boot (simpler, but the ADC domain stays powered
 * even when nothing is sampling). Set to 0 (default, low-power) to only
 * acquire power around an actual sampling session via AdcPowerOn()/
 * AdcPowerOff() - see HandleReadAdcCmd() and ChronoSampleTask_fxn(). */
#define ADC_HOLD_POWER_ALWAYS_ON 0

void AdcPowerOn(void)
{
#if !ADC_HOLD_POWER_ALWAYS_ON
    Power_setDependency(PowerLPF3_PERIPH_ADC0);
#endif
}

void AdcPowerOff(void)
{
#if !ADC_HOLD_POWER_ALWAYS_ON
    Power_releaseDependency(PowerLPF3_PERIPH_ADC0);
#endif
}

uint16_t ReadAdcChannel(uint8_t channel)
{
    uint16_t value;

    if (adcMutex != NULL)
    {
        xSemaphoreTake(adcMutex, portMAX_DELAY);
    }

    ADCDisableConversion();
    ADCSetMemctlRange(0, 0);
    ADCSetSampleDuration(0, 100);           // clkDiv=0, sampleCycles=100 - conservative, plenty for this use
    ADCSetSamplingMode(ADC_SAMPLE_MODE_AUTO);
    ADCSetResolution(ADC_RESOLUTION_12_BIT);
    ADCSetInput(ADC_FIXED_REFERENCE_2V5, channel, 0);   // channel: 1/7/10/11
    ADCSetAdjustmentOffset(ADC_FIXED_REFERENCE_2V5);
    ADCSetSequence(ADC_SEQUENCE_SINGLE);
    ADCSetTriggerSource(ADC_TRIGGER_SOURCE_SOFTWARE);
    ADCIncreaseComparatorSettlingTime();
    ADCEnableConversion();
    ADCStartConversion();

    CPUDelay(6);                 // the official driver has this too - don't skip it
    value = (uint16_t)ADCReadResult(0);   // blocking read, 12-bit, range 0-4095

    ADCClearInterrupt(0xFFFFFFFF);

    /* Without this, the comparator stays biased (enabled since
     * ADCEnableConversion() above) after the last call in a batch, which
     * keeps drawing current even once AdcPowerOff() releases the Power
     * dependency - observed as current never dropping back to baseline
     * after a Chrono sampling run. */
    ADCDisableConversion();

    if (adcMutex != NULL)
    {
        xSemaphoreGive(adcMutex);
    }

    return value;
}

/*******************************************************************************
 * @fn          AdcCodeToMillivolts
 *
 * @brief       Converts a 12-bit ADC code (internal 2.5V reference) to
 *              millivolts. ADC_REF_MV must match whichever reference
 *              constant is passed to ADCSetInput()/ADCSetAdjustmentOffset()
 *              in ReadAdcChannel() - currently ADC_FIXED_REFERENCE_2V5,
 *              chosen over VDDS because it isn't affected by LDO ripple or
 *              RF-TX supply transients.
 */
#define ADC_REF_MV 2500
static uint32_t AdcCodeToMillivolts(uint16_t code)
{
    return ((uint32_t)code * ADC_REF_MV) / 4095;
}

/*******************************************************************************
 * @fn          AdcPrintTask_fxn
 *
 * @brief       Periodically (every 1s) samples A1/A7/A10/A11, converts each
 *              to a voltage, and prints the four readings out over the
 *              debug UART (DIO18). No floating point - voltage is derived
 *              from the integer millivolt value (whole.fractional split).
 */
static void AdcPrintTask_fxn(void *arg0)
{
    char line[96];
    uint32_t mv1, mv7, mv10, mv11;

    while (1)
    {
        mv1  = AdcCodeToMillivolts(ReadAdcChannel(1));
        mv7  = AdcCodeToMillivolts(ReadAdcChannel(7));
        mv10 = AdcCodeToMillivolts(ReadAdcChannel(10));
        mv11 = AdcCodeToMillivolts(ReadAdcChannel(11));

        snprintf(line, sizeof(line),
                 "A1=%u.%03uV A7=%u.%03uV A10=%u.%03uV A11=%u.%03uV\r\n",
                 mv1 / 1000, mv1 % 1000, mv7 / 1000, mv7 % 1000,
                 mv10 / 1000, mv10 % 1000, mv11 / 1000, mv11 % 1000);
        DebugUart_print(line);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/*******************************************************************************
 * Chrono sampling: triggered by a BLE command (CMD 0x02, see
 * app_data_stream.c) with a sample rate (Hz) and duration (s). Runs on its
 * own task so the potentially multi-second sampling run never blocks
 * BLEAppUtil_Task. For now, results just go out the debug UART; BLE
 * notification will be wired in later.
 */
#define CHRONO_SENSE_RESISTOR_OHM  200000.0f

/* Number of raw A10/A11 reads averaged into each output sample (N). E.g.
 * with N=100 and a requested rate of 5Hz, the ADC is actually sampled at
 * 5*100=500Hz and every 100 consecutive raw codes are averaged into one
 * output point - output still comes out at the requested 5Hz. N comes from
 * the optional 7th field of CMD 0x02 (the PC host's "Oversampling (N)");
 * CHRONO_OVERSAMPLE_COUNT is used when the command does not carry it. */
#define CHRONO_OVERSAMPLE_COUNT 1
#define CHRONO_OVERSAMPLE_MAX   1000   /* 4095 * 10000 still fits the uint32 sums */

const uint32_t ChronoDefaultOversampleCount = CHRONO_OVERSAMPLE_COUNT;

static SemaphoreHandle_t chronoStartSem = NULL;
static volatile float chronoSampleRate;     /* Hz */
static volatile float chronoSampleDuration; /* s */
static volatile uint32_t chronoOversampleCount = CHRONO_OVERSAMPLE_COUNT;

void StartChronoSampling(float rateHz, float durationS, uint32_t oversampleCount)
{
    if (oversampleCount < 1)
    {
        oversampleCount = 1;
    }
    else if (oversampleCount > CHRONO_OVERSAMPLE_MAX)
    {
        oversampleCount = CHRONO_OVERSAMPLE_MAX;
    }
    chronoSampleRate = rateHz;
    chronoSampleDuration = durationS;
    chronoOversampleCount = oversampleCount;
    if (chronoStartSem != NULL)
    {
        xSemaphoreGive(chronoStartSem);
    }
}

static void ChronoSampleTask_fxn(void *arg0)
{
    char line[96];

    while (1)
    {
        uint32_t numSamples;
        uint32_t intervalMs;
        uint32_t burstIntervalMs;
        uint32_t i;
        uint32_t j;
        float rateHz;
        float durationS;
        uint32_t oversampleCount;

        xSemaphoreTake(chronoStartSem, portMAX_DELAY);

        /* Read the params only after waking up, so this is the run that
         * was just requested - not whatever was left over from before. */
        rateHz = chronoSampleRate;
        durationS = chronoSampleDuration;
        oversampleCount = chronoOversampleCount;

        if (rateHz <= 0.0f || durationS <= 0.0f)
        {
            DebugUart_print("Chrono: invalid rate/duration, ignoring\r\n");
            continue;
        }

        numSamples = (uint32_t)(rateHz * durationS);
        intervalMs = (uint32_t)(1000.0f / rateHz);
        /* period/oversampleCount^2 spacing packs the oversample burst into
         * roughly period/oversampleCount of wall-clock time (e.g. 1Hz,
         * N=10 -> ~0.1s active; 2Hz, N=10 -> ~0.05s active). */
        burstIntervalMs = intervalMs / (oversampleCount * oversampleCount);

        snprintf(line, sizeof(line), "Chrono: starting, %u samples, %ums apart (%u-pt oversample, %ums apart)\r\n",
                 numSamples, intervalMs, oversampleCount, burstIntervalMs);
        DebugUart_print(line);

        SetDIO3(true);
        //vTaskDelay(pdMS_TO_TICKS(3000));

        for (i = 0; i < numSamples; i++)
        {
            uint32_t sumA10 = 0;
            uint32_t sumA11 = 0;
            float avgCodeA10, avgCodeA11, vA10_mV, vA11_mV, diff_mV, current_uA, elapsedS;

            /* Average oversampleCount raw reads of each channel first,
             * then take the A10/A11 difference from the averaged codes -
             * not the other way around. Compress the reads into a short
             * burst and power the ADC off for the rest of the period,
             * instead of holding it powered for the whole interval - lets
             * the MCU drop into deep standby between bursts. */
            uint32_t actualBurstMs;
            uint32_t sleepMs;

            AdcPowerOn();
            for (j = 0; j < oversampleCount; j++)
            {
                sumA10 += ReadAdcChannel(10);
                sumA11 += ReadAdcChannel(11);
                if (burstIntervalMs > 0 && (j + 1) < oversampleCount)
                {
                    vTaskDelay(pdMS_TO_TICKS(burstIntervalMs));
                }
            }
            AdcPowerOff();

            avgCodeA10 = (float)sumA10 / (float)oversampleCount;
            avgCodeA11 = (float)sumA11 / (float)oversampleCount;
            vA10_mV = (avgCodeA10 * (float)ADC_REF_MV) / 4095.0f;
            vA11_mV = (avgCodeA11 * (float)ADC_REF_MV) / 4095.0f;
            diff_mV = vA10_mV - vA11_mV;
            /* I_uA = (diff_mV * 1e-3 / R) * 1e6 = diff_mV * 1e3 / R */
            current_uA = (diff_mV * 1.0e3f) / CHRONO_SENSE_RESISTOR_OHM;
            elapsedS = (float)i / rateHz;

            snprintf(line, sizeof(line), "Chrono[%u]: t=%.3fs %.3fuA\r\n", i, elapsedS, current_uA);
            DebugUart_print(line);

            SendChronoDataPacket(elapsedS, current_uA);

            /* Sleep off the rest of the period with the ADC dependency
             * already released. */
            actualBurstMs = (oversampleCount > 1) ? (oversampleCount - 1) * burstIntervalMs : 0;
            sleepMs = (intervalMs > actualBurstMs) ? (intervalMs - actualBurstMs) : 0;
            vTaskDelay(pdMS_TO_TICKS(sleepMs));
        }

        SetDIO3(false);
        RequestPowerSavingConnParams();
        DebugUart_print("Chrono: done\r\n");
    }
}

/*******************************************************************************
 * @fn          Main
 *
 * @brief       Application Main
 *
 * input parameters
 *
 * @param       None.
 *
 * output parameters
 *
 * @param       None.
 *
 * @return      None.
 */
int main()
{
  /* On a true power-on/pin reset, delay briefly then force one clean
   * software system reset before doing any real init. This mimics a
   * debugger-issued warm reset (power already stable by then), which
   * reliably works around intermittent RF/HFXT init issues seen on
   * cold power-up. After the software reset, PMCTLGetResetReason()
   * will report PMCTL_RESET_SYSTEM instead, so this only happens once. */
  //uint32_t resetReason = PMCTLGetResetReason();
 // if ((resetReason & PMCTL_RESET_POR) || (resetReason & PMCTL_RESET_PIN))
  //{
      HapiWaitUs(3000000);
   //   PMCTLResetSystem();
      /* Does not return */
  //}t

  /* Register Application callback to trap asserts raised in the Stack */
  halAssertCback = AssertHandler;
  RegisterAssertCback(AssertHandler);

  Board_init();

  /* Board_init() (generated by SysConfig, ti/drivers/.meta/power/
   * PowerCC23X0.Board_init.c.xdt) unconditionally sets
   * PowerLPF3_NEED_FLASH_IN_IDLE to keep the flash LDO powered through every
   * WFI/IDLE entry, trading power for faster wake latency. This app sleeps
   * for seconds at a time between BLE advertising events, so that fast-wake
   * latency isn't needed - release the constraint to let the flash LDO power
   * down during IDLE too. */
  Power_releaseConstraint(PowerLPF3_NEED_FLASH_IN_IDLE);

  /* Debug UART: TX-only on DIO18, 115200-8-N-1 */
  DebugUart_init();
  DebugUart_print("Hello from DIO18 UART\r\n");

  /* DIO3 is configured as a GPIO output (CONFIG_GPIO_DIO3, initial state
   * high) by SysConfig/GPIO_init() above - no extra setup needed here.
   * Use SetDIO3() to drive it as a switch signal at runtime. */

  /* EXPERIMENT: with BLE_ENABLED=0 the ~16-18uA idle floor persisted, ruling
   * out the BLE stack/RCL. Only ADC is left as a shared peripheral besides
   * BLE, so testing whether leaving A1/A11/A10 configured as IOC_MUX_ANALOG
   * (floating analog input, no pull) all the time - even when the ADC
   * peripheral itself is powered off - is itself a leakage path. Set to 0 to
   * configure them as plain tri-stated GPIO instead, matching the other
   * confirmed-unused pins, and see if the floor goes away. */
#define ADC_PINS_ANALOG 1

  /* Configure analog input pins: A1 (DIO6), A11 (DIO20), A10 (DIO21), A7 (DIO24).
   * Display_DISABLE_ALL (compiler define) keeps the menu/UART2 module from
   * ever opening UART2, so DIO20 is free to use here. */
#if ADC_PINS_ANALOG
  IOCSetConfigAndMux(6, IOC_CONFIG_PULL_CONTROL_NONE | IOC_CONFIG_INPUT_BUFFER_DISABLED, IOC_MUX_ANALOG);  /* A1 */
  IOCSetConfigAndMux(20, IOC_CONFIG_PULL_CONTROL_NONE | IOC_CONFIG_INPUT_BUFFER_DISABLED, IOC_MUX_ANALOG); /* A11 */
  IOCSetConfigAndMux(21, IOC_CONFIG_PULL_CONTROL_NONE | IOC_CONFIG_INPUT_BUFFER_DISABLED, IOC_MUX_ANALOG); /* A10 */
#else
  IOCSetConfigAndMux(6, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(6, GPIO_OUTPUT_DISABLE);
  IOCSetConfigAndMux(20, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(20, GPIO_OUTPUT_DISABLE);
  IOCSetConfigAndMux(21, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(21, GPIO_OUTPUT_DISABLE);
#endif
  /* A7 (DIO24) unused by the data path (only A10/A11 matter) and tied to
   * ground on the board - configure as a plain tri-stated GPIO input
   * instead of analog, matching DIO8 below. */
  IOCSetConfigAndMux(24, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(24, GPIO_OUTPUT_DISABLE);
#if ADC_HOLD_POWER_ALWAYS_ON
  Power_setDependency(PowerLPF3_PERIPH_ADC0);
#endif
  adcMutex = xSemaphoreCreateMutex();
  chronoStartSem = xSemaphoreCreateBinary();

  /* Configure DIO8 as GPIO input */
  IOCSetConfigAndMux(8, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(8, GPIO_OUTPUT_DISABLE);

  /* DIO4, DIO11, DIO12 also unused/tied to ground on the board - same
   * tri-stated GPIO input treatment as DIO8/DIO24. */
  IOCSetConfigAndMux(4, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(4, GPIO_OUTPUT_DISABLE);
  IOCSetConfigAndMux(11, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(11, GPIO_OUTPUT_DISABLE);
  IOCSetConfigAndMux(12, IOC_CONFIG_PULL_CONTROL_NONE, IOC_MUX_GPIO);
  GPIOSetOutputEnableDio(12, GPIO_OUTPUT_DISABLE);


  /* Update User Configuration of the stack */
  user0Cfg.appServiceInfo->timerTickPeriod = ICall_getTickPeriod();
  user0Cfg.appServiceInfo->timerMaxMillisecond  = ICall_getMaxMSecs();

  /* Initialize all applications tasks */
#if BLE_ENABLED
#if defined(MS_OAD)
  if (MSOAD_InitIfRequired() == false)
  {
#ifndef MS_OAD_HALF_MODE_BUILD
    appMain();
#endif
  }
#else // !defined(MS_OAD)
  appMain();
#endif
#endif // BLE_ENABLED

  /* Periodically print A1/A7/A10/A11 ADC readings over the debug UART */
  //xTaskCreate(AdcPrintTask_fxn, "AdcPrint", 512, NULL, 1, NULL);

 //SetDIO3(true);
  /* Waits for a BLE command (CMD 0x02) to start a timed sampling run */
  xTaskCreate(ChronoSampleTask_fxn, "ChronoSample", 512, NULL, 1, NULL);

  /* Start the FreeRTOS scheduler */
  vTaskStartScheduler();

  return 0;

}

//*****************************************************************************
//
//! \brief Application defined stack overflow hook
//!
//! \param  none
//!
//! \return none
//!
//*****************************************************************************
void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName)
{
    //Handle FreeRTOS Stack Overflow
    AssertHandler(HAL_ASSERT_CAUSE_STACK_OVERFLOW_ERROR, 0);
}

/*******************************************************************************
 * @fn          AssertHandler
 *
 * @brief       This is the Application's callback handler for asserts raised
 *              in the stack.  When EXT_HAL_ASSERT is defined in the Stack Wrapper
 *              project this function will be called when an assert is raised,
 *              and can be used to observe or trap a violation from expected
 *              behavior.
 *
 *              As an example, for Heap allocation failures the Stack will raise
 *              HAL_ASSERT_CAUSE_OUT_OF_MEMORY as the assertCause and
 *              HAL_ASSERT_SUBCAUSE_NONE as the assertSubcause.  An application
 *              developer could trap any malloc failure on the stack by calling
 *              HAL_ASSERT_SPINLOCK under the matching case.
 *
 *              An application developer is encouraged to extend this function
 *              for use by their own application.  To do this, add assert.c
 *              to your project workspace, the path to assert.h (this can
 *              be found on the stack side). Asserts are raised by including
 *              assert.h and using macro HAL_ASSERT(cause) to raise an
 *              assert with argument assertCause.  the assertSubcause may be
 *              optionally set by macro HAL_ASSERT_SET_SUBCAUSE(subCause) prior
 *              to asserting the cause it describes. More information is
 *              available in assert.h.
 *
 * input parameters
 *
 * @param       assertCause    - Assert cause as defined in assert.h.
 * @param       assertSubcause - Optional assert subcause (see assert.h).
 *
 * output parameters
 *
 * @param       None.
 *
 * @return      None.
 */
void AssertHandler(uint8_t assertCause, uint8_t assertSubcause)
{
    // check the assert cause
    switch(assertCause)
    {
        case HAL_ASSERT_CAUSE_OUT_OF_MEMORY:
        {
            // ERROR: OUT OF MEMORY
            HAL_ASSERT_SPINLOCK;
            break;
        }

        case HAL_ASSERT_CAUSE_INTERNAL_ERROR:
        {
            // check the subcause
            if(assertSubcause == HAL_ASSERT_SUBCAUSE_FW_INERNAL_ERROR)
            {
                // ERROR: INTERNAL FW ERROR
                HAL_ASSERT_SPINLOCK;
            }
            else
            {
                // ERROR: INTERNAL ERROR
                HAL_ASSERT_SPINLOCK;
            }
            break;
        }

        case HAL_ASSERT_CAUSE_ICALL_ABORT:
        {
            HAL_ASSERT_SPINLOCK;
            break;
        }

        case HAL_ASSERT_CAUSE_ICALL_TIMEOUT:
        {
            HAL_ASSERT_SPINLOCK;
            break;
        }

        case HAL_ASSERT_CAUSE_WRONG_API_CALL:
        {
            HAL_ASSERT_SPINLOCK;
            break;
        }

        case HAL_ASSERT_CAUSE_STACK_OVERFLOW_ERROR:
        {
            HAL_ASSERT_SPINLOCK;
            break;
        }

        case HAL_ASSERT_CAUSE_LL_INIT_RNG_NOISE_FAILURE:
        {
            /*
             * Device must be reset to recover from this case.
             *
             * The HAL_ASSERT_SPINLOCK with is replacable with custom handling,
             * at the end of which Power_reset(); MUST be called.
             *
             * BLE5-stack functionality will be compromised when LL_initRNGNoise
             * fails.
             */
            HAL_ASSERT_SPINLOCK;
            break;
        }

        default:
        {
            HAL_ASSERT_SPINLOCK;
            break;
        }
    }

    return;
}

/*******************************************************************************
 */
