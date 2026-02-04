/*
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * LPS node firmware.
 *
 * Copyright 2017, Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Foobar is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Foobar.  If not, see <http://www.gnu.org/licenses/>.
 */
/* flowdeck.c: Flow deck driver */
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_OPTICAL_FLOW_BACKEND_UART
#include "optical_flow_uart.h"
#else
#include "pmw3901.h"
#endif
#include "system.h"
#include "log.h"
#include "param.h"
#include "sleepus.h"
#include "config.h"
#include "stabilizer_types.h"
#include "estimator.h"
#include "cf_math.h"
#define DEBUG_MODULE "FLOW"
#include "debug_cf.h"

#define AVERAGE_HISTORY_LENGTH 4
#define OULIER_LIMIT 100
#define OULIER_LIMIT_UART 2000
#define LP_CONSTANT 0.8f
//#define USE_LP_FILTER
//#define USE_MA_SMOOTHING

#if defined(USE_MA_SMOOTHING)
static struct {
    float32_t averageX[AVERAGE_HISTORY_LENGTH];
    float32_t averageY[AVERAGE_HISTORY_LENGTH];
    size_t ptr;
} pixelAverages;
#endif

float dpixelx_previous = 0;
float dpixely_previous = 0;

static uint8_t outlierCount = 0;
static float stdFlow = 2.0f;

static bool isInit1 = false;
static bool isInit2 = false;

motionBurst_t currentMotion;

// Disables pushing the flow measurement in the EKF
static bool useFlowDisabled = false;

// Turn on adaptive standard deviation for the kalman filter
static bool useAdaptiveStd = true;

// Set standard deviation flow 
// (will not work if useAdaptiveStd is on)
static float flowStdFixed = 2.0f;

#if !CONFIG_OPTICAL_FLOW_BACKEND_UART
#define NCS_PIN CONFIG_SPI_PIN_CS0
#endif


static void flowdeckTask(void *param)
{
    systemWaitStart();
    initUsecTimer();
    uint64_t lastTime  = usecTimestamp();

    while (1) {
// if task watchdog triggered,flow frequency should set lower
#if CONFIG_OPTICAL_FLOW_BACKEND_UART
        // UART sensor streams at ~95Hz; sampling at 100Hz reduces "empty reads"
        // and makes logging/validation much easier.
        vTaskDelay(pdMS_TO_TICKS(10));
#else
  #if CONFIG_FREERTOS_UNICORE
        vTaskDelay(10);
  #else
        vTaskDelay(5);
  #endif
#endif

#if CONFIG_OPTICAL_FLOW_BACKEND_UART
        opticalFlowUartReadMotion(&currentMotion);
#else
        pmw3901ReadMotion(NCS_PIN, &currentMotion);
#endif

        // Flip motion information to comply with sensor mounting
        // (might need to be changed if mounted differently)
        int16_t accpx = -currentMotion.deltaY;
        int16_t accpy = -currentMotion.deltaX;

        // Outlier removal
#if CONFIG_OPTICAL_FLOW_BACKEND_UART
        if (abs(accpx) < OULIER_LIMIT_UART && abs(accpy) < OULIER_LIMIT_UART) {
#else
        if (abs(accpx) < OULIER_LIMIT && abs(accpy) < OULIER_LIMIT) {
#endif
        if (useAdaptiveStd)
        {
        // The standard deviation is fitted by measurements flying over low and high texture.
#if CONFIG_OPTICAL_FLOW_BACKEND_UART
        // UART stream does not provide shutter; use surface quality instead.
        float squal_f = (float)currentMotion.squal;
        stdFlow = -0.01257f * squal_f + 4.406f;
#else
        // SPI motion burst provides shutter time.
        float shutter_f = (float)currentMotion.shutter;
        stdFlow=0.0007984f *shutter_f + 0.4335f;
#endif


        if (stdFlow < 0.1f) stdFlow=0.1f;
        } else {
        stdFlow = flowStdFixed;
        }
            // Form flow measurement struct and push into the EKF
            flowMeasurement_t flowData;
            flowData.stdDevX = stdFlow;    // [pixels] should perhaps be made larger?
            flowData.stdDevY = stdFlow;    // [pixels] should perhaps be made larger?

// if task watchdog triggered,flow frequency should set lower
#if CONFIG_FREERTOS_UNICORE
            flowData.dt = 0.01;
#else
            flowData.dt = 0.005;
#endif

#if defined(USE_MA_SMOOTHING)
            // Use MA Smoothing
            pixelAverages.averageX[pixelAverages.ptr] = (float32_t)accpx;
            pixelAverages.averageY[pixelAverages.ptr] = (float32_t)accpy;

            float32_t meanX;
            float32_t meanY;

            xtensa_mean_f32(pixelAverages.averageX, AVERAGE_HISTORY_LENGTH, &meanX);
            xtensa_mean_f32(pixelAverages.averageY, AVERAGE_HISTORY_LENGTH, &meanY);

            pixelAverages.ptr = (pixelAverages.ptr + 1) % AVERAGE_HISTORY_LENGTH;

            flowData.dpixelx = (float)meanX;   // [pixels]
            flowData.dpixely = (float)meanY;   // [pixels]
#elif defined(USE_LP_FILTER)
            // Use LP filter measurements
            flowData.dpixelx = LP_CONSTANT * dpixelx_previous + (1.0f - LP_CONSTANT) * (float)accpx;
            flowData.dpixely = LP_CONSTANT * dpixely_previous + (1.0f - LP_CONSTANT) * (float)accpy;
            dpixelx_previous = flowData.dpixelx;
            dpixely_previous = flowData.dpixely;
#else
            // Use raw measurements
            flowData.dpixelx = (float)accpx;
            flowData.dpixely = (float)accpy;
#endif

            // Push measurements into the estimator
            if (!useFlowDisabled && currentMotion.motion == 0xB0) {
                flowData.dt = (float)(usecTimestamp()-lastTime)/1000000.0f;
                lastTime = usecTimestamp();
                estimatorEnqueueFlow(&flowData);
            }
        } else {
            outlierCount++;
        }
    }
}

// static void flowdeck1Init()
// {
//   if (isInit1 || isInit2) {
//     return;
//   }

//   // Initialize the VL53L0 sensor using the zRanger deck driver
//   const DeckDriver *zRanger = deckFindDriverByName("bcZRanger");
//   zRanger->init(NULL);

//   if (pmw3901Init(NCS_PIN))
//   {
//     xTaskCreate(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL,
//                 FLOW_TASK_PRI, NULL);

//     isInit1 = true;
//   }
// }

// static bool flowdeck1Test()
// {
//   if (!isInit1) {
//     DEBUG_PRINTD("Error while initializing the PMW3901 sensor\n");
//   }

//   // Test the VL53L0 driver
//   const DeckDriver *zRanger = deckFindDriverByName("bcZRanger");

//   return zRanger->test();
// }

void flowdeck2Init()
{
	if (isInit1 || isInit2) {
        return;
    }

    // Initialize the VL53L1 sensor using the zRanger deck driver
    // const DeckDriver *zRanger = deckFindDriverByName("bcZRanger2");
    // zRanger->init(NULL);

#if CONFIG_OPTICAL_FLOW_BACKEND_UART
    if (opticalFlowUartInit()) {
      // Wait briefly for first valid frames so we don't falsely enable POSHOLD mode
      // when the sensor is unplugged or wiring is wrong.
      const TickType_t start = xTaskGetTickCount();
      while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(500)) {
        if (opticalFlowUartTest()) {
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
      }

      if (opticalFlowUartTest()) {
        xTaskCreate(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL, FLOW_TASK_PRI, NULL);
        isInit2 = true;
      }
    }
#else
    if (pmw3901Init(NCS_PIN)) {
      xTaskCreate(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL, FLOW_TASK_PRI, NULL);
      isInit2 = true;
    }
#endif
}

bool flowdeck2Test()
{
    if (!isInit2) {
        DEBUG_PRINTD("Error while initializing the PMW3901 sensor\n");
    }

    // Test the VL53L1 driver
    //const DeckDriver *zRanger = deckFindDriverByName("bcZRanger2");

    return isInit2;//zRanger->test();
}

LOG_GROUP_START(motion)
LOG_ADD(LOG_UINT8, motion, &currentMotion.motion)
LOG_ADD(LOG_INT16, deltaX, &currentMotion.deltaX)
LOG_ADD(LOG_INT16, deltaY, &currentMotion.deltaY)
LOG_ADD(LOG_UINT16, shutter, &currentMotion.shutter)
LOG_ADD(LOG_UINT8, maxRaw, &currentMotion.maxRawData)
LOG_ADD(LOG_UINT8, minRaw, &currentMotion.minRawData)
LOG_ADD(LOG_UINT8, Rawsum, &currentMotion.rawDataSum)
LOG_ADD(LOG_UINT8, outlierCount, &outlierCount)
LOG_ADD(LOG_UINT8, squal, &currentMotion.squal)
LOG_ADD(LOG_FLOAT, std, &stdFlow)
LOG_GROUP_STOP(motion)

PARAM_GROUP_START(motion)
PARAM_ADD(PARAM_UINT8, disable, &useFlowDisabled)
PARAM_ADD(PARAM_UINT8, adaptive, &useAdaptiveStd)
PARAM_ADD(PARAM_FLOAT, flowStdFixed, &flowStdFixed)
PARAM_GROUP_STOP(motion)

PARAM_GROUP_START(deck)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcFlow, &isInit1)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcFlow2, &isInit2)
PARAM_GROUP_STOP(deck)
