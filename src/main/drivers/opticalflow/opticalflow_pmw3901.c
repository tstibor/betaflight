/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Driver for the PixArt PMW3901 optical flow sensor.
 *
 * The register values for the start sequence come from the Bitcraze PMW3901
 * driver, which has this licence:
 *
 * Copyright (c) 2017 Bitcraze AB
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "platform.h"

#if ENABLE_OPTICALFLOW_PMW3901

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"

#include "opticalflow_pmw3901.h"

#define PMW3901_SPI_CLOCK_HZ            2000000
#define PMW3901_WRITE                   0x80

#define PMW3901_REG_PRODUCT_ID          0x00
#define PMW3901_REG_MOTION_BURST        0x16
#define PMW3901_REG_POWER_UP_RESET      0x3A
#define PMW3901_REG_INVERSE_PRODUCT_ID  0x5F

#define PMW3901_PRODUCT_ID              0x49
#define PMW3901_INVERSE_PRODUCT_ID      0xB6
#define PMW3901_RESET_COMMAND           0x5A

// Time from the address to the data, and from the end of a write to CS high
#define PMW3901_ACCESS_DELAY_US         35
// Time between two accesses
#define PMW3901_COMMAND_DELAY_US        50

// PX4 uses the same scale and the same limit for an impossible count.
#define PMW3901_COUNTS_PER_RADIAN       385.0f
#define PMW3901_MAX_DELTA               240

#define PMW3901_MIN_RANGE_CM            8
#define PMW3901_MIN_QUALITY             30
#define PMW3901_GYRO_DELAY_US           20000

// A longer time between two reads gives no useful rate.
#define PMW3901_MAX_INTEGRATION_US      200000

typedef struct pmw3901Register_s {
    uint8_t reg;
    uint8_t value;
} pmw3901Register_t;

static const pmw3901Register_t pmw3901Init1[] = {
    { 0x7F, 0x00 }, { 0x61, 0xAD }, { 0x7F, 0x03 }, { 0x40, 0x00 }, { 0x7F, 0x05 },
    { 0x41, 0xB3 }, { 0x43, 0xF1 }, { 0x45, 0x14 }, { 0x5B, 0x32 }, { 0x5F, 0x34 },
    { 0x7B, 0x08 }, { 0x7F, 0x06 }, { 0x44, 0x1B }, { 0x40, 0xBF }, { 0x4E, 0x3F },
    { 0x7F, 0x08 }, { 0x65, 0x20 }, { 0x6A, 0x18 }, { 0x7F, 0x09 }, { 0x4F, 0xAF },
    { 0x5F, 0x40 }, { 0x48, 0x80 }, { 0x49, 0x80 }, { 0x57, 0x77 }, { 0x60, 0x78 },
    { 0x61, 0x78 }, { 0x62, 0x08 }, { 0x63, 0x50 }, { 0x7F, 0x0A }, { 0x45, 0x60 },
    { 0x7F, 0x00 }, { 0x4D, 0x11 }, { 0x55, 0x80 }, { 0x74, 0x1F }, { 0x75, 0x1F },
    { 0x4A, 0x78 }, { 0x4B, 0x78 }, { 0x44, 0x08 }, { 0x45, 0x50 }, { 0x64, 0xFF },
    { 0x65, 0x1F }, { 0x7F, 0x14 }, { 0x65, 0x60 }, { 0x66, 0x08 }, { 0x63, 0x78 },
    { 0x7F, 0x15 }, { 0x48, 0x58 }, { 0x7F, 0x07 }, { 0x41, 0x0D }, { 0x43, 0x14 },
    { 0x4B, 0x0E }, { 0x45, 0x0F }, { 0x44, 0x42 }, { 0x4C, 0x80 }, { 0x7F, 0x10 },
    { 0x5B, 0x02 }, { 0x7F, 0x07 }, { 0x40, 0x41 }, { 0x70, 0x00 },
};

static const pmw3901Register_t pmw3901Init2[] = {
    { 0x32, 0x44 }, { 0x7F, 0x07 }, { 0x40, 0x40 }, { 0x7F, 0x06 }, { 0x62, 0xF0 },
    { 0x63, 0x00 }, { 0x7F, 0x0D }, { 0x48, 0xC0 }, { 0x6F, 0xD5 }, { 0x7F, 0x00 },
    { 0x5B, 0xA0 }, { 0x4E, 0xA8 }, { 0x5A, 0x50 }, { 0x40, 0x80 },
};

typedef struct pmw3901Motion_s {
    uint8_t motion;
    uint8_t observation;
    uint8_t deltaXL;
    uint8_t deltaXH;
    uint8_t deltaYL;
    uint8_t deltaYH;
    uint8_t squal;
} pmw3901Motion_t;

static extDevice_t pmw3901Dev;
static opticalflowData_t pmw3901Data;
static timeUs_t lastReadUs;

// The delays are in the segment callbacks, so that the bus stays reserved. If not,
// a gyro read can start while the CS pin of this sensor is still low.
static busStatus_e pmw3901AddressSent(uintptr_t arg)
{
    UNUSED(arg);

    delayMicroseconds(PMW3901_ACCESS_DELAY_US);
    return BUS_READY;
}

static busStatus_e pmw3901WriteSent(uintptr_t arg)
{
    UNUSED(arg);

    delayMicroseconds(PMW3901_ACCESS_DELAY_US);
    IOHi(pmw3901Dev.busType_u.spi.csnPin);
    return BUS_READY;
}

static void pmw3901Transfer(busSegment_t *segments)
{
    // Do not queue behind a gyro read, because the delays would run in its interrupt.
    spiWait(&pmw3901Dev);
    spiSequence(&pmw3901Dev, segments);
    spiWait(&pmw3901Dev);
}

static void pmw3901Write(uint8_t reg, uint8_t value)
{
    uint8_t data[] = { reg | PMW3901_WRITE, value };
    busSegment_t segments[] = {
        {.u.buffers = {data, NULL}, sizeof(data), false, pmw3901WriteSent},
        {.u.link = {NULL, NULL}, 0, true, NULL},
    };
    pmw3901Transfer(segments);
    delayMicroseconds(PMW3901_COMMAND_DELAY_US);
}

static void pmw3901ReadBuffer(uint8_t reg, uint8_t *data, uint8_t length)
{
    busSegment_t segments[] = {
        {.u.buffers = {&reg, NULL}, sizeof(reg), false, pmw3901AddressSent},
        {.u.buffers = {NULL, data}, length, true, NULL},
        {.u.link = {NULL, NULL}, 0, true, NULL},
    };
    pmw3901Transfer(segments);
}

static uint8_t pmw3901Read(uint8_t reg)
{
    uint8_t value;
    pmw3901ReadBuffer(reg, &value, sizeof(value));
    delayMicroseconds(PMW3901_COMMAND_DELAY_US);
    return value;
}

static void pmw3901WriteTable(const pmw3901Register_t *table, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        pmw3901Write(table[i].reg, table[i].value);
    }
}

// Reads the motion since the last read. Returns false if the data is not possible.
static bool pmw3901ReadMotion(int16_t *deltaX, int16_t *deltaY, uint8_t *squal)
{
    // The burst has more data, but CS high can end it at any time.
    pmw3901Motion_t motion;
    pmw3901ReadBuffer(PMW3901_REG_MOTION_BURST, (uint8_t *)&motion, sizeof(motion));

    *deltaX = (int16_t)((motion.deltaXH << 8) | motion.deltaXL);
    *deltaY = (int16_t)((motion.deltaYH << 8) | motion.deltaYL);
    *squal = motion.squal;

    // 0xFF is what the bus returns when no device answers
    return *squal != 0xFF && abs(*deltaX) <= PMW3901_MAX_DELTA && abs(*deltaY) <= PMW3901_MAX_DELTA;
}

static void pmw3901Init(opticalflowDev_t *dev)
{
    UNUSED(dev);

    int16_t deltaX, deltaY;
    uint8_t squal;
    pmw3901ReadMotion(&deltaX, &deltaY, &squal);
    delay(1);

    pmw3901WriteTable(pmw3901Init1, ARRAYLEN(pmw3901Init1));
    delay(100);
    pmw3901WriteTable(pmw3901Init2, ARRAYLEN(pmw3901Init2));

    lastReadUs = micros();
    pmw3901Data = (opticalflowData_t){ .timeStampUs = lastReadUs };
}

static void pmw3901Update(opticalflowDev_t *dev)
{
    UNUSED(dev);

    int16_t deltaX, deltaY;
    uint8_t squal;
    const bool plausible = pmw3901ReadMotion(&deltaX, &deltaY, &squal);

    const timeUs_t nowUs = micros();
    const timeDelta_t intervalUs = cmpTimeUs(nowUs, lastReadUs);
    lastReadUs = nowUs;

    const bool valid = plausible && intervalUs > 0 && intervalUs <= PMW3901_MAX_INTEGRATION_US;
    const float ratePerCount = valid ? 1e6f / (PMW3901_COUNTS_PER_RADIAN * intervalUs) : 0.0f;

    pmw3901Data.timeStampUs = nowUs;
    pmw3901Data.flowRate.x = deltaX * ratePerCount;
    pmw3901Data.flowRate.y = deltaY * ratePerCount;
    pmw3901Data.quality = valid ? MIN(squal, 100) : 0;
}

static void pmw3901GetData(opticalflowDev_t *dev, opticalflowData_t *result)
{
    UNUSED(dev);

    *result = pmw3901Data;
}

// Keep the sensor off the bus until the driver uses it. The gyro can be on the same bus.
void pmw3901PreInit(void)
{
    ioPreinitByTag(IO_TAG(PMW3901_CS_PIN), IOCFG_OUT_PP, PREINIT_PIN_STATE_HIGH);
}

bool pmw3901Detect(opticalflowDev_t *dev)
{
    const IO_t csPin = IOGetByTag(IO_TAG(PMW3901_CS_PIN));
    if (!IOIsFreeOrPreinit(csPin) || !spiSetBusInstance(&pmw3901Dev, SPI_DEV_TO_CFG(spiDeviceByInstance((const spiResource_t *)PMW3901_SPI_INSTANCE)))) {
        return false;
    }

    IOInit(csPin, OWNER_SPI_CS, 0);
    IOConfigGPIO(csPin, IOCFG_OUT_PP);
    IOHi(csPin);
    pmw3901Dev.busType_u.spi.csnPin = csPin;
    spiSetClkDivisor(&pmw3901Dev, spiCalculateDivider(PMW3901_SPI_CLOCK_HZ));
    spiSetClkPhasePolarity(&pmw3901Dev, false);
#ifdef USE_DMA
    // A blocking transfer ends in the time slot of the task, before the next gyro read.
    spiDmaEnable(&pmw3901Dev, false);
#endif

    pmw3901Write(PMW3901_REG_POWER_UP_RESET, PMW3901_RESET_COMMAND);
    delay(5);

    if (pmw3901Read(PMW3901_REG_PRODUCT_ID) != PMW3901_PRODUCT_ID
        || pmw3901Read(PMW3901_REG_INVERSE_PRODUCT_ID) != PMW3901_INVERSE_PRODUCT_ID) {
        return false;
    }

    dev->delayMs = OPTICALFLOW_PMW3901_TASK_PERIOD_MS;
    dev->minRangeCm = PMW3901_MIN_RANGE_CM;
    dev->minQualityThreshold = PMW3901_MIN_QUALITY;
    dev->gyroDelayUs = PMW3901_GYRO_DELAY_US;
    dev->init = pmw3901Init;
    dev->update = pmw3901Update;
    dev->read = pmw3901GetData;

    return true;
}

#endif // ENABLE_OPTICALFLOW_PMW3901
