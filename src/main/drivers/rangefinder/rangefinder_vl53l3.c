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
 * Driver for the ST VL53L3CX time-of-flight distance sensor.
 *
 * The configuration table and the start sequence come from the ST VL53L1X API
 * (STSW-IMG009), which has this licence:
 *
 * Copyright (c) 2017, STMicroelectronics - All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_RANGEFINDER_VL53L3

#include "common/maths.h"
#include "common/utils.h"

#include "drivers/bus_i2c.h"
#include "drivers/time.h"

#include "rangefinder_vl53l3.h"

#define VL53L3_I2C_ADDRESS                  0x29
#define VL53L3_MAX_RANGE_CM                 300
#define VL53L3_DETECTION_CONE_DECIDEGREES   250

#define VL53L3_REG_SOFT_RESET               0x0000
#define VL53L3_REG_VHV_TIMEOUT_LOOP_BOUND   0x0008
#define VL53L3_REG_VHV_INIT                 0x000B
#define VL53L3_REG_CONFIG_START             0x002D
#define VL53L3_REG_GPIO_STATUS              0x0031
#define VL53L3_REG_TIMEOUT_MACROP_A         0x005E
#define VL53L3_REG_TIMEOUT_MACROP_B         0x0061
#define VL53L3_REG_INTERMEASUREMENT_PERIOD  0x006C
#define VL53L3_REG_INTERRUPT_CLEAR          0x0086
#define VL53L3_REG_MODE_START               0x0087
#define VL53L3_REG_RANGE_STATUS             0x0089
#define VL53L3_REG_RANGE_MM                 0x0096
#define VL53L3_REG_OSC_CALIBRATE            0x00DE
#define VL53L3_REG_SYSTEM_STATUS            0x00E5
#define VL53L3_REG_MODEL_ID                 0x010F

#define VL53L3_MODEL_ID                     0xEAAA
#define VL53L3_SYSTEM_STATUS_BOOTED         0x03
#define VL53L3_MODE_START_TIMED             0x40
#define VL53L3_MODE_STOP                    0x00
#define VL53L3_RANGE_STATUS_MASK            0x1F
#define VL53L3_RANGE_STATUS_VALID           9

// Timeout values for a 33 ms measurement in the long distance mode.
#define VL53L3_TIMEOUT_MACROP_A_33MS        0x0060
#define VL53L3_TIMEOUT_MACROP_B_33MS        0x006E

// The driver uses one task period for each step. It must read the status and the
// distance before the next measurement replaces them.
#define VL53L3_MEASUREMENT_PERIOD_MS        50

#define VL53L3_TIMEOUT_MS                   500

// The largest write that all I2C drivers can queue. The ESP32 FIFO has 32 bytes.
#define VL53L3_WRITE_CHUNK                  16

// The I2C drivers send no register byte for this value.
#define VL53L3_NO_REGISTER                  0xFF

typedef enum {
    VL53L3_STATE_FAILED = 0,
    VL53L3_STATE_WAIT_READY,
    VL53L3_STATE_READ_STATUS,
    VL53L3_STATE_READ_DISTANCE,
    VL53L3_STATE_CLEAR_INTERRUPT,
} vl53l3State_e;

// Registers 0x2D to 0x87: long distance mode, interrupt on a new sample, active high.
static const uint8_t vl53l3Config[] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, // 0x2D
    0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, // 0x35
    0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, // 0x3D
    0x00, 0x20, 0x0B, 0x00, 0x00, 0x02, 0x0A, 0x21, // 0x45
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8, // 0x4D
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00, // 0x55
    0x00, 0x01, 0xCC, 0x0F, 0x01, 0xF1, 0x0D, 0x01, // 0x5D
    0x68, 0x00, 0x80, 0x08, 0xB8, 0x00, 0x00, 0x00, // 0x65
    0x00, 0x0F, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x6D
    0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00, // 0x75
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, // 0x7D
    0x01, 0x00, 0x00, // 0x85
};

static vl53l3State_e state;
static bool rangeValid;
static int32_t latestDistance;

static bool vl53l3Write(uint16_t reg, const uint8_t *data, uint8_t length)
{
    // The register address has 16 bits. The I2C driver sends the high byte as the register.
    uint8_t buffer[VL53L3_WRITE_CHUNK + 1];
    buffer[0] = reg & 0xFF;
    memcpy(&buffer[1], data, length);

    if (!i2cWriteBuffer(VL53L3_I2C_INSTANCE, VL53L3_I2C_ADDRESS, reg >> 8, length + 1, buffer)) {
        return false;
    }

    // Some I2C drivers send in the background and use the buffer until the end.
    bool error = false;
    while (i2cBusy(VL53L3_I2C_INSTANCE, &error)) {
        // i2cBusy() has a timeout
    }
    return !error;
}

static bool vl53l3Write8(uint16_t reg, uint8_t value)
{
    return vl53l3Write(reg, &value, 1);
}

static bool vl53l3Write16(uint16_t reg, uint16_t value)
{
    const uint8_t data[] = { value >> 8, value & 0xFF };
    return vl53l3Write(reg, data, sizeof(data));
}

static bool vl53l3Write32(uint16_t reg, uint32_t value)
{
    return vl53l3Write16(reg, value >> 16) && vl53l3Write16(reg + 2, value & 0xFFFF);
}

static bool vl53l3Read(uint16_t reg, uint8_t *data, uint8_t length)
{
    return i2cWrite(VL53L3_I2C_INSTANCE, VL53L3_I2C_ADDRESS, reg >> 8, reg & 0xFF)
        && i2cRead(VL53L3_I2C_INSTANCE, VL53L3_I2C_ADDRESS, VL53L3_NO_REGISTER, length, data);
}

static bool vl53l3Read16(uint16_t reg, uint16_t *value)
{
    uint8_t data[2];
    if (!vl53l3Read(reg, data, sizeof(data))) {
        return false;
    }
    *value = (data[0] << 8) | data[1];
    return true;
}

static bool vl53l3WaitForBits(uint16_t reg, uint8_t mask)
{
    const timeMs_t startMs = millis();
    do {
        uint8_t value;
        if (vl53l3Read(reg, &value, 1) && (value & mask) == mask) {
            return true;
        }
        delay(1);
    } while (cmp32(millis(), startMs) < VL53L3_TIMEOUT_MS);

    return false;
}

static bool vl53l3Reset(void)
{
    // The sensor keeps its power when only the MCU restarts.
    if (!vl53l3Write8(VL53L3_REG_SOFT_RESET, 0)) {
        return false;
    }
    delay(1);
    if (!vl53l3Write8(VL53L3_REG_SOFT_RESET, 1)) {
        return false;
    }
    delay(2);
    return vl53l3WaitForBits(VL53L3_REG_SYSTEM_STATUS, VL53L3_SYSTEM_STATUS_BOOTED);
}

static bool vl53l3Configure(void)
{
    for (unsigned i = 0; i < sizeof(vl53l3Config); i += VL53L3_WRITE_CHUNK) {
        if (!vl53l3Write(VL53L3_REG_CONFIG_START + i, &vl53l3Config[i], MIN(sizeof(vl53l3Config) - i, (unsigned)VL53L3_WRITE_CHUNK))) {
            return false;
        }
    }

    // The first measurement does the calibration for the temperature.
    if (!vl53l3Write8(VL53L3_REG_MODE_START, VL53L3_MODE_START_TIMED)
        || !vl53l3WaitForBits(VL53L3_REG_GPIO_STATUS, 1)
        || !vl53l3Write8(VL53L3_REG_INTERRUPT_CLEAR, 1)
        || !vl53l3Write8(VL53L3_REG_MODE_START, VL53L3_MODE_STOP)
        || !vl53l3Write8(VL53L3_REG_VHV_TIMEOUT_LOOP_BOUND, 0x09)
        || !vl53l3Write8(VL53L3_REG_VHV_INIT, 0)) {
        return false;
    }

    uint16_t oscCalibrate;
    if (!vl53l3Read16(VL53L3_REG_OSC_CALIBRATE, &oscCalibrate)) {
        return false;
    }
    const uint32_t periodTicks = (oscCalibrate & 0x3FF) * VL53L3_MEASUREMENT_PERIOD_MS * 1.075f;

    return vl53l3Write16(VL53L3_REG_TIMEOUT_MACROP_A, VL53L3_TIMEOUT_MACROP_A_33MS)
        && vl53l3Write16(VL53L3_REG_TIMEOUT_MACROP_B, VL53L3_TIMEOUT_MACROP_B_33MS)
        && vl53l3Write32(VL53L3_REG_INTERMEASUREMENT_PERIOD, periodTicks)
        && vl53l3Write8(VL53L3_REG_MODE_START, VL53L3_MODE_START_TIMED);
}

static void vl53l3Init(rangefinderDev_t *dev)
{
    UNUSED(dev);

    latestDistance = RANGEFINDER_NO_NEW_DATA;
    state = vl53l3Reset() && vl53l3Configure() ? VL53L3_STATE_WAIT_READY : VL53L3_STATE_FAILED;
}

// Each call does one short transfer, because some I2C drivers block.
static void vl53l3Update(rangefinderDev_t *dev)
{
    UNUSED(dev);

    uint8_t value;
    uint16_t distanceMm;
    bool ack = true;

    switch (state) {
    case VL53L3_STATE_WAIT_READY:
        ack = vl53l3Read(VL53L3_REG_GPIO_STATUS, &value, 1);
        if (ack && (value & 1)) {
            state = VL53L3_STATE_READ_STATUS;
        }
        break;

    case VL53L3_STATE_READ_STATUS:
        ack = vl53l3Read(VL53L3_REG_RANGE_STATUS, &value, 1);
        rangeValid = ack && (value & VL53L3_RANGE_STATUS_MASK) == VL53L3_RANGE_STATUS_VALID;
        state = VL53L3_STATE_READ_DISTANCE;
        break;

    case VL53L3_STATE_READ_DISTANCE:
        ack = vl53l3Read16(VL53L3_REG_RANGE_MM, &distanceMm);
        if (ack) {
            const bool inRange = rangeValid && distanceMm <= VL53L3_MAX_RANGE_CM * 10;
            latestDistance = inRange ? (distanceMm + 5) / 10 : RANGEFINDER_OUT_OF_RANGE;
        }
        state = VL53L3_STATE_CLEAR_INTERRUPT;
        break;

    case VL53L3_STATE_CLEAR_INTERRUPT:
        ack = vl53l3Write8(VL53L3_REG_INTERRUPT_CLEAR, 1);
        if (ack) {
            state = VL53L3_STATE_WAIT_READY;
        }
        break;

    case VL53L3_STATE_FAILED:
        ack = false;
        break;
    }

    if (!ack) {
        latestDistance = RANGEFINDER_HARDWARE_FAILURE;
    }
}

static int32_t vl53l3GetDistance(rangefinderDev_t *dev)
{
    UNUSED(dev);

    const int32_t distance = latestDistance;
    latestDistance = RANGEFINDER_NO_NEW_DATA;
    return distance;
}

bool vl53l3Detect(rangefinderDev_t *dev)
{
    uint16_t modelId;
    if (!vl53l3Read16(VL53L3_REG_MODEL_ID, &modelId) || modelId != VL53L3_MODEL_ID) {
        return false;
    }

    dev->delayMs = RANGEFINDER_VL53L3_TASK_PERIOD_MS;
    dev->maxRangeCm = VL53L3_MAX_RANGE_CM;
    dev->detectionConeDeciDegrees = VL53L3_DETECTION_CONE_DECIDEGREES;
    dev->detectionConeExtendedDeciDegrees = VL53L3_DETECTION_CONE_DECIDEGREES;
    dev->init = vl53l3Init;
    dev->update = vl53l3Update;
    dev->read = vl53l3GetDistance;

    return true;
}

#endif // ENABLE_RANGEFINDER_VL53L3
