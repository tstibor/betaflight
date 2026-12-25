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

// Driver for the TI INA3221 voltage and current monitor.
// Register data: datasheet SBOS576C, section 8.2.

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if ENABLE_INA3221

#include "drivers/bus.h"
#include "drivers/bus_i2c_busdev.h"

#include "ina3221.h"

#ifndef INA3221_I2C_ADDRESS
#define INA3221_I2C_ADDRESS         0x40
#endif

#define INA3221_REG_CONFIG          0x00
#define INA3221_REG_SHUNT(channel)  (2 * (channel) - 1)
#define INA3221_REG_BUS(channel)    (2 * (channel))
// The die ID register is 0xFF, which the I2C drivers use for "no register".
#define INA3221_REG_MANUFACTURER_ID 0xFE

#define INA3221_MANUFACTURER_ID     0x5449

#define INA3221_CONFIG_CHANNEL_ENABLE(channel) (1 << (15 - (channel)))
#define INA3221_CONFIG_AVERAGE_16   (2 << 9)
#define INA3221_CONFIG_BUS_1100US   (4 << 6)
#define INA3221_CONFIG_SHUNT_1100US (4 << 3)
#define INA3221_CONFIG_CONTINUOUS   (7 << 0)

// A new averaged result is ready each 16 * (1.1 ms + 1.1 ms) = 35 ms.
#define INA3221_CONFIG              (INA3221_CONFIG_CHANNEL_ENABLE(INA3221_CHANNEL) \
                                    | INA3221_CONFIG_AVERAGE_16 \
                                    | INA3221_CONFIG_BUS_1100US \
                                    | INA3221_CONFIG_SHUNT_1100US \
                                    | INA3221_CONFIG_CONTINUOUS)

// The data is in bits 15 to 3. One step is 8 mV (bus) or 40 uV (shunt).
#define INA3221_DATA_DIVIDER        8
#define INA3221_BUS_MV_PER_LSB      8
#define INA3221_SHUNT_UV_PER_LSB    40

typedef struct ina3221Measurement_s {
    int16_t steps;
    uint8_t failures;
} ina3221Measurement_t;

static extDevice_t ina3221Dev;
static bool ina3221Detected;
static ina3221Measurement_t busMeasurement;
static ina3221Measurement_t shuntMeasurement;

static bool ina3221ReadRegister(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];

    if (!i2cBusReadRegisterBuffer(&ina3221Dev, reg, data, sizeof(data))) {
        return false;
    }

    *value = (data[0] << 8) | data[1];
    return true;
}

static int16_t ina3221Update(ina3221Measurement_t *measurement, uint8_t reg)
{
    if (!ina3221Detected) {
        return 0;
    }

    uint16_t value;
    if (ina3221ReadRegister(reg, &value)) {
        measurement->steps = (int16_t)value / INA3221_DATA_DIVIDER;
        measurement->failures = 0;
    } else if (measurement->failures < INA3221_MAX_READ_FAILURES) {
        measurement->failures++;
    } else {
        measurement->steps = 0;
    }

    return measurement->steps;
}

bool ina3221Init(void)
{
    ina3221Detected = false;
    busMeasurement = (ina3221Measurement_t){ 0 };
    shuntMeasurement = (ina3221Measurement_t){ 0 };

    if (!i2cBusSetInstance(&ina3221Dev, I2C_DEV_TO_CFG(INA3221_I2C_INSTANCE))) {
        return false;
    }
    ina3221Dev.busType_u.i2c.address = INA3221_I2C_ADDRESS;

    uint16_t manufacturerId;
    if (!ina3221ReadRegister(INA3221_REG_MANUFACTURER_ID, &manufacturerId) || manufacturerId != INA3221_MANUFACTURER_ID) {
        return false;
    }

    uint8_t config[2] = { INA3221_CONFIG >> 8, INA3221_CONFIG & 0xFF };
    ina3221Detected = i2cWriteBuffer(ina3221Dev.bus->busType_u.i2c.device, INA3221_I2C_ADDRESS, INA3221_REG_CONFIG, sizeof(config), config);

    return ina3221Detected;
}

uint16_t ina3221ReadMillivolts(void)
{
    const int16_t steps = ina3221Update(&busMeasurement, INA3221_REG_BUS(INA3221_CHANNEL));

    return steps > 0 ? steps * INA3221_BUS_MV_PER_LSB : 0;
}

int32_t ina3221ReadMilliamps(void)
{
    // microvolts / milliohms = milliamps
    return ina3221Update(&shuntMeasurement, INA3221_REG_SHUNT(INA3221_CHANNEL)) * INA3221_SHUNT_UV_PER_LSB / INA3221_SHUNT_MILLIOHMS;
}

#endif // ENABLE_INA3221
