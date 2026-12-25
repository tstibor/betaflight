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

#include <map>

extern "C" {
#include "platform.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/ina3221.h"
}

#include "gtest/gtest.h"

namespace {

busDevice_t bus;
std::map<uint8_t, uint16_t> registers;
bool busWorks;
int readCount;

class Ina3221Test : public ::testing::Test {
protected:
    void SetUp() override
    {
        registers = { { 0x00, 0x7127 }, { 0xFF, 0x3220 } };
        busWorks = true;
        readCount = 0;
    }
};

TEST_F(Ina3221Test, ConfiguresOnlyTheSelectedChannel)
{
    ASSERT_TRUE(ina3221Init());
    // Channel 2, 16 averages, 1.1 ms conversions, continuous shunt and bus.
    EXPECT_EQ(0x2527, registers[0x00]);
}

TEST_F(Ina3221Test, ConvertsVoltageAndCurrent)
{
    ASSERT_TRUE(ina3221Init());

    registers[0x04] = 525 << 3;     // 525 * 8 mV
    registers[0x03] = 250 << 3;     // 250 * 40 uV = 10 mV across 10 mOhm
    EXPECT_EQ(4200, ina3221ReadMillivolts());
    EXPECT_EQ(1000, ina3221ReadMilliamps());
}

TEST_F(Ina3221Test, HandlesNegativeValues)
{
    ASSERT_TRUE(ina3221Init());

    registers[0x03] = 0xC180;       // -80 mV, the datasheet example
    registers[0x04] = 0xFFF8;       // -8 mV
    EXPECT_EQ(-8000, ina3221ReadMilliamps());
    EXPECT_EQ(0, ina3221ReadMillivolts());
}

TEST_F(Ina3221Test, DoesNotReadAMissingOrWrongDevice)
{
    registers[0xFF] = 0x1234;
    EXPECT_FALSE(ina3221Init());
    busWorks = false;
    EXPECT_FALSE(ina3221Init());

    readCount = 0;
    EXPECT_EQ(0, ina3221ReadMillivolts());
    EXPECT_EQ(0, ina3221ReadMilliamps());
    EXPECT_EQ(0, readCount);
}

TEST_F(Ina3221Test, HoldsTheValueForShortFailuresOnly)
{
    ASSERT_TRUE(ina3221Init());
    registers[0x04] = 500 << 3;
    ASSERT_EQ(4000, ina3221ReadMillivolts());

    busWorks = false;
    for (int i = 0; i < INA3221_MAX_READ_FAILURES; i++) {
        EXPECT_EQ(4000, ina3221ReadMillivolts());
    }
    EXPECT_EQ(0, ina3221ReadMillivolts());

    busWorks = true;
    EXPECT_EQ(4000, ina3221ReadMillivolts());
}

} // namespace

extern "C" {

bool i2cBusSetInstance(extDevice_t *dev, uint32_t device)
{
    EXPECT_EQ(static_cast<uint32_t>(I2C_DEV_TO_CFG(I2CDEV_1)), device);
    bus.busType_u.i2c.device = I2CDEV_1;
    dev->bus = &bus;
    return true;
}

bool i2cBusReadRegisterBuffer(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    EXPECT_EQ(0x40, dev->busType_u.i2c.address);
    EXPECT_EQ(2, length);
    readCount++;
    if (!busWorks) {
        return false;
    }
    data[0] = registers[reg] >> 8;
    data[1] = registers[reg] & 0xFF;
    return true;
}

bool i2cWriteBuffer(i2cDevice_e device, uint8_t address, uint8_t reg, uint8_t length, uint8_t *data)
{
    EXPECT_EQ(I2CDEV_1, device);
    EXPECT_EQ(0x40, address);
    EXPECT_EQ(2, length);
    registers[reg] = (data[0] << 8) | data[1];
    return busWorks;
}

}
