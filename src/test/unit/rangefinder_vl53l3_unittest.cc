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
#include "drivers/bus_i2c.h"
#include "drivers/rangefinder/rangefinder_vl53l3.h"
}

#include "gtest/gtest.h"

namespace {

std::map<uint16_t, uint8_t> registers;
uint16_t readIndex;
uint32_t nowMs;
bool busWorks;
bool measures;
int transfers;

void writeRegister(uint16_t reg, uint8_t value)
{
    registers[reg] = value;
    if (reg == 0x86) {
        registers[0x31] = 0;
    }
    if (reg == 0x87 && value == 0x40 && measures) {
        registers[0x31] = 1;
    }
}

class RangefinderVl53l3Test : public ::testing::Test {
protected:
    rangefinderDev_t dev{};

    void SetUp() override
    {
        registers.clear();
        registers[0x010F] = 0xEA;
        registers[0x0110] = 0xAA;
        registers[0xE5] = 0x03;
        registers[0xDE] = 0x01;     // 0x01F4 = 500
        registers[0xDF] = 0xF4;
        nowMs = 0;
        busWorks = true;
        measures = true;
    }

    void start()
    {
        ASSERT_TRUE(vl53l3Detect(&dev));
        dev.init(&dev);
        registers[0x31] = 0;
    }

    void setResult(uint8_t status, uint16_t mm)
    {
        registers[0x89] = status;
        registers[0x96] = mm >> 8;
        registers[0x97] = mm & 0xFF;
        registers[0x31] = 1;
    }

    // Returns the first result that is not "no new data".
    int32_t nextResult()
    {
        for (int i = 0; i < 6; i++) {
            transfers = 0;
            dev.update(&dev);
            EXPECT_LE(transfers, 2);
            const int32_t distance = dev.read(&dev);
            if (distance != RANGEFINDER_NO_NEW_DATA) {
                return distance;
            }
        }
        return RANGEFINDER_NO_NEW_DATA;
    }
};

TEST_F(RangefinderVl53l3Test, RejectsOtherDevices)
{
    registers[0x0110] = 0xCC;
    EXPECT_FALSE(vl53l3Detect(&dev));
    busWorks = false;
    EXPECT_FALSE(vl53l3Detect(&dev));
}

TEST_F(RangefinderVl53l3Test, WritesTheConfiguration)
{
    start();
    EXPECT_EQ(0x01, registers[0x30]);   // interrupt active high
    EXPECT_EQ(0x20, registers[0x46]);   // interrupt on a new sample
    EXPECT_EQ(0xFF, registers[0x80]);   // the full field of view
    EXPECT_EQ(0x60, registers[0x5F]);
    EXPECT_EQ(0x6E, registers[0x62]);
    EXPECT_EQ(26875, (registers[0x6E] << 8) | registers[0x6F]);  // 500 * 50 * 1.075
    EXPECT_EQ(0x40, registers[0x87]);   // running
}

TEST_F(RangefinderVl53l3Test, ReportsEachMeasurementOnce)
{
    start();
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, nextResult());

    setResult(9, 1234);
    EXPECT_EQ(123, nextResult());
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, nextResult());

    setResult(0xE9, 306);               // the high bits are not part of the status
    EXPECT_EQ(31, nextResult());
}

TEST_F(RangefinderVl53l3Test, RejectsInvalidAndFarMeasurements)
{
    start();
    setResult(4, 500);
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, nextResult());
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, nextResult());
    setResult(9, 3000);
    EXPECT_EQ(300, nextResult());
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, nextResult());
    setResult(9, 3001);
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, nextResult());
}

TEST_F(RangefinderVl53l3Test, RecoversFromBusFailure)
{
    start();
    busWorks = false;
    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, nextResult());
    busWorks = true;
    setResult(9, 800);
    EXPECT_EQ(80, nextResult());
}

TEST_F(RangefinderVl53l3Test, FailsWhenTheSensorDoesNotMeasure)
{
    measures = false;
    start();
    EXPECT_LT(nowMs, 1000u);
    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, nextResult());
}

} // namespace

extern "C" {

uint32_t millis(void) { return nowMs; }
void delay(uint32_t ms) { nowMs += ms; }

bool i2cBusy(i2cDevice_e, bool *error)
{
    *error = false;
    return false;
}

bool i2cWriteBuffer(i2cDevice_e device, uint8_t address, uint8_t reg, uint8_t length, uint8_t *data)
{
    EXPECT_EQ(I2CDEV_1, device);
    EXPECT_EQ(0x29, address);
    EXPECT_LE(length + 2, 32);          // ESP32 FIFO
    transfers++;
    if (!busWorks) {
        return false;
    }
    readIndex = (reg << 8) | data[0];
    for (int i = 1; i < length; i++) {
        writeRegister(readIndex++, data[i]);
    }
    return true;
}

bool i2cWrite(i2cDevice_e device, uint8_t address, uint8_t reg, uint8_t data)
{
    return i2cWriteBuffer(device, address, reg, 1, &data);
}

bool i2cRead(i2cDevice_e, uint8_t address, uint8_t reg, uint8_t length, uint8_t *buffer)
{
    EXPECT_EQ(0x29, address);
    EXPECT_EQ(0xFF, reg);
    transfers++;
    for (int i = 0; busWorks && i < length; i++) {
        buffer[i] = registers[readIndex++];
    }
    return busWorks;
}

}
