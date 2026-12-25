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
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/opticalflow/opticalflow_pmw3901.h"
}

#include "gtest/gtest.h"

namespace {

std::map<uint8_t, uint8_t> registers;
uint32_t nowUs;
bool connected;
bool csFree;

class OpticalflowPmw3901Test : public ::testing::Test {
protected:
    opticalflowDev_t dev{};
    opticalflowData_t data{};

    void SetUp() override
    {
        registers.clear();
        registers[0x00] = 0x49;
        registers[0x5F] = 0xB6;
        nowUs = 0;
        connected = true;
        csFree = true;
    }

    void start()
    {
        ASSERT_TRUE(pmw3901Detect(&dev));
        dev.init(&dev);
    }

    void sample(int16_t x, int16_t y, uint8_t squal, uint32_t intervalUs)
    {
        registers[0x03] = x & 0xFF;
        registers[0x04] = (x >> 8) & 0xFF;
        registers[0x05] = y & 0xFF;
        registers[0x06] = (y >> 8) & 0xFF;
        registers[0x07] = squal;
        nowUs += intervalUs;
        dev.update(&dev);
        dev.read(&dev, &data);
    }
};

TEST_F(OpticalflowPmw3901Test, DetectsOnlyThisSensor)
{
    EXPECT_TRUE(pmw3901Detect(&dev));
    registers[0x5F] = 0x00;
    EXPECT_FALSE(pmw3901Detect(&dev));
    connected = false;
    EXPECT_FALSE(pmw3901Detect(&dev));
}

TEST_F(OpticalflowPmw3901Test, DoesNotTakeAPinThatIsInUse)
{
    csFree = false;
    EXPECT_FALSE(pmw3901Detect(&dev));
}

TEST_F(OpticalflowPmw3901Test, ConvertsCountsToRate)
{
    start();
    sample(77, -154, 80, 20000);        // 0.2 and -0.4 rad in 20 ms
    EXPECT_FLOAT_EQ(10.0f, data.flowRate.x);
    EXPECT_FLOAT_EQ(-20.0f, data.flowRate.y);
    EXPECT_EQ(80, data.quality);
    EXPECT_EQ(nowUs, data.timeStampUs);

    sample(77, 0, 169, 40000);          // the same angle in twice the time
    EXPECT_FLOAT_EQ(5.0f, data.flowRate.x);
    EXPECT_EQ(100, data.quality);
}

TEST_F(OpticalflowPmw3901Test, GivesNoQualityToBadData)
{
    start();
    sample(241, 0, 80, 20000);
    EXPECT_EQ(0, data.quality);
    EXPECT_FLOAT_EQ(0.0f, data.flowRate.x);

    sample(10, 10, 80, 0);              // no time between two reads
    EXPECT_EQ(0, data.quality);
    sample(10, 10, 80, 200001);
    EXPECT_EQ(0, data.quality);

    connected = false;
    sample(10, 10, 80, 20000);
    EXPECT_EQ(0, data.quality);
    EXPECT_FLOAT_EQ(0.0f, data.flowRate.y);
}

} // namespace

extern "C" {

uint32_t micros(void) { return nowUs; }
void delay(uint32_t ms) { nowUs += ms * 1000; }
void delayMicroseconds(uint32_t us) { nowUs += us; }

IO_t IOGetByTag(ioTag_t) { return NULL; }
bool IOIsFreeOrPreinit(IO_t) { return csFree; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void ioPreinitByTag(ioTag_t, uint8_t, ioPreinitPinState_e) {}

spiDevice_e spiDeviceByInstance(const spiResource_t *) { return SPIDEV_1; }
bool spiSetBusInstance(extDevice_t *, uint32_t) { return true; }
uint16_t spiCalculateDivider(uint32_t) { return 1; }
void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
void spiSetClkPhasePolarity(const extDevice_t *, bool) {}
void spiDmaEnable(const extDevice_t *, bool) {}

void spiWait(const extDevice_t *) {}

void spiSequence(const extDevice_t *, busSegment_t *segments)
{
    const uint8_t reg = segments[0].u.buffers.txData[0];
    // CS must stay low during the delay after the first segment.
    ASSERT_FALSE(segments[0].negateCS);
    ASSERT_NE(nullptr, segments[0].callback);
    const uint32_t startUs = nowUs;
    EXPECT_EQ(BUS_READY, segments[0].callback(0));
    EXPECT_GE(nowUs - startUs, 35u);
    nowUs = startUs;

    if (reg & 0x80) {
        EXPECT_EQ(2, segments[0].len);
        EXPECT_EQ(0, segments[1].len);
        return;
    }

    EXPECT_EQ(1, segments[0].len);
    EXPECT_TRUE(segments[1].negateCS);
    EXPECT_EQ(0, segments[2].len);
    for (int i = 0; i < segments[1].len; i++) {
        // Register 0x16 starts a burst: motion, observation, delta X, delta Y, SQUAL.
        static const uint8_t burst[] = { 0x02, 0x15, 0x03, 0x04, 0x05, 0x06, 0x07 };
        ASSERT_TRUE(reg != 0x16 || i < 7);
        segments[1].u.buffers.rxData[i] = !connected ? 0xFF : registers[reg == 0x16 ? burst[i] : reg];
    }
}

}
