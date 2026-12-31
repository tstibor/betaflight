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

// M5Stack StampFly (K138): Stamp-S3, 4 brushed motors.
// Pins: docs.m5stack.com "Stamp Fly", github.com/m5stack/M5StampFly.
// PAn is GPIOn on the ESP32 platform.
// Build: make CONFIG=STAMPFLY CONFIG_DIR=.

#pragma once

#define FC_TARGET_MCU           ESP32S3

#define BOARD_NAME              STAMPFLY
#define MANUFACTURER_ID         CUST

// IMU: BMI270 on SPI
#define USE_GYRO
#define USE_ACC
#define USE_ACCGYRO_BMI270
#define SPI0_SCK_PIN            PA44
#define SPI0_SDI_PIN            PA43
#define SPI0_SDO_PIN            PA14
#define GYRO_1_SPI_INSTANCE     SPI0
#define GYRO_1_CS_PIN           PA46
#define GYRO_1_EXTI_PIN         PA11
#define GYRO_1_ALIGN            CW90_DEG
#define DEFAULT_PID_PROCESS_DENOM 2

// Optical flow: PMW3901 on the IMU bus
// To use the sensor: feature OPTICALFLOW, set opticalflow_hardware = PMW3901
#define ENABLE_OPTICALFLOW_PMW3901 1
#define PMW3901_SPI_INSTANCE    SPI0
#define PMW3901_CS_PIN          PA12

// Distance sensor: the bottom VL53L3CX, I2C address 0x29.
// The front sensor has the same address. Hold its XSHUT (GPIO9) low.
// To use the sensor: feature RANGEFINDER, set rangefinder_hardware = VL53L3
#define ENABLE_RANGEFINDER_VL53L3 1
#define VL53L3_I2C_INSTANCE     I2CDEV_1
#define PINIO1_PIN              PA9

// Barometer: BMP280 on I2C, address 0x76
#define USE_BARO
#define USE_BARO_BMP280
#define DEFAULT_BARO_BMP280
// Bus 1, because the ESP32 I2C pin table has GPIO3 and GPIO4 only there.
#define I2C_DEVICE              I2CDEV_1
#define BARO_I2C_INSTANCE       I2CDEV_1
#define I2C1_SDA_PIN            PA3
#define I2C1_SCL_PIN            PA4
// The ESP32 I2C driver blocks during a transfer. A slow bus makes the BARO
// task late, and then the LOAD flag blocks arming.
#define I2C1_CLOCKSPEED         800
#define I2C_FULL_RECONFIGURABILITY

// Brushed motors: 1 rear right, 2 front right, 3 rear left, 4 front left
// USE_BRUSHED tells the Configurator that BRUSHED is available.
#define USE_BRUSHED
#define DEFAULT_MOTOR_PROTOCOL  MOTOR_PROTOCOL_BRUSHED
#define DEFAULT_MOTOR_PWM_RATE  32000
#define MOTOR1_PIN              PA41
#define MOTOR2_PIN              PA42
#define MOTOR3_PIN              PA10
#define MOTOR4_PIN              PA5

// TBS Crossfire receiver on the black Grove port
#define UART1_RX_PIN            PA2
#define UART1_TX_PIN            PA1
#define SERIALRX_UART           SERIAL_PORT_UART1
#define SERIALRX_PROVIDER       SERIALRX_CRSF

// Passive buzzer: it needs a PWM tone
#define USE_BEEPER
#define BEEPER_PIN              PA40
#define BEEPER_PWM_HZ           4000

// WS2812 status LED
#define USE_LED_STRIP
#define LED_STRIP_PIN           PA39
#define LED_STRIP_DEFAULT_BRIGHTNESS 20
#define LED_STRIP_DEFAULT_LED0  DEFINE_LED(0, 0, 0, 0, LED_FUNCTION_ARM_STATE, LED_FLAG_OVERLAY(LED_OVERLAY_WARNING))

#define DEFAULT_FEATURES        (FEATURE_LED_STRIP | FEATURE_TELEMETRY)

// Battery monitor: INA3221 on I2C, address 0x40. The battery is on channel 2
// with a 0.01 ohm shunt (R12 in the StampFly schematic V1.0).
#define ENABLE_INA3221          1
#define INA3221_I2C_INSTANCE    I2CDEV_1
#define INA3221_CHANNEL         2
#define INA3221_SHUNT_MILLIOHMS 10
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_INA3221
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_INA3221
