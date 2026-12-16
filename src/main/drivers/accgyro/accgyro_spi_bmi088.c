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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_ACCGYRO_BMI088

#include "build/atomic.h"

#include "drivers/accgyro/accgyro_spi_bmi088.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/time.h"

#include "pg/gyrodev.h"

// Bosch BMI088 data sheet BST-BMI088-DS000-19, sections 3, 4.1, 5.3, 5.5 and 6.1.
#define BMI088_MAX_SPI_CLK_HZ 10000000
#define BMI088_EXTI_DETECT_THRESHOLD 1000
#define BMI088_GYRO_FRAME_SIZE (1 + XYZ_AXIS_COUNT * sizeof(int16_t))
#define BMI088_ACC_FRAME_SIZE (2 + XYZ_AXIS_COUNT * sizeof(int16_t))
#define BMI088_READ_BIT 0x80
#define BMI088_SOFT_RESET 0xB6
#define BMI088_GYRO_RESET_US 30000
#define BMI088_WRITE_DELAY_US 1000
#define BMI088_ACC_POWER_UP_US 5000
#define BMI088_GYRO_ID 0x0F
#define BMI088_ACC_ID 0x1E
#define BMI088_GYRO_RANGE_2000DPS 0x00
#define BMI088_GYRO_BW_230HZ 0x01
#define BMI088_GYRO_BW_532HZ 0x00
#define BMI088_ACC_ENABLE 0x04
#define BMI088_ACC_ACTIVE 0x00
#define BMI088_ACC_CONF_800HZ 0xAB
#define BMI088_ACC_RANGE_12G 0x02
#define BMI088_ACC_RANGE_24G 0x03

enum {
    BMI088_CHIP_ID = 0x00,
    BMI088_GYRO_X_LSB = 0x02,
    BMI088_GYRO_RANGE = 0x0F,
    BMI088_GYRO_BANDWIDTH = 0x10,
    BMI088_GYRO_SOFTRESET = 0x14,
    BMI088_GYRO_INT_CTRL = 0x15,
    BMI088_GYRO_INT_IO_CONF = 0x16,
    BMI088_GYRO_INT_MAP = 0x18,
    BMI088_ACC_X_LSB = 0x12,
    BMI088_ACC_CONF = 0x40,
    BMI088_ACC_RANGE = 0x41,
    BMI088_ACC_PWR_CONF = 0x7C,
    BMI088_ACC_PWR_CTRL = 0x7D,
    BMI088_ACC_SOFTRESET = 0x7E,
};

// Each gyro has its own SPI device. Betaflight uses the accelerometer of the first enabled gyro.
static extDevice_t accDevice;
static busSegment_t accSegments[2];

ioTag_t bmi088AccCsTag(int index)
{
    switch (index) {
#ifdef GYRO_1_ACC_CS_PIN
    case 0:
        return IO_TAG(GYRO_1_ACC_CS_PIN);
#endif
#ifdef GYRO_2_ACC_CS_PIN
    case 1:
        return IO_TAG(GYRO_2_ACC_CS_PIN);
#endif
#ifdef GYRO_3_ACC_CS_PIN
    case 2:
        return IO_TAG(GYRO_3_ACC_CS_PIN);
#endif
#ifdef GYRO_4_ACC_CS_PIN
    case 3:
        return IO_TAG(GYRO_4_ACC_CS_PIN);
#endif
    default:
        return IO_TAG_NONE;
    }
}

static bool bmi088Write(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    if (!spiWriteRegRB(dev, reg, value)) {
        return false;
    }
    delayMicroseconds(BMI088_WRITE_DELAY_US);
    return true;
}

static void bmi088Decode(const uint8_t *data, int16_t sample[XYZ_AXIS_COUNT])
{
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sample[axis] = (int16_t)(data[2 * axis] | (data[2 * axis + 1] << 8));
    }
}

uint8_t bmi088Detect(const extDevice_t *dev)
{
    uint8_t id;
    if (!spiReadRegMskBufRB(dev, BMI088_CHIP_ID, &id, 1) || id != BMI088_GYRO_ID) {
        return MPU_NONE;
    }
    // Register 0x00 can also be live accelerometer data on an ICM-45686.
    // Check the fixed upper bits of GYRO_BANDWIDTH before issuing any reset.
    uint8_t bandwidth;
    if (!spiReadRegMskBufRB(dev, BMI088_GYRO_BANDWIDTH, &bandwidth, 1) || (bandwidth & 0xF0) != 0x80) {
        return MPU_NONE;
    }
    return BMI_088_SPI;
}

static busStatus_e bmi088ReadComplete(uintptr_t arg)
{
    *(volatile bool *)arg = true;
    return BUS_READY;
}

static bool bmi088Poll(const extDevice_t *dev, busSegment_t *segments)
{
    if (spiIsBusy(dev)) {
        return false;
    }

    // Only publish a polled sample if the transfer completed in this call.
    volatile bool *ready = (volatile bool *)dev->callbackArg;
    *ready = false;
    spiSequence(dev, segments);
    return *ready;
}

static void bmi088GyroInit(gyroDev_t *gyro)
{
    extDevice_t *dev = &gyro->dev;
    spiSetClkDivisor(dev, spiCalculateDivider(BMI088_MAX_SPI_CLK_HZ));

    // INT3 is active high and push-pull. The gyro can still poll if interrupt setup fails.
    if (gyro->mpuIntExtiTag
        && (!bmi088Write(dev, BMI088_GYRO_INT_IO_CONF, 0x01)
            || !bmi088Write(dev, BMI088_GYRO_INT_MAP, 0x01)
            || !bmi088Write(dev, BMI088_GYRO_INT_CTRL, 0x80))) {
        gyro->mpuIntExtiTag = IO_TAG_NONE;
    }
    mpuGyroInit(gyro);

    // Only the gyro address and six data bytes go on this chip select.
    dev->txBuf[0] = BMI088_GYRO_X_LSB | BMI088_READ_BIT;
    memset(&dev->txBuf[1], 0, sizeof(gyro->gyroADCRaw));
    dev->callbackArg = (uintptr_t)&gyro->dataReady;
    gyro->segments[0] = (busSegment_t) {
        .u.buffers = {dev->txBuf, dev->rxBuf},
        .len = BMI088_GYRO_FRAME_SIZE,
        .negateCS = true,
        .callback = bmi088ReadComplete,
    };
    gyro->segments[1].negateCS = true;
    gyro->gyroModeSPI = GYRO_EXTI_NO_INT;
}

static bool bmi088GyroRead(gyroDev_t *gyro)
{
    extDevice_t *dev = &gyro->dev;

    // Poll until enough data-ready pulses arrive, including on boards with a short boot time.
    if (gyro->gyroModeSPI == GYRO_EXTI_NO_INT
        && gyro->detectedEXTI > BMI088_EXTI_DETECT_THRESHOLD && !spiIsBusy(dev)) {
        gyro->gyroModeSPI = GYRO_EXTI_INT;
#ifdef USE_DMA
        if (spiUseDMA(dev)) {
            // The EXTI handler must see the new callback and its argument together.
            ATOMIC_BLOCK(NVIC_PRIO_MAX) {
                dev->callbackArg = (uintptr_t)gyro;
                gyro->segments[0].callback = mpuIntCallback;
                gyro->segments[1].negateCS = false; // Force DMA for the seven-byte transfer.
                gyro->gyroDmaMaxDuration = 5;
                gyro->dataReady = false;
                gyro->gyroModeSPI = GYRO_EXTI_INT_DMA;
            }
        }
#endif
    }

#ifdef USE_DMA
    if (gyro->gyroModeSPI == GYRO_EXTI_INT_DMA) {
        // DMA writes the next sample to the same buffer. Exclude a new EXTI during the copy.
        bool ready = false;
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            if (gyro->dataReady && dev->bus->curSegment != gyro->segments) {
                bmi088Decode(&dev->rxBuf[1], gyro->gyroADCRaw);
                gyro->dataReady = false;
                ready = true;
            }
        }
        return ready;
    }
#endif

    if (!bmi088Poll(dev, gyro->segments)) {
        return false;
    }
    bmi088Decode(&dev->rxBuf[1], gyro->gyroADCRaw);
    return true;
}

bool bmi088SpiGyroDetect(gyroDev_t *gyro, gyroHardwareLpf_e lpf)
{
    if (gyro->mpuDetectionResult.sensor != BMI_088_SPI) {
        return false;
    }

    const extDevice_t *dev = &gyro->dev;

    if (!spiWriteRegRB(dev, BMI088_GYRO_SOFTRESET, BMI088_SOFT_RESET)) {
        return false;
    }
    delayMicroseconds(BMI088_GYRO_RESET_US);

    // Both filters keep the output rate at 2 kHz. Bit 7 of GYRO_BANDWIDTH is read-only.
    const uint8_t bandwidth = (lpf == GYRO_HARDWARE_LPF_OPTION_1) ? BMI088_GYRO_BW_532HZ : BMI088_GYRO_BW_230HZ;
    uint8_t settings[2];
    if (bmi088Detect(dev) != BMI_088_SPI
        || !bmi088Write(dev, BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000DPS)
        || !bmi088Write(dev, BMI088_GYRO_BANDWIDTH, bandwidth)
        || !spiReadRegMskBufRB(dev, BMI088_GYRO_RANGE, settings, sizeof(settings))
        || settings[0] != BMI088_GYRO_RANGE_2000DPS || (settings[1] & 0x7F) != bandwidth) {
        return false;
    }

    gyro->scale = GYRO_SCALE_2000DPS;
    gyro->initFn = bmi088GyroInit;
    gyro->readFn = bmi088GyroRead;
    return true;
}

static bool bmi088AccCheckId(void)
{
    // The rising edge of the first CS pulse selects SPI. Discard that read.
    uint8_t data[2];
    return spiReadRegMskBufRB(&accDevice, BMI088_CHIP_ID, data, sizeof(data))
        && spiReadRegMskBufRB(&accDevice, BMI088_CHIP_ID, data, sizeof(data))
        && data[1] == BMI088_ACC_ID;
}

static bool bmi088AccConfigure(uint8_t range)
{
    if (!bmi088AccCheckId()
        || !bmi088Write(&accDevice, BMI088_ACC_SOFTRESET, BMI088_SOFT_RESET)
        || !bmi088AccCheckId()
        || !bmi088Write(&accDevice, BMI088_ACC_PWR_CONF, BMI088_ACC_ACTIVE)
        || !spiWriteRegRB(&accDevice, BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE)) {
        return false;
    }
    delayMicroseconds(BMI088_ACC_POWER_UP_US);

    if (!bmi088Write(&accDevice, BMI088_ACC_CONF, BMI088_ACC_CONF_800HZ)
        || !bmi088Write(&accDevice, BMI088_ACC_RANGE, range)) {
        return false;
    }

    // All accelerometer reads include one dummy byte before the first register.
    uint8_t data[3];
    return spiReadRegMskBufRB(&accDevice, BMI088_ACC_PWR_CONF, data, sizeof(data))
        && data[1] == BMI088_ACC_ACTIVE && data[2] == BMI088_ACC_ENABLE
        && spiReadRegMskBufRB(&accDevice, BMI088_ACC_CONF, data, sizeof(data))
        && data[1] == BMI088_ACC_CONF_800HZ && data[2] == range;
}

static void bmi088AccInit(accDev_t *acc)
{
    static DMA_DATA uint8_t bmi088AccTx[BMI088_ACC_FRAME_SIZE] = { BMI088_ACC_X_LSB | BMI088_READ_BIT };
    static DMA_DATA uint8_t bmi088AccRx[BMI088_ACC_FRAME_SIZE];

    acc->dataReady = false;
    accDevice.callbackArg = (uintptr_t)&acc->dataReady;
    accSegments[0] = (busSegment_t) {
        .u.buffers = {bmi088AccTx, bmi088AccRx},
        .len = BMI088_ACC_FRAME_SIZE,
        .negateCS = true,
        .callback = bmi088ReadComplete,
    };
    accSegments[1] = (busSegment_t){0}; // Request DMA even on buses with a higher length threshold.
    acc->acc_1G = acc->acc_high_fsr ? 1365 : 2731; // 32768 counts / full scale in g
}

static bool bmi088AccRead(accDev_t *acc)
{
    const uint8_t *data = &accSegments[0].u.buffers.rxData[2];
#ifdef USE_DMA
    if (spiUseDMA(&accDevice)) {
        // Only this task starts accelerometer reads. Consume the last frame before
        // we reuse the buffer. The gyro can already own the bus again.
        const bool idle = !spiIsBusy(&accDevice);
        volatile bool *ready = &acc->dataReady;
        const bool complete = *ready;
        if (complete) {
            bmi088Decode(data, acc->ADCRaw);
            *ready = false;
        }
        if (idle) {
            spiSequence(&accDevice, accSegments);
        }
        return complete;
    }
#endif

    if (!bmi088Poll(&accDevice, accSegments)) {
        return false;
    }
    bmi088Decode(data, acc->ADCRaw);
    return true;
}

bool bmi088SpiAccDetect(accDev_t *acc, const gyroDeviceConfig_t *config)
{
    if (acc->mpuDetectionResult.sensor != BMI_088_SPI) {
        return false;
    }

    const IO_t cs = IOGetByTag(bmi088AccCsTag(config->index));
    if (!cs || !IOIsFreeOrPreinit(cs)) {
        return false;
    }

    if (!spiSetBusInstance(&accDevice, config->spiBus)) {
        accDevice = (extDevice_t){0};
        return false;
    }

    accDevice.busType_u.spi.csnPin = cs;
    IOInit(cs, OWNER_SPI_CS, config->spiBus);
    IOConfigGPIO(cs, SPI_IO_CS_CFG);
    IOHi(cs);
    spiSetClkDivisor(&accDevice, spiCalculateDivider(BMI088_MAX_SPI_CLK_HZ));

    const uint8_t range = acc->acc_high_fsr ? BMI088_ACC_RANGE_24G : BMI088_ACC_RANGE_12G;
    if (!bmi088AccConfigure(range)) {
        ioPreinitByIO(cs, IOCFG_IPU, PREINIT_PIN_STATE_HIGH);
        // spiSetBusInstance already counted this CS on the gyro's bus.
        accDevice.bus->deviceCount--;
        accDevice = (extDevice_t){0};
        return false;
    }

    busDeviceRegister(&accDevice);
    acc->initFn = bmi088AccInit;
    acc->readFn = bmi088AccRead;
    return true;
}

#endif // ENABLE_ACCGYRO_BMI088
