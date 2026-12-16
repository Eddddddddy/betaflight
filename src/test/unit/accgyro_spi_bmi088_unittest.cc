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

#include <cstdint>
#include <cstring>

extern "C" {
#include "platform.h"
#include "drivers/accgyro/accgyro_spi_bmi088.h"
#include "drivers/accgyro/accgyro_spi_icm456xx.h"
#include "drivers/accgyro/gyro_sync.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "pg/gyrodev.h"
}

#include "gtest/gtest.h"

namespace {

constexpr ioTag_t gyroCs = 0x25;
constexpr ioTag_t accCs = 0x24;
constexpr ioTag_t intPin = 0x2F;

struct FakeBus {
    busDevice_t bus;
    uint8_t gyro[128];
    uint8_t acc[128];
    bool accSpi;
    bool dma;
    bool inDmaIrq;
    unsigned accPolledInIrq;
    gyroDev_t *preempt;
    const extDevice_t *dmaDev;
    resourceOwner_e accOwner;
    uint8_t accIndex;
    unsigned gyroIdReads;
    int failedRead;
    bool csBusy;
    bool csReleased;
    bool accPreinit;
    int failedWrite;
    int ignoredWrite;
    int writes;
    unsigned aborts;
    unsigned timeUs;
    unsigned gyroReadyUs;
    unsigned accReadyUs;
    unsigned wakeUs;
    unsigned enableUs;
    unsigned configureUs;
};

FakeBus spi;

void completeDma()
{
    const extDevice_t *dev = spi.dmaDev;
    busSegment_t *segments = const_cast<busSegment_t *>(spi.bus.curSegment);
    ASSERT_NE(nullptr, dev);
    ASSERT_NE(nullptr, segments);
    spi.inDmaIrq = true;
    EXPECT_EQ(BUS_READY, segments[0].callback(dev->callbackArg));
    spi.dmaDev = nullptr;
    spi.bus.curSegment = nullptr;
    // The bus driver starts any linked transfer before leaving the DMA ISR.
    auto next = segments[1].u.link;
    segments[1].u.link = {};
    if (next.dev) {
        spiSequence(next.dev, const_cast<busSegment_t *>(next.segments));
    }
    spi.inDmaIrq = false;
}

class Bmi088Test : public ::testing::Test {
protected:
    gyroDeviceConfig_t config = {};
    gyroDev_t gyro = {};
    accDev_t acc = {};
    uint8_t tx[16] = {};
    uint8_t rx[16] = {};

    void SetUp() override
    {
        spi = {};
        spi.gyro[0] = 0x0F;
        spi.gyro[0x10] = 0x80;
        spi.failedRead = -1;
        spi.acc[0] = 0x1E;
        spi.failedWrite = -1;
        spi.ignoredWrite = -1;
        config.index = 1;
        config.busType = BUS_TYPE_SPI;
        config.spiBus = 2;
        config.csnTag = gyroCs;
        config.extiTag = intPin;
        gyro.mpuIntExtiTag = intPin;
        gyro.dev.txBuf = tx;
        gyro.dev.rxBuf = rx;
        acc.gyro = &gyro;
        acc.mpuDetectionResult.sensor = BMI_088_SPI;
    }

    void initGyro(gyroHardwareLpf_e lpf = GYRO_HARDWARE_LPF_NORMAL)
    {
        ASSERT_TRUE(mpuDetect(&gyro, &config));
        ASSERT_TRUE(bmi088SpiGyroDetect(&gyro, lpf));
        gyro.initFn(&gyro);
    }

    void startDma()
    {
        spi.dma = true;
        gyro.detectedEXTI = 1001;
        EXPECT_FALSE(gyro.readFn(&gyro));
        ASSERT_EQ(GYRO_EXTI_INT_DMA, gyro.gyroModeSPI);
        gyro.exti.fn(&gyro.exti);
        ASSERT_EQ(gyro.segments, spi.bus.curSegment);
    }
};

TEST_F(Bmi088Test, ProbesEachChipSelectAndDoesNotResetOtherDevices)
{
    mpuPreInit(&config);
    EXPECT_TRUE(spi.accPreinit);
    EXPECT_EQ(IO_TAG_NONE, bmi088AccCsTag(0));
    ASSERT_TRUE(mpuDetect(&gyro, &config));
    EXPECT_EQ(BMI_088_SPI, gyro.mpuDetectionResult.sensor);

    gyroDev_t other = {};
    config.csnTag = 0x26;
    EXPECT_FALSE(mpuDetect(&other, &config));
    EXPECT_EQ(0, spi.writes);
}

TEST_F(Bmi088Test, RunningIcm45686WinsBeforeBmi088Probe)
{
    config.index = 0;
    spi.gyro[0] = 0x0F; // ACCEL_DATA_X1_UI
    spi.gyro[0x10] = 0x0F; // PWR_MGMT0
    spi.gyro[0x72] = 0xE9;
    ASSERT_TRUE(mpuDetect(&gyro, &config));
    EXPECT_EQ(ICM_45686_SPI, gyro.mpuDetectionResult.sensor);
    EXPECT_EQ(0u, spi.gyroIdReads);
    EXPECT_FALSE(bmi088SpiGyroDetect(&gyro, GYRO_HARDWARE_LPF_NORMAL));
    EXPECT_EQ(0, spi.writes);
}

TEST_F(Bmi088Test, ChipIdAloneCannotTriggerGyroReset)
{
    gyro.dev.busType_u.spi.csnPin = IOGetByTag(gyroCs);
    for (int power = 0; power <= 0x0F; ++power) {
        spi.gyro[0x10] = power;
        EXPECT_EQ(MPU_NONE, bmi088Detect(&gyro.dev));
    }
    spi.gyro[0x10] = 0xFF;
    EXPECT_FALSE(mpuDetect(&gyro, &config));
    spi.gyro[0x10] = 0x81;
    spi.failedRead = 0x10;
    EXPECT_EQ(MPU_NONE, bmi088Detect(&gyro.dev));
    spi.failedRead = -1;
    EXPECT_EQ(BMI_088_SPI, bmi088Detect(&gyro.dev));
    EXPECT_EQ(0, spi.writes);
}

TEST_F(Bmi088Test, ConfiguresRatesAndPollsWithoutInterrupts)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    EXPECT_EQ(2000, gyroSetSampleRate(&gyro));
    EXPECT_EQ(800, gyro.accSampleRateHz);
    EXPECT_EQ(GYRO_RATE_2_kHz, gyro.gyroRateKHz);
    EXPECT_GT(gyro.gyroRateKHz, GYRO_RATE_1100_Hz);
    EXPECT_LT(gyro.gyroRateKHz, GYRO_RATE_3200_Hz);
    EXPECT_FLOAT_EQ(GYRO_SCALE_2000DPS, gyro.scale);
    EXPECT_EQ(0x81, spi.gyro[0x10]);
    EXPECT_EQ(0x80, spi.gyro[0x15]);
    EXPECT_EQ(1, spi.gyro[0x16]);
    EXPECT_EQ(1, spi.gyro[0x18]);
    ASSERT_TRUE(gyro.readFn(&gyro));
    EXPECT_EQ(GYRO_EXTI_NO_INT, gyro.gyroModeSPI);
    EXPECT_EQ(-32768, gyro.gyroADCRaw[X]);
    EXPECT_EQ(32767, gyro.gyroADCRaw[Y]);
    EXPECT_EQ(-2, gyro.gyroADCRaw[Z]);
}

TEST_F(Bmi088Test, WideFilterKeepsRateAndAllowsInterruptsWithoutDma)
{
    ASSERT_NO_FATAL_FAILURE(initGyro(GYRO_HARDWARE_LPF_OPTION_1));
    EXPECT_EQ(0x80, spi.gyro[0x10]);
    EXPECT_EQ(2000, gyroSetSampleRate(&gyro));
    gyro.detectedEXTI = 1001;
    ASSERT_TRUE(gyro.readFn(&gyro));
    EXPECT_EQ(GYRO_EXTI_INT, gyro.gyroModeSPI);
}

TEST_F(Bmi088Test, InterruptSetupFailureStillPermitsPolling)
{
    spi.failedWrite = 0x18;
    ASSERT_NO_FATAL_FAILURE(initGyro());
    EXPECT_EQ(nullptr, gyro.exti.fn);
    EXPECT_TRUE(gyro.readFn(&gyro));
    EXPECT_EQ(-2, gyro.gyroADCRaw[Z]);
}

TEST_F(Bmi088Test, RejectsWrongGyroRate)
{
    spi.ignoredWrite = 0x10;
    ASSERT_TRUE(mpuDetect(&gyro, &config));
    EXPECT_FALSE(bmi088SpiGyroDetect(&gyro, GYRO_HARDWARE_LPF_NORMAL));
    EXPECT_EQ(nullptr, gyro.readFn);
}

TEST_F(Bmi088Test, WakesThenEnablesAccelerometerBeforeSettingRange)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_EQ(OWNER_SPI_CS, spi.accOwner);
    EXPECT_EQ(config.spiBus, spi.accIndex);
    EXPECT_GT(spi.wakeUs, 0u);
    EXPECT_GE(spi.enableUs, spi.wakeUs + 450u);
    EXPECT_GE(spi.configureUs, spi.enableUs + 5000u);
    EXPECT_EQ(2u, spi.bus.deviceCount);
}

TEST_F(Bmi088Test, HighRangeUsesMatchingScale)
{
    acc.acc_high_fsr = true;
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    acc.initFn(&acc);
    EXPECT_EQ(3, spi.acc[0x41]);
    EXPECT_EQ(1365, acc.acc_1G);
}

TEST_F(Bmi088Test, DmaPublishesOnlyCompleteSamplesAndUsesSeparateAccelerometer)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    acc.initFn(&acc);
    EXPECT_EQ(2731, acc.acc_1G);
    EXPECT_EQ(0xAB, spi.acc[0x40]);
    EXPECT_EQ(2, spi.acc[0x41]);
    ASSERT_TRUE(gyro.readFn(&gyro));
    ASSERT_NO_FATAL_FAILURE(startDma());
    busSegment_t &segment = gyro.segments[0];
    ASSERT_EQ(7, segment.len);
    EXPECT_EQ(0x82, segment.u.buffers.txData[0]);
    EXPECT_TRUE(segment.negateCS);
    EXPECT_EQ(0, gyro.segments[1].len);
    EXPECT_FALSE(gyro.readFn(&gyro));
    EXPECT_FALSE(acc.readFn(&acc));

    const uint8_t frame[] = {0xFF, 0x34, 0x12, 0xFF, 0xFF, 0x00, 0x80};
    memcpy(segment.u.buffers.rxData, frame, sizeof(frame));
    completeDma();
    EXPECT_FALSE(acc.readFn(&acc));
    ASSERT_NE(nullptr, spi.dmaDev);
    EXPECT_FALSE(acc.readFn(&acc));
    completeDma();
    ASSERT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(1, acc.ADCRaw[X]);
    EXPECT_EQ(-1, acc.ADCRaw[Y]);
    EXPECT_EQ(2731, acc.ADCRaw[Z]);
    ASSERT_TRUE(gyro.readFn(&gyro));
    EXPECT_EQ(0x1234, gyro.gyroADCRaw[X]);
    EXPECT_EQ(-1, gyro.gyroADCRaw[Y]);
    EXPECT_EQ(-32768, gyro.gyroADCRaw[Z]);
    EXPECT_FALSE(gyro.readFn(&gyro));
}

TEST_F(Bmi088Test, SkipsOverwrittenFrameAndRecoversAfterStalledDma)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    ASSERT_NO_FATAL_FAILURE(startDma());
    completeDma();
    gyro.exti.fn(&gyro.exti);
    EXPECT_FALSE(gyro.readFn(&gyro));
    for (int i = 0; i < 4; i++) {
        gyro.exti.fn(&gyro.exti);
    }
    EXPECT_EQ(1u, spi.aborts);
    EXPECT_FALSE(gyro.readFn(&gyro));
    rx[1] = 42;
    rx[2] = 0;
    completeDma();
    ASSERT_TRUE(gyro.readFn(&gyro));
    EXPECT_EQ(42, gyro.gyroADCRaw[X]);
}

TEST_F(Bmi088Test, RejectsMissingOrBusyAccelerometerChipSelect)
{
    config.index = 0;
    EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
    config.index = 1;
    spi.csBusy = true;
    EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_EQ(0, spi.writes);
}

TEST_F(Bmi088Test, RejectsInvalidBusAndWrongAccelerometerScale)
{
    config.spiBus = 0;
    EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_EQ(0, spi.writes);
    config.spiBus = 2;
    spi.ignoredWrite = 0x41;
    EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_TRUE(spi.csReleased);
}

TEST_F(Bmi088Test, WrongAccelerometerIdDoesNotResetItOrBlockGyro)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    spi.acc[0] = 0xFF;
    const int writes = spi.writes;
    EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_EQ(writes, spi.writes);
    EXPECT_TRUE(spi.csReleased);
    EXPECT_TRUE(gyro.readFn(&gyro));
}

TEST_F(Bmi088Test, RejectsFailedPowerUpAndCanRetry)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    for (int reg : {0x7C, 0x7D, 0x40, 0x41}) {
        spi.ignoredWrite = reg;
        EXPECT_FALSE(bmi088SpiAccDetect(&acc, &config));
        EXPECT_EQ(1u, spi.bus.deviceCount);
        EXPECT_TRUE(gyro.readFn(&gyro));
        EXPECT_EQ(nullptr, acc.readFn);
        EXPECT_TRUE(spi.csReleased);
    }
    spi.ignoredWrite = -1;
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    EXPECT_EQ(2u, spi.bus.deviceCount);
    acc.initFn(&acc);
    EXPECT_TRUE(acc.readFn(&acc));
}

TEST_F(Bmi088Test, PollsAccelerometerWithoutBusDma)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    acc.initFn(&acc);
    acc.ADCRaw[Z] = 123;
    spi.bus.curSegment = gyro.segments;
    EXPECT_FALSE(acc.readFn(&acc));
    EXPECT_EQ(nullptr, gyro.segments[1].u.link.dev);
    EXPECT_EQ(123, acc.ADCRaw[Z]);
    spi.bus.curSegment = nullptr;
    ASSERT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(2731, acc.ADCRaw[Z]);
    EXPECT_EQ(nullptr, spi.dmaDev);
}

TEST_F(Bmi088Test, GyroPreemptionQueuesOnlyDmaAndPublishesEachFrameOnce)
{
    ASSERT_NO_FATAL_FAILURE(initGyro());
    ASSERT_TRUE(bmi088SpiAccDetect(&acc, &config));
    acc.initFn(&acc);
    ASSERT_NO_FATAL_FAILURE(startDma());
    completeDma();

    acc.ADCRaw[Z] = 123;
    spi.preempt = &gyro;
    EXPECT_FALSE(acc.readFn(&acc));
    EXPECT_EQ(123, acc.ADCRaw[Z]);
    ASSERT_EQ(&gyro.dev, spi.dmaDev);
    ASSERT_NE(nullptr, gyro.segments[1].u.link.dev);
    completeDma();
    EXPECT_EQ(0u, spi.accPolledInIrq);
    ASSERT_NE(nullptr, spi.dmaDev);
    EXPECT_EQ(IOGetByTag(accCs), spi.dmaDev->busType_u.spi.csnPin);
    EXPECT_FALSE(acc.readFn(&acc));
    EXPECT_EQ(123, acc.ADCRaw[Z]);

    // Gyro can claim the bus next without preventing consumption of a completed frame.
    gyro.exti.fn(&gyro.exti);
    completeDma();
    EXPECT_EQ(&gyro.dev, spi.dmaDev);
    EXPECT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(2731, acc.ADCRaw[Z]);
    EXPECT_FALSE(acc.readFn(&acc));
    completeDma();
    EXPECT_FALSE(acc.readFn(&acc));
    completeDma();
    EXPECT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(0u, spi.accPolledInIrq);
}

} // namespace

extern "C" {

IO_t IOGetByTag(ioTag_t tag) { return reinterpret_cast<IO_t>(static_cast<uintptr_t>(tag)); }
bool IOIsFreeOrPreinit(IO_t) { return !spi.csBusy; }
void IOHi(IO_t) {}
void IOInit(IO_t io, resourceOwner_e owner, uint8_t index)
{
    if (io == IOGetByTag(accCs)) {
        spi.csBusy = true;
        spi.csReleased = false;
        spi.accOwner = owner;
        spi.accIndex = index;
    }
}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void ioPreinitByTag(ioTag_t tag, uint8_t, ioPreinitPinState_e state)
{
    if (tag == accCs && state == PREINIT_PIN_STATE_HIGH) {
        spi.accPreinit = true;
    }
}

void ioPreinitByIO(IO_t io, uint8_t, ioPreinitPinState_e state)
{
    if (io == IOGetByTag(accCs) && state == PREINIT_PIN_STATE_HIGH) {
        spi.csBusy = false;
        spi.csReleased = true;
    }
}

void EXTIHandlerInit(extiCallbackRec_t *cb, extiHandlerCallback *fn) { cb->fn = fn; }
void EXTIConfig(IO_t, extiCallbackRec_t *, int, ioConfig_t, extiTrigger_t) {}
void EXTIEnable(IO_t) {}
uint32_t getCycleCounter(void) { return 0; }
uint32_t millis(void) { return 1000; }
void delay(uint32_t ms) { spi.timeUs += ms * 1000; }
void delayMicroseconds(timeUs_t us) { spi.timeUs += us; }
uint16_t spiCalculateDivider(uint32_t hz) { return 10000000 / hz; }
void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
void busDeviceRegister(const extDevice_t *) {}
bool busReadRegisterBuffer(const extDevice_t *, uint8_t, uint8_t *, uint8_t) { return false; }
bool busWriteRegister(const extDevice_t *, uint8_t, uint8_t) { return false; }
void spiDmaEnable(const extDevice_t *dev, bool enable) { const_cast<extDevice_t *>(dev)->useDMA = enable; }
bool spiUseDMA(const extDevice_t *dev) { return spi.dma && dev->useDMA; }
void spiWait(const extDevice_t *) { ADD_FAILURE() << "Unexpected SPI wait"; }
bool spiIsBusy(const extDevice_t *)
{
    const bool busy = spi.bus.curSegment;
    if (!busy && spi.preempt) {
        gyroDev_t *gyro = spi.preempt;
        spi.preempt = nullptr;
        gyro->exti.fn(&gyro->exti);
    }
    return busy;
}

uint8_t icm456xxSpiDetect(const extDevice_t *)
{
    return spi.gyro[0x72] == 0xE9 ? ICM_45686_SPI : MPU_NONE;
}
void spiAbortTransfer(const extDevice_t *) { spi.aborts++; spi.bus.curSegment = nullptr; }

bool spiSetBusInstance(extDevice_t *dev, uint32_t bus)
{
    if (bus != 2) {
        return false;
    }
    dev->bus = &spi.bus;
    dev->useDMA = true;
    spi.bus.deviceCount++;
    return true;
}

bool spiReadRegMskBufRB(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == spi.failedRead) {
        return false;
    }
    const IO_t cs = dev->busType_u.spi.csnPin;
    if (cs == IOGetByTag(accCs)) {
        EXPECT_GE(spi.timeUs, spi.accReadyUs);
        data[0] = 0xA5;
        if (spi.accSpi) {
            memcpy(data + 1, spi.acc + reg, length - 1);
        } else {
            memset(data + 1, 0, length - 1);
            spi.accSpi = true;
        }
    } else if (cs == IOGetByTag(gyroCs)) {
        if (reg == 0) {
            spi.gyroIdReads++;
        }
        EXPECT_GE(spi.timeUs, spi.gyroReadyUs);
        memcpy(data, spi.gyro + reg, length);
    } else {
        memset(data, 0xFF, length);
    }
    return true;
}

bool spiWriteRegRB(const extDevice_t *dev, uint8_t reg, uint8_t value)
{
    spi.writes++;
    if (reg == spi.failedWrite) {
        return false;
    }
    if (reg == spi.ignoredWrite) {
        return true;
    }
    if (dev->busType_u.spi.csnPin == IOGetByTag(accCs)) {
        if (reg == 0x7E && value == 0xB6) {
            spi.accSpi = false;
            spi.accReadyUs = spi.timeUs + 1000;
            spi.acc[0x40] = 0xA8;
            spi.acc[0x41] = 1;
            spi.acc[0x7C] = 3;
            spi.acc[0x7D] = 0;
        }
        if (reg == 0x7C && value == 0) {
            spi.wakeUs = spi.timeUs;
        } else if (reg == 0x7D && value == 4) {
            spi.enableUs = spi.timeUs;
            spi.accReadyUs = spi.timeUs + 5000;
        } else if (reg == 0x40 || reg == 0x41) {
            EXPECT_GE(spi.timeUs, spi.accReadyUs);
            if (!spi.configureUs) {
                spi.configureUs = spi.timeUs;
            }
        }
        spi.acc[reg] = value;
    } else {
        EXPECT_EQ(IOGetByTag(gyroCs), dev->busType_u.spi.csnPin);
        if (reg == 0x14 && value == 0xB6) {
            spi.gyroReadyUs = spi.timeUs + 30000;
        }
        spi.gyro[reg] = reg == 0x10 ? value | 0x80 : value;
    }
    return true;
}

void spiSequence(const extDevice_t *dev, busSegment_t *segments)
{
    if (spi.bus.curSegment) {
        busSegment_t *tail = const_cast<busSegment_t *>(spi.bus.curSegment) + 1;
        ASSERT_EQ(nullptr, tail->u.link.dev);
        tail->u.link.dev = dev;
        tail->u.link.segments = segments;
        return;
    }
    const bool dma = spiUseDMA(dev) && (segments[0].len >= 8 || !segments[1].negateCS);
    const uint8_t *tx = segments[0].u.buffers.txData;
    uint8_t *rx = segments[0].u.buffers.rxData;
    const int length = segments[0].len;
    if (dev->busType_u.spi.csnPin == IOGetByTag(accCs)) {
        if (!dma && spi.inDmaIrq) {
            spi.accPolledInIrq++;
        }
        const uint8_t frame[] = {0, 0xA5, 1, 0, 0xFF, 0xFF, 0xAB, 0x0A};
        EXPECT_EQ(0x92, tx[0]);
        ASSERT_EQ(8, length);
        memcpy(rx, frame, sizeof(frame));
    } else {
        const uint8_t frame[] = {0, 0, 0x80, 0xFF, 0x7F, 0xFE, 0xFF};
        EXPECT_EQ(IOGetByTag(gyroCs), dev->busType_u.spi.csnPin);
        EXPECT_EQ(0x82, tx[0]);
        ASSERT_EQ(7, length);
        memcpy(rx, frame, sizeof(frame));
    }
    if (dma) {
        spi.dmaDev = dev;
        spi.bus.curSegment = segments;
    } else {
        segments[0].callback(dev->callbackArg);
    }
}

} // extern "C"
