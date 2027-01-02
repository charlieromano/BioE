#include "board.h"
#include "fsl_debug_console.h"
#include "fsl_lpi2c.h"
#include "app.h"
#include "pin_mux.h"

#define MPU_I2C        LPI2C2     /* FlexComm2: P4_0 = SDA, P4_1 = SCL */
#define MPU_ADDR       0x68U      /* AD0 = LOW */
#define PWR_MGMT_1     0x6BU
#define ACCEL_XOUT_H   0x3BU

/* Combine two bytes, high byte first */
#define WORD(i)        ((int16_t)((raw[i] << 8) | raw[(i) + 1]))

/* Read or write MPU6050 registers */
static status_t MPU_Transfer(lpi2c_direction_t dir, uint8_t reg, uint8_t *data, size_t len)
{
    lpi2c_master_transfer_t xfer = {0};

    xfer.slaveAddress   = MPU_ADDR;
    xfer.direction      = dir;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1U;
    xfer.data           = data;
    xfer.dataSize       = len;

    return LPI2C_MasterTransferBlocking(MPU_I2C, &xfer);
}

/* Same sequence as the tutorial: start, register, value, stop */
static void MPU_Wake(void)
{
    uint8_t cfg[2] = {0x1CU, 0x18U};    /* ACCEL_CONFIG: +/-16 g */
    uint8_t check = 0xFFU;

    LPI2C_MasterStart(MPU_I2C, MPU_ADDR, kLPI2C_Write);
    LPI2C_MasterSend(MPU_I2C, cfg, sizeof(cfg));
    LPI2C_MasterStop(MPU_I2C);
    SDK_DelayAtLeastUs(100000U, SystemCoreClock);
    MPU_Transfer(kLPI2C_Read, 0x1CU, &check, 1U);
    PRINTF("ACCEL_CONFIG=0x%x\r\n", check);

    uint8_t cmd[2] = {PWR_MGMT_1, 0x00U};
    uint8_t pwr = 0xFFU;

    status_t start = LPI2C_MasterStart(MPU_I2C, MPU_ADDR, kLPI2C_Write);
    status_t send  = LPI2C_MasterSend(MPU_I2C, cmd, sizeof(cmd));
    status_t stop  = LPI2C_MasterStop(MPU_I2C);

    SDK_DelayAtLeastUs(100000U, SystemCoreClock);
    status_t read  = MPU_Transfer(kLPI2C_Read, PWR_MGMT_1, &pwr, 1U);

    PRINTF("Wake: start=%d send=%d stop=%d read=%d PWR1=0x%x\r\n",
           (int)start, (int)send, (int)stop, (int)read, pwr);
}

/* Print a value given in thousandths, e.g. -831 -> -0.831 */
static void PrintMilli(int32_t v)
{
    uint32_t m = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;

    PRINTF("%s%d.%d%d%d", (v < 0) ? "-" : "", (int)(m / 1000U),
           (int)(m / 100U % 10U), (int)(m / 10U % 10U), (int)(m % 10U));
}

int main(void)
{
    lpi2c_master_config_t config;
    uint8_t who, pwr1, pwr2;
    uint8_t raw[14];
    status_t status;

    BOARD_InitHardware();
    LPI2C2_InitPins();

    CLOCK_SetClkDiv(kCLOCK_DivFlexcom2Clk, 1U);
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM2);

    LPI2C_MasterGetDefaultConfig(&config);
    config.baudRate_Hz = 100000U;
    LPI2C_MasterInit(MPU_I2C, &config, CLOCK_GetLPFlexCommClkFreq(2U));

    SDK_DelayAtLeastUs(100000U, SystemCoreClock);   /* sensor power-up */

    MPU_Wake();

    while (1)
    {
        who = pwr1 = pwr2 = 0xFFU;

        status = MPU_Transfer(kLPI2C_Read, 0x75U, &who, 1U);          /* WHO_AM_I */
        if (status == kStatus_Success)
        {
            status = MPU_Transfer(kLPI2C_Read, PWR_MGMT_1, &pwr1, 1U);
        }
        if (status == kStatus_Success)
        {
            status = MPU_Transfer(kLPI2C_Read, 0x6CU, &pwr2, 1U);     /* PWR_MGMT_2 */
        }
        if (status == kStatus_Success)
        {
            status = MPU_Transfer(kLPI2C_Read, ACCEL_XOUT_H, raw, sizeof(raw));
        }

        if (status == kStatus_Success)
        {
            for (int i = 0; i < 14; i += 2)
            {
                if (i == 6) continue;               /* skip temperature */

                int32_t scale = (i < 6) ? 2048     /* accel, +/-2 g */
                                        : 131;      /* gyro, +/-250 deg/s */
                PrintMilli((int32_t)WORD(i) * 1000 / scale);
                PRINTF((i < 12) ? "," : "\r\n");
            }

            if ((pwr1 & 0x40U) != 0U)   /* asleep: try again */
            {
                MPU_Wake();
            }
        }
        else
        {
            PRINTF("I2C error, status %d\r\n", (int)status);
        }

        SDK_DelayAtLeastUs(20000U, SystemCoreClock);
    }
}