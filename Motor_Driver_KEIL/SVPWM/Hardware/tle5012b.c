#include "tle5012b.h"
#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_spi.h"
#include "stm32f10x_rcc.h"
#include "Delay.h"
#include "cycle_counter.h"
/* 仅限制等待次数，防止SPI异常时永久卡住，不是精确的微秒超时。 */
#define SPI_WAIT_LIMIT 10000u

static TLE_Result last_result[2];
static uint16_t last_safety[2]; /* 初始化写配置时辨别暂时的配置CRC状态；运行期检查不变。 */

TLE_Result TLE5012B_GetLastResult(uint8_t id)
{
    return id < 2u ? last_result[id] : TLE_ARGUMENT_ERROR;
}

/* 两颗编码器共用SPI2；PA4/PB12分别片选，未选中时保持高。 */
void TLE5012B_BusInit(void)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef spi;
    SystemCoreClockUpdate();
    CycleCounter_Enable(); /* 对齐阶段也需要2us间隔，不清零公共CYCCNT。 */
    last_result[0] = last_result[1] = TLE_OK;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                          RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    GPIO_SetBits(GPIOB, GPIO_Pin_12);
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = GPIO_Pin_4;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_12;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_14;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_15;
    gpio.GPIO_Mode = TLE5012B_RELEASE_MOSI ? GPIO_Mode_IN_FLOATING : GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);

    SPI_I2S_DeInit(SPI2);
    SPI_StructInit(&spi);
    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_16b;
    spi.SPI_CPOL = SPI_CPOL_Low;
    spi.SPI_CPHA = SPI_CPHA_2Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8; /* PCLK1=36MHz时为4.5MHz */
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI2, &spi);
    SPI_NSSInternalSoftwareConfig(SPI2, SPI_NSSInternalSoft_Set);
    SPI_Cmd(SPI2, ENABLE);
    Delay_ms(10u);
}

/* 中断内不能重配主循环Delay使用的SysTick；用DWT等待2us。 */
static void SSC_Gap(void)
{
    uint32_t began = CycleCounter_Now();
    uint32_t cycles = (SystemCoreClock + 499999u) / 500000u;
    while ((uint32_t)(CycleCounter_Now() - began) < cycles) {}
}

static void CS(uint8_t id, int high)
{
    GPIO_TypeDef *port = id == 0u ? GPIOA : GPIOB;
    uint16_t pin = id == 0u ? GPIO_Pin_4 : GPIO_Pin_12;
    if (high) GPIO_SetBits(port, pin);
    else GPIO_ResetBits(port, pin);
}

/* 双向DATA模式：发命令时驱动PB15，接收时释放PB15，让编码器驱动DATA。 */
static void DATA_Output(int enable)
{
#if TLE5012B_RELEASE_MOSI
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_15;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = enable ? GPIO_Mode_AF_PP : GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);
#else
    (void)enable;
#endif
}

/* 一个16位字的收发：直接使用SPI2标准库函数。 */
static TLE_Result SPI2_Word(uint16_t tx, uint16_t *rx)
{
    uint32_t wait = SPI_WAIT_LIMIT;
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET)
        if (--wait == 0u) return TLE_SPI_TIMEOUT;

    SPI_I2S_SendData(SPI2, tx);

    wait = SPI_WAIT_LIMIT;
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_RXNE) == RESET)
        if (--wait == 0u) return TLE_SPI_TIMEOUT;
    *rx = SPI_I2S_ReceiveData(SPI2);

    wait = SPI_WAIT_LIMIT;
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_BSY) == SET)
        if (--wait == 0u) return TLE_SPI_TIMEOUT;
    return TLE_OK;
}

/* 16位命令+16位数据的CRC；SPI传输仍然是16位，CRC按协议逐字节算。 */
static uint8_t CRC8(uint16_t command, uint16_t data)
{
    uint32_t message = ((uint32_t)command << 16) | data;
    uint8_t crc = 0xFFu;
    uint8_t byte, bit;
    for (byte = 0; byte < 4u; ++byte) {
        crc ^= (uint8_t)(message >> 24);
        message <<= 8;
        for (bit = 0; bit < 8u; ++bit) {
            if (crc & 0x80u) crc = (uint8_t)((crc << 1) ^ 0x1Du);
            else crc = (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)~crc;
}

/* 完成一个寄存器的SSC读/写，收到安全字后结束本次片选。 */
static TLE_Result Transfer(uint8_t id, uint16_t command, uint16_t *value)
{
    uint16_t data = *value, safety, discard;
    uint8_t response;
    TLE_Result result;
    int reading = (command & 0x8000u) != 0u;

    CS(id, 1);
    SSC_Gap();
    DATA_Output(1);
    CS(id, 0);
    SSC_Gap();

    result = SPI2_Word(command, &discard);
    if (result != TLE_OK) goto finish;
    if (!reading) {
        result = SPI2_Word(data, &discard);   /* 写：先把数据发给编码器 */
        if (result != TLE_OK) goto finish;
    }

    DATA_Output(0);
    SSC_Gap();
    if (reading) {
        result = SPI2_Word(0xFFFFu, &data);  /* 读：发送占位字以产生16个时钟 */
        if (result != TLE_OK) goto finish;
    }
    result = SPI2_Word(0xFFFFu, &safety);     /* 读、写都要接收安全字 */
    if (result != TLE_OK) goto finish;

    last_safety[id] = safety;
    if (CRC8(command, data) != (uint8_t)safety) {
        result = TLE_CRC_ERROR;
        goto finish;
    }
    response = (uint8_t)((safety >> 8) & 0x0Fu);
    if (response != 0xEu && response != 0xDu && response != 0xBu && response != 0x7u) {
        result = TLE_RESPONSE_ERROR;
        goto finish;
    }
    /* 读STAT用于取得并清除历史状态，此次允许历史状态非正常。
     * 正常读角度和写寄存器，要求安全字的4个状态位全部为1。 */
    if (command != 0x8001u && (safety & 0xF000u) != 0xF000u) {
        result = TLE_STATUS_ERROR;
        goto finish;
    }
    if (reading) *value = data;

finish:
    SSC_Gap();
    CS(id, 1);
    DATA_Output(0);
    SSC_Gap();
    last_result[id] = result;
    return result;
}

TLE_Result TLE5012B_ReadReg(uint8_t id, uint8_t reg, uint16_t *value)
{
    uint16_t command, data = 0u;
    TLE_Result result;
    if (id > 1u || reg > 0x11u || value == 0) return TLE_ARGUMENT_ERROR;
    /* RW=1，ND=1；05h..11h使用配置访问LOCK=1010b。 */
    command = (uint16_t)(0x8001u | ((uint16_t)reg << 4));
    if (reg >= 0x05u) command |= 0x5000u;
    result = Transfer(id, command, &data);
    if (result == TLE_OK) *value = data;
    return result;
}

TLE_Result TLE5012B_WriteReg(uint8_t id, uint8_t reg, uint16_t value)
{
    uint16_t command;
    /* 原始寄存器写：只接受ACSTAT和05h..0Fh，拒绝已知只读寄存器。
     * 各寄存器保留位/可写位及配置区CRC仍须按手册处理，见README。 */
    if (id > 1u || (reg != TLE_REG_ACSTAT && (reg < 0x05u || reg > 0x0Fu)))
        return TLE_ARGUMENT_ERROR;
    command = (uint16_t)(0x5001u | ((uint16_t)reg << 4));
    return Transfer(id, command, &value);
}

TLE_Result TLE5012B_ReadAngle(uint8_t id, float *degrees)
{
    uint16_t raw;
    TLE_Result result;
    if (degrees == 0) return TLE_ARGUMENT_ERROR;
    result = TLE5012B_ReadReg(id, TLE_REG_AVAL, &raw);
    if (result == TLE_OK)
        *degrees = (float)(raw & 0x7FFFu) * (360.0f / 32768.0f);/* bit15为读取状态，不属于15位角度。 */
    return result;
}

TLE_Result TLE5012B_ReadAngularSpeed(uint8_t id, float *deg_per_s)
{
    /* 与Infineon官方calculateAngleSpeed()使用的标称更新周期一致。 */
    static const float update_us[4] = {21.3f, 42.7f, 85.3f, 170.6f};
    uint16_t mod1, mod2, raw, angle_range;
    int32_t speed;
    float period_us, window;
    TLE_Result result;
    if (id > 1u || deg_per_s == 0) return TLE_ARGUMENT_ERROR;

    result = TLE5012B_ReadReg(id, TLE_REG_MOD1, &mod1);
    if (result != TLE_OK) return result;
    result = TLE5012B_ReadReg(id, TLE_REG_MOD2, &mod2);
    if (result != TLE_OK) return result;

    angle_range = (uint16_t)((mod2 & 0x7FF0u) >> 4); /* ANGRANGE，通常为128 */
    /* 不在未知外部时钟下套用内部时钟周期；DSPU暂停时也不返回旧速度。 */
    if ((mod1 & 0x0014u) != 0u || angle_range == 0u) return TLE_CONFIG_ERROR;
    period_us = update_us[(mod1 >> 14) & 3u];       /* FIR_MD，bit15..14 */
    window = (mod2 & 0x0004u) ? 3.0f : 2.0f;      /* PREDICT：开3，关2 */

    result = TLE5012B_ReadReg(id, TLE_REG_ASPD, &raw); /* 命令0x8031 */
    if (result != TLE_OK) return result;
    speed = (int32_t)(raw & 0x7FFFu);              /* bit15是读取状态 */
    if (speed & 0x4000) speed |= 0xFFFFC000;       /* bit14为1时，将bit31..15补1 */

    *deg_per_s = (float)speed * (360.0f / 32768.0f) *
                (128.0f / (float)angle_range) * 1000000.0f / (window * period_us);
    return TLE_OK;
}
/* 配置CRC与SSC帧CRC算法相同，但数据范围不同：08h..0Eh两字节，
 * 再加0Fh高字节，共15字节，按高字节先算；0Fh低字节不参与计算。
 * 与Infineon官方regularCrcUpdate一致，保留所有其他配置/校准参数。 */
static uint8_t ConfigCRC8(const uint16_t config[8])
{
    uint8_t crc = 0xFFu, i, bit, byte;
    for (i = 0u; i < 15u; ++i) {
        byte = (i & 1u) ? (uint8_t)config[i/2u] : (uint8_t)(config[i/2u] >> 8);
        crc ^= byte;
        for (bit = 0u; bit < 8u; ++bit) {
            if (crc & 0x80u) crc = (uint8_t)((crc << 1) ^ 0x1Du);
            else crc = (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)~crc;
}

/* 仅用于初始化的两次配置写入：MOD2改变后、CRC_PAR更新前，芯片可能
 * 暂时报System error。传输CRC、应答、复位、访问错误和角度错误仍不放行。
 * 更新完成后必须读回校验并恢复正常安全字检查，不能带着异常进入电流环。 */
static TLE_Result WritePredictionConfig(uint8_t id, uint8_t reg, uint16_t value)
{
    TLE_Result result = TLE5012B_WriteReg(id, reg, value);
    if (result == TLE_STATUS_ERROR && (last_safety[id] & 0xB000u) == 0xB000u)
        return TLE_OK;
    return result;
}

float angle;
TLE_Result TLE5012B_Init(uint8_t id)
{
    uint16_t status, mod1, mod2, config[8], readback;
    uint8_t i;
    TLE_Result result = TLE5012B_ReadReg(id, TLE_REG_STAT, &status);
    if (result != TLE_OK) return result;
    result = TLE5012B_ReadReg(id, TLE_REG_MOD1, &mod1);
    if (result != TLE_OK) return result;
    result = TLE5012B_ReadReg(id, TLE_REG_MOD2, &mod2);
    if (result != TLE_OK) return result;
    /* 使用内部时钟且DSPU未暂停；ANGRANGE=128保持原有360度换算。 */
    if ((mod1 & 0x0014u) != 0u || ((mod2 & 0x7FF0u) >> 4) != 128u)
        return TLE_CONFIG_ERROR;

    if ((mod2 & 0x0004u) == 0u) { /* MOD2.PREDICT；已经开启时无需重复写入。 */
        for (i = 0u; i < 8u; ++i) {
            result = TLE5012B_ReadReg(id, (uint8_t)(TLE_REG_MOD2+i), &config[i]);
            if (result != TLE_OK) return result;
        }
        if (ConfigCRC8(config) != (uint8_t)config[7]) return TLE_CONFIG_ERROR;
        config[0] |= 0x0004u;
        config[7] = (uint16_t)((config[7] & 0xFF00u) | ConfigCRC8(config));
        result = WritePredictionConfig(id, TLE_REG_MOD2, config[0]);
        if (result != TLE_OK) return result;
        result = WritePredictionConfig(id, TLE_REG_TCO_Y, config[7]);
        if (result != TLE_OK) return result;
        Delay_ms(1u); /* 仅初始化等待配置生效；最长FIR周期约171us。 */
        result = TLE5012B_ReadReg(id, TLE_REG_STAT, &status); /* 清两次写之间的历史CRC状态 */
        if (result != TLE_OK) return result;
        /* 只允许历史S_FUSE(bit3)；其他错误不因初始化配置而被掩盖。
         * 排除保留bit8、SNR及RDST；后续读回/读角度仍严格检查安全字。 */
        if (status & 0x1EF7u) return TLE_STATUS_ERROR;
        for (i = 0u; i < 8u; ++i) {
            result = TLE5012B_ReadReg(id, (uint8_t)(TLE_REG_MOD2+i), &readback);
            if (result != TLE_OK) return result;
            if (readback != config[i]) return TLE_CONFIG_ERROR;
        }
    }
    return TLE5012B_ReadAngle(id, &angle);
}
