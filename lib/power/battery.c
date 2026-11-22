#include "battery.h"

#if BATTERY_ENABLE

static void Battery_AdcInit(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef  ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);          /* 72MHz / 6 = 12MHz，ADC 上限 14MHz */

    /* PA5 = 模拟输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_DeInit(ADC1);

    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    /* 校准 */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

void Battery_Init(void)
{
    Battery_AdcInit();
}

float Battery_Volts(void)
{
    uint16_t raw;

    ADC_RegularChannelConfig(ADC1, ADC_Channel_5, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    raw = ADC_GetConversionValue(ADC1);

    /* 3.3V 参考、12 位；再乘分压比 (R1+R2)/R2 */
    return ((float)raw * 3.3f / 4095.0f) * ((float)(BATTERY_R1_K + BATTERY_R2_K) / (float)BATTERY_R2_K);
}

uint8_t Battery_Level(void)
{
    float v = Battery_Volts();

    if (v < 3.0f)  return 3;      /* 没接分压 / 采集异常 */
    if (v >= 8.0f) return 2;      /* 高 */
    if (v >= 7.2f) return 1;      /* 中 */
    return 0;                     /* 低 */
}

#else

void Battery_Init(void) { }
float Battery_Volts(void) { return 0.0f; }
uint8_t Battery_Level(void) { return 3; }

#endif
