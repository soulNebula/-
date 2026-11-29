#include "lightsensor.h"

static uint8_t s_dark = 0;

void LightSensor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef  ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA4 = 模拟输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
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

    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));

    /* 上电后按当前环境强制判定一次初值，避免初始落在回差区间内一直判“亮” */
    {
        uint16_t raw0 = LightSensor_Raw();
#if LIGHT_SENSOR_INVERT
        uint16_t v0 = (uint16_t)(4095U - raw0);
#else
        uint16_t v0 = raw0;
#endif
        s_dark = (v0 < LIGHT_DARK_TH) ? 1 : 0;
    }
}

uint16_t LightSensor_Raw(void)
{
    ADC_RegularChannelConfig(ADC1, ADC_Channel_4, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}

uint8_t LightSensor_IsDark(void)
{
    uint16_t raw = LightSensor_Raw();
    uint16_t v;

#if LIGHT_SENSOR_INVERT
    v = (uint16_t)(4095U - raw);     /* 统一成“越暗数值越小” */
#else
    v = raw;
#endif

    if (v < (uint16_t)(LIGHT_DARK_TH - LIGHT_DARK_HYST))      s_dark = 1;
    else if (v > (uint16_t)(LIGHT_DARK_TH + LIGHT_DARK_HYST)) s_dark = 0;

    return s_dark;
}
