//Copyright 2021-2024(c) John Sullivan
//github.com/doppelhub/Honda_Insight_LiBCM

#ifndef adc_h
    #define adc_h

    uint8_t adc_packVoltage_VpinIn(void);

    int16_t adc_getLatestBatteryCurrent_amps    (void); //assist is positive
    int16_t adc_getLatestBatteryCurrent_deciAmps(void); //regen  is negative

    int16_t adc_getLatestSpoofedCurrent_amps(void);
    int16_t adc_getLatestSpoofedCurrent_deciAmps(void);

    int16_t adc_averageCurrent_getLatest_deciAmps(void);
    void    adc_averageCurrent_initialize(void);
  //#define ADC_AVERAGE_CURRENT_BITSHIFTS 3 // 8 samples
  //#define ADC_AVERAGE_CURRENT_BITSHIFTS 4 //16 samples
    #define ADC_AVERAGE_CURRENT_BITSHIFTS 5 //32 samples
  //#define ADC_AVERAGE_CURRENT_BITSHIFTS 6 //64 samples
    static_assert(((1023u << ADC_AVERAGE_CURRENT_BITSHIFTS) <= UINT16_MAX), "ADC_AVERAGE_CURRENT_BITSHIFTS overflows");
    #define ADC_AVERAGE_CURRENT_NUMSAMPLES (1u << ADC_AVERAGE_CURRENT_BITSHIFTS)
    //throw an error if someone tries to average more than QTY64 samples
    

    void adc_removeCurrentSensorCal(void);

    void adc_updateBatteryCurrent(void);

    uint16_t adc_getTemperature_counts(uint8_t tempToMeasure);

    void adc_calibrateBatteryCurrentSensorOffset(uint8_t isDebugTextSent);

    #define ADC_NOMINAL_0A_COUNTS 330 //calculated ADC 10b result when no current flows through sensor
    #define ADC_DECIAMP_OFFSET_ZERO_CURRENT ((ADC_NOMINAL_0A_COUNTS*69)>>5)
    #define ADC_MILLIAMPS_PER_COUNT 215 //Derivation here: ~/Electronics/PCB (KiCAD)/RevC/V&V/OEM Current Sensor.ods

#endif

/*
To implement later:

#define ADC_DDR DDRF
    #define ADC_DIR PORTF
    #define ADC_CURRENT_BIT  0 //mega pin A0 PF0
    #define ADC_TEMP_YEL_BIT 3 //mega pin A3 PF3
    #define ADC_TEMP_GRN_BIT 4 //mega pin A4 PF4
    #define ADC_TEMP_WHT_BIT 5 //mega pin A5 PF5
    #define ADC_TEMP_BLU_BIT 6 //mega pin A6 PF6
    #define ADC_VPIN_IN_BIT  7 //mega pin A7 PF7
    #define ADC_MASK ((1<<ADC_CURRENT_BIT)|(1<<ADC_TEMP_YEL_BIT)|(1<<ADC_TEMP_GRN_BIT)|(1<<ADC_TEMP_WHT_BIT)|(1<<ADC_TEMP_BLU_BIT)|(1<<ADC_VPIN_IN_BIT))
*/
