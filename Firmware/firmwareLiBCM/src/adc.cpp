//Copyright 2021-2024(c) John Sullivan
//github.com/doppelhub/Honda_Insight_LiBCM

//handles all ADC calls
//JTS2doLater: Remove Arduino functions
//JTS2doLater: use interrupts, so ADC calls don't block execution (each conversion takes ~112 us)

#include "libcm.h"

int8_t currentSensorOffsetCal = 0; //calibrated when current is known to be zero (e.g. each time after key turns off)

int16_t battCurrent_deciAmps = 0;
int16_t spoofedCurrent_deciAmps = 0;

uint16_t currentAccumulator = 0; //odd units: ADCcounts * ADC_AVERAGE_CURRENT_NUMSAMPLES

/////////////////////////////////////////////////////////////////////////////////////////

int16_t  adc_getLatestBatteryCurrent_amps    (void) { return ((battCurrent_deciAmps * 13) >> 7); } //multiply by 0.102 (ideally 0.100) //JTS2doLater: Don't use this function
int16_t  adc_getLatestBatteryCurrent_deciAmps(void) { return   battCurrent_deciAmps;             }

/////////////////////////////////////////////////////////////////////////////////////////

int16_t adc_getLatestSpoofedCurrent_amps    (void) { return ((spoofedCurrent_deciAmps * 13) >> 7); } //multiply by 0.102 (ideally 0.100) //JTS2doLater: Don't use this function
int16_t adc_getLatestSpoofedCurrent_deciAmps(void) { return spoofedCurrent_deciAmps;      }

/////////////////////////////////////////////////////////////////////////////////////////

void adc_removeCurrentSensorCal(void) { currentSensorOffsetCal = 0; }

/////////////////////////////////////////////////////////////////////////////////////////

uint8_t adc_packVoltage_VpinIn(void) //returns pack voltage (in volts)
{
    //Derivation:
          //packVoltage_VpinIn  =  VPIN_0to5v                               * 52 
          //                       VPIN_0to5v = adc_VPIN_raw() * 5 ) / 1024      //adc returns 10b result
          //packVoltage_VpinIn  =               adc_VPIN_raw() * 5 ) / 1024 * 52
          //packVoltage_VpinIn  =               adc_VPIN_raw() * 260 / 1024
          //packVoltage_VpinIn ~=               adc_VPIN_raw() /  4        + 3 //approximately equal between 120VDC and 250VDC
          //packVoltage_VpinIn ~=               adc_VPIN_raw() >> 2        + 3
    uint8_t packVoltage_VpinIn  = (uint8_t)((analogRead(PIN_VPIN_IN) >> 2) + 3);

    return packVoltage_VpinIn; //pack voltage in volts
} 

/////////////////////////////////////////////////////////////////////////////////////////

int16_t convert_battCurrent_counts_to_deciAmps(uint16_t counts)
{
    //convert current sensor's 10b adc result to deciAmps
    //see "RevC/V&V/OEM Current Sensor.ods" for measured results
    //see SPICE simulation for complete derivation
    // constexpr uint8_t SCALAR_HIGH_ASSIST = 35; //prevents uint16 overflow during heavy assist (max assist is 1023 adc counts) 
    // constexpr uint8_t SCALAR_OTHERWISE   = 69; //more accurate during regen and light assist, but overflows at very high assist current
    // constexpr uint16_t MAX_COUNTS_NO_OVERFLOW = 65535/SCALAR_OTHERWISE; //uint16_t transition point //adc results above this value will overflow 

    // int16_t deciAmps = 0;

    // if (counts < MAX_COUNTS_NO_OVERFLOW) { deciAmps = (int16_t)((counts * SCALAR_OTHERWISE  ) >> 5) - 711; } //200 mA uncertainty
    // else                                 { deciAmps = (int16_t)((counts * SCALAR_HIGH_ASSIST) >> 4) - 741; } //300 mA uncertainty

    //the following code:
    //  is equivalent to the above "SCALAR_OTHERWISE" case (which can overflow, hence SCALAR_HIGH_ASSIST)
    //  never overflows (hence SCALAR_HIGH_ASSIST case isn't required)
    //      deciAmps =          ((counts*69/32)                               )) - ADC_DECIAMP_OFFSET_ZERO_CURRENT
    //      deciAmps =          ((counts*64/32) + (counts*4/32) + (counts*1/32)) - ADC_DECIAMP_OFFSET_ZERO_CURRENT //break "times 69/32" into sum of 2^N parts
    //      deciAmps =          ((counts *2   ) + (counts /8  ) + (counts/32  )) - ADC_DECIAMP_OFFSET_ZERO_CURRENT
    int16_t deciAmps = (int16_t)((counts<<1   ) + (counts>>3  ) + (counts>>5  )) - ADC_DECIAMP_OFFSET_ZERO_CURRENT;

    return deciAmps;
}

/////////////////////////////////////////////////////////////////////////////////////////

void spoofCurrent(int16_t actualCurrent_dA)
{
    #if   defined (SET_CURRENT_HACK_60)
        spoofedCurrent_deciAmps = ((int16_t)(actualCurrent_dA *  9) >> 4); //multiply by 0.563 (ideally 0.549) = tell MCM 56.3% actual
    #elif defined (SET_CURRENT_HACK_40) 
        spoofedCurrent_deciAmps = ((int16_t)(actualCurrent_dA * 11) >> 4); //multiply by 0.688 (ideally 0.686) = tell MCM 68.8% actual
    #elif defined (SET_CURRENT_HACK_20)
        spoofedCurrent_deciAmps = ((int16_t)(actualCurrent_dA * 13) >> 4); //multiply by 0.813 (ideally 0.800) = tell MCM 81.3% actual
    #elif defined (SET_CURRENT_HACK_00)
        spoofedCurrent_deciAmps = actualCurrent_dA;
    #else
        #error (SET_CURRENT_HACK_xx value not selected in config.h)
    #endif

    BATTSCI_setSpoofedCurrent_deciAmps(spoofedCurrent_deciAmps);
}

/////////////////////////////////////////////////////////////////////////////////////////

//  1023 counts is maximum assist (~145 amps)
//   332 counts is 0 amps
//     0 counts is maximum regen (~71 amps)
uint16_t sample_battCurrent_counts(void)
{
    uint16_t rawCounts = analogRead(PIN_BATTCURRENT);
    uint16_t boundedCounts = 0;

    //bound adc result
    if      ( (currentSensorOffsetCal > 0) && (rawCounts > (1023 - currentSensorOffsetCal)) ) { boundedCounts = 1023; } //prevent values greater than 2^10-1
    else if ( (currentSensorOffsetCal < 0) && (rawCounts < (   0 - currentSensorOffsetCal)) ) { boundedCounts =    0; } //prevent wraparound
    else /* result will be between 0 & 1023 */                                                { boundedCounts = rawCounts + currentSensorOffsetCal; }

    return boundedCounts;
}

/////////////////////////////////////////////////////////////////////////////////////////

//moving average iir filter
void averageCurrent_accumulate(uint16_t newSample_counts)
{
    uint16_t newSampleScaled = (newSample_counts<<ADC_AVERAGE_CURRENT_BITSHIFTS);

    if (newSampleScaled > currentAccumulator) { currentAccumulator += ((newSampleScaled - currentAccumulator)>>ADC_AVERAGE_CURRENT_BITSHIFTS); }
    else                                      { currentAccumulator -= ((currentAccumulator - newSampleScaled)>>ADC_AVERAGE_CURRENT_BITSHIFTS); }
}

/////////////////////////////////////////////////////////////////////////////////////////

void adc_averageCurrent_initialize(void)
{
    uint16_t singleMeasurement = sample_battCurrent_counts();

    currentAccumulator = (singleMeasurement<<ADC_AVERAGE_CURRENT_BITSHIFTS);
}

/////////////////////////////////////////////////////////////////////////////////////////

//JTS2doLater: If multiple callers, do this math once and store the result for all callers
int16_t adc_averageCurrent_getLatest_deciAmps(void)
{
    uint16_t averageCounts = (currentAccumulator>>ADC_AVERAGE_CURRENT_BITSHIFTS);
    int16_t current_dA = convert_battCurrent_counts_to_deciAmps(averageCounts);

    return current_dA;
}

/////////////////////////////////////////////////////////////////////////////////////////

//sample battery current and update in deciAmps
void adc_updateBatteryCurrent(void)
{
    uint16_t batteryCounts = sample_battCurrent_counts();

    SoC_integrateCharge_adcCounts(batteryCounts); //coulomb counting
    averageCurrent_accumulate(batteryCounts);

    battCurrent_deciAmps = convert_battCurrent_counts_to_deciAmps(batteryCounts);

    spoofCurrent(battCurrent_deciAmps);
}

/////////////////////////////////////////////////////////////////////////////////////////

//only call this function when no current is flowing through the sensor (e.g. when key is off).
//MCM closes  pre-contactor ~190 ms after keyOn
//MCM closes main contactor ~330 ms after keyOn
void adc_calibrateBatteryCurrentSensorOffset(uint8_t isDebugTextSent)
{
    uint16_t adcResult = analogRead(PIN_BATTCURRENT);
    int16_t delta = (int16_t)ADC_NOMINAL_0A_COUNTS - (int16_t)adcResult;
    bool didTestPass = false;

    //verify returned value is in the right ballpark
    if ((delta > -10) && (delta < +10)) 
    {
        currentSensorOffsetCal = (int8_t)delta;
        didTestPass = true;
    } 
    
    if (isDebugTextSent == DEBUG_TEXT_ENABLED)
    {
        Serial.print(F("\nADC 0A offset: "));
        Serial.print(delta);

        if (didTestPass == true) { Serial.print(F(" (pass)")); }
        else                     { Serial.print(F(" (fail)")); }
    }
}

/////////////////////////////////////////////////////////////////////////////////////////

uint16_t adc_getTemperature_counts(uint8_t tempToMeasure) { return analogRead(tempToMeasure); }

/////////////////////////////////////////////////////////////////////////////////////////
