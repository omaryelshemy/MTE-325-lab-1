// Gives this file the two ADC function names used by main.c.
#include "axis_adc.h"

// Gives us snprintf() for building one serial message.
#include <stdio.h>

// Gives us USART_Transmit() for the serial monitor.
#include "example_usart.h"

// Gives us hadc1, the ADC control variable.
#include "xnucleoihm02a1_interface.h"

#define ADC_MAX       4095U  // 12 bits gives values from 0 to 4095.
#define ADC_VREF_MV   3300U  // The board reference voltage is 3300 mV.
#define ADC_SAMPLES   8U     // Average 8 readings to reduce noise.

static uint8_t adc_ready = 0U;            // 1 means the ADC setup worked.

// Send text to the serial monitor.
static void Print(const char *text) // text is the message we want to display.
{
  USART_Transmit(&huart2, (uint8_t *)text); // Send the text using UART 2.
}

// Take 8 ADC readings from one channel and return their average.
uint8_t AxisAdc_Read(uint32_t channel, uint16_t *average) // average stores the final ADC result.
{
  ADC_ChannelConfTypeDef config = {0}; // Store the channel settings for this read.
  uint32_t total = 0U; // Store the total of all 8 readings.
  uint8_t i;           // Count how many readings we have taken.

  // Do not read the ADC if setup failed.
  if (!adc_ready) // Check that ADC setup finished successfully.
    return 0U; // Return 0 to mean the reading failed.

  // Switch the ADC to the requested channel before reading it.
  config.Channel = channel; // Select the input channel.
  config.Rank = 1U; // Read only this channel.
  config.SamplingTime = ADC_SAMPLETIME_84CYCLES; // Allow the input to settle.
  if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) // Check that channel setup worked.
    return 0U; // Return 0 to mean the reading failed.

  // Repeat the ADC reading 8 times.
  for (i = 0U; i < ADC_SAMPLES; i++) // Start at 0 and stop after 8 readings.
  {
    // Start one ADC reading.
    // Then wait up to 10 ms for it to finish.
    if (HAL_ADC_Start(&hadc1) != HAL_OK || // Check whether the ADC started.
        HAL_ADC_PollForConversion(&hadc1, 10U) != HAL_OK) // Check whether it finished.
    {
      HAL_ADC_Stop(&hadc1); // Stop the ADC if there was an error.
      return 0U;            // Return 0 to mean the reading failed.
    }

    total += HAL_ADC_GetValue(&hadc1); // Get the raw value and add it to the total.
    HAL_ADC_Stop(&hadc1);              // Stop the ADC after this reading.
  }

  // Divide the total by 8 to get the average.
  // Adding half of 8 makes the integer division round correctly.
  *average = (uint16_t)((total + ADC_SAMPLES / 2U) / ADC_SAMPLES); // Save rounded average.

  return 1U; // Return 1 to mean the reading worked.
}

// Set up ADC1 to read analog pins A0 and A1.
void AxisAdc_Init(void) // This function runs once when the board starts.
{
  // This structure stores the settings for the ADC input channel.
  ADC_ChannelConfTypeDef channel = {0}; // Start all channel settings at zero.

  // Select ADC peripheral number 1.
  hadc1.Instance = ADC1; // Select ADC peripheral number 1.

  // Divide the 84 MHz peripheral clock by 4.
  // This gives the ADC a 21 MHz clock.
  hadc1.Init.ClockPrescaler = ADC_CLOCKPRESCALER_PCLK_DIV4; // Change 84 MHz to 21 MHz.

  // Use 12-bit precision.
  // A 12-bit result can be from 0 to 4095.
  hadc1.Init.Resolution = ADC_RESOLUTION12b; // Give results from 0 to 4095.

  // Disable scanning because we only read one channel.
  hadc1.Init.ScanConvMode = DISABLE; // We only use one input channel.

  // Disable continuous mode because we start each reading ourselves.
  hadc1.Init.ContinuousConvMode = DISABLE; // Read only when our code asks.

  // Disable discontinuous mode because we are not reading a group of channels.
  hadc1.Init.DiscontinuousConvMode = DISABLE; // Do not split a channel group.

  // Do not use an external signal to start a reading.
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE; // No hardware trigger.

  // Start each ADC reading from the code.
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START; // Start readings with code.

  // Put the 12-bit result on the right side of the data register.
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT; // Keep result in the lower 12 bits.

  // Take one conversion each time the ADC starts.
  hadc1.Init.NbrOfConversion = 1U; // Take one conversion at a time.

  // Do not use DMA to move ADC readings.
  hadc1.Init.DMAContinuousRequests = DISABLE; // The CPU reads the value directly.

  // Use the normal end-of-conversion setting.
  hadc1.Init.EOCSelection = DISABLE; // Use the normal completion flag.

  // Channel 0 is connected to PA0, which is Arduino pin A0.
  channel.Channel = ADC_CHANNEL_0; // Channel 0 is pin PA0 / Arduino A0.

  // This channel is first in the conversion order.
  channel.Rank = 1U; // Read this channel first.

  // Let the input settle for 84 ADC clock cycles before converting.
  channel.SamplingTime = ADC_SAMPLETIME_84CYCLES; // Allow 84 cycles for settling.

  // Apply the ADC settings and the channel settings.
  if (HAL_ADC_Init(&hadc1) != HAL_OK || // Check that ADC setup worked.
      HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) // Check channel setup.
  {
    Print("ADC A0 init failed.\r\n"); // Tell the user that setup failed.
    return;                          // Leave the function without enabling readings.
  }

  adc_ready = 1U; // Setup worked, so ADC readings are now allowed.

  // Tell the user which ADC settings are active.
  Print("ADC A0/A1 active: PA0/PA1, 12-bit, 0..4095 counts, Vref=3300mV.\r\n");
}

// Read the ADC, calculate useful values, and print them.
void AxisAdc_PrintStatusColumns(void) // Print the latest ADC information.
{
  uint16_t raw_a0;      // Store the averaged ADC value from A0.
  uint16_t raw_a1;      // Store the averaged ADC value from A1.
  uint32_t millivolts_a0; // Store the A0 voltage from 0 to 3300 mV.
  uint32_t millivolts_a1; // Store the A1 voltage from 0 to 3300 mV.
  uint32_t percent_a0;  // Store the A0 input level from 0 to 100 percent.
  uint32_t percent_a1;  // Store the A1 input level from 0 to 100 percent.
  char text[96];        // Store the message sent to the serial monitor.

  Print(" | ADC "); // Print the title for the ADC information.

  // Get one averaged ADC reading from each analog pin.
  if (!AxisAdc_Read(ADC_CHANNEL_0, &raw_a0) || !AxisAdc_Read(ADC_CHANNEL_1, &raw_a1)) // Read A0/A1 and check for an error.
  {
    Print("ERR"); // Show ERR if the reading failed.
    return;       // Stop this status update.
  }

  // Convert the raw values from 0-4095 into 0-3300 mV.
  millivolts_a0 = ((uint32_t)raw_a0 * ADC_VREF_MV + ADC_MAX / 2U) / ADC_MAX; // Scale A0 to 0-3300 mV.
  millivolts_a1 = ((uint32_t)raw_a1 * ADC_VREF_MV + ADC_MAX / 2U) / ADC_MAX; // Scale A1 to 0-3300 mV.

  // Convert the raw values from 0-4095 into 0-100 percent.
  percent_a0 = ((uint32_t)raw_a0 * 100U + ADC_MAX / 2U) / ADC_MAX; // Scale A0 to 0-100%.
  percent_a1 = ((uint32_t)raw_a1 * 100U + ADC_MAX / 2U) / ADC_MAX; // Scale A1 to 0-100%.

  // Put all ADC values into one line of text.
  snprintf(text, sizeof(text), "A0 raw=%u mV=%lu pct=%lu | A1 raw=%u mV=%lu pct=%lu", // Choose message format.
           (unsigned int)raw_a0, (unsigned long)millivolts_a0, (unsigned long)percent_a0, // Add A0 values.
           (unsigned int)raw_a1, (unsigned long)millivolts_a1, (unsigned long)percent_a1); // Add A1 values.

  Print(text); // Display all ADC values on the serial monitor.
}
