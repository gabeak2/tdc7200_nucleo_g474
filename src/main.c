/*
 * TDC7200 Time-to-Digital Converter Driver
 * 
 * This driver interfaces with the TI TDC7200 high-resolution time-to-digital converter
 * to measure time intervals between START and STOP pulses with picosecond resolution.
 * 
 * Features:
 * - Two measurement modes: Mode 1 (0-500ns) and Mode 2 (500ns-8ms)
 * - Configurable trigger edge (rising/falling)
 * - Single and continuous measurement modes
 * - Built-in PWM test signal generation
 * - IIR low-pass filtering for continuous measurements
 * - Shell command interface for configuration and testing
 */

// Zephyr RTOS includes
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/printk.h>

// PWM and STM32-specific includes for test signal generation
#include <zephyr/drivers/pwm.h>
#include <stm32g4xx_ll_tim.h>

// Device tree node for TDC7200 SPI device
#define TDC7200_NODE DT_ALIAS(tdc0)

// TDC7200 external clock configuration
// The TDC7200 requires an external clock input for time measurements
#define TDC_CLOCK_FREQ_HZ  8000000  // 8 MHz external clock frequency
#define TDC_PERIOD_PS      (1000000000000ULL / TDC_CLOCK_FREQ_HZ)  // Clock period in picoseconds (125000 ps)

/* TDC7200 Register Addresses */
// Configuration registers
#define REG_CONFIG1            0x00  // Measurement mode, calibration, trigger settings
#define REG_CONFIG2            0x01  // Calibration periods, averaging settings
#define REG_INT_STATUS         0x02  // Interrupt status flags
#define REG_INT_MASK           0x03  // Interrupt enable/disable mask

// Overflow configuration registers
#define REG_COARSE_CNTR_OVF_H  0x04  // Coarse counter overflow (high byte)
#define REG_COARSE_CNTR_OVF_L  0x05  // Coarse counter overflow (low byte)
#define REG_CLOCK_CNTR_OVF_H   0x06  // Clock counter overflow (high byte)
#define REG_CLOCK_CNTR_OVF_L   0x07  // Clock counter overflow (low byte)
#define REG_CLOCK_CNTR_STOP_MASK_H 0x08  // Clock counter stop mask (high byte)
#define REG_CLOCK_CNTR_STOP_MASK_L 0x09  // Clock counter stop mask (low byte)

// Measurement result registers (24-bit values)
#define REG_TIME1              0x10  // Fine time measurement at START edge
#define REG_CLOCK_COUNT1       0x11  // Coarse clock count between START and STOP
#define REG_TIME2              0x12  // Fine time measurement at STOP edge
/* Note: Additional registers TIME3-TIME6 and CLOCK_COUNT2-5 available for multi-stop measurements */

// Calibration result registers
#define REG_CALIBRATION1       0x1B  // Calibration measurement 1 (reference period)
#define REG_CALIBRATION2       0x1C  // Calibration measurement 2 (N periods)

// SPI device specification from device tree
// Configured for 8-bit words, MSB first, master mode
static const struct spi_dt_spec tdc_spi = SPI_DT_SPEC_GET(TDC7200_NODE,
	SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB);

// GPIO pins for TDC7200 control
static const struct gpio_dt_spec tdc_en = GPIO_DT_SPEC_GET(TDC7200_NODE, en_gpios);   // Enable pin (active high)
static const struct gpio_dt_spec tdc_int = GPIO_DT_SPEC_GET(TDC7200_NODE, int_gpios); // Interrupt pin (active low)

// Measurement configuration variables
static bool continuous_mode = true;         // Flag for continuous measurement mode
static struct k_work continuous_work;        // Work queue item for continuous measurements
static uint8_t measurement_mode = 1;         // 1 = Mode 1 (0-500ns range), 2 = Mode 2 (500ns-8ms range)
static uint8_t trigger_edge = 0;             // 0 = rising edge trigger, 1 = falling edge trigger

// IIR Low-Pass Filter variables for noise reduction in continuous mode
static float g_lpf_alpha = 0.1f;             // Filter coefficient (0.0 = heavy filtering, 1.0 = no filtering)
static float g_lpf_y_prev = 0.0f;            // Previous filter output value
static bool g_lpf_initialized = false;       // Flag indicating if filter has been initialized

// Continuous Average Mode variables for running average filter
static bool continuous_avg_mode = false;     // Flag for continuous average mode
static float g_avg_z = 0.1f;                 // Running average coefficient z (0.0 to 1.0)
static float g_avg_y_prev = 0.0f;            // Previous running average output y[n-1]
static bool g_avg_initialized = false;       // Flag indicating if running average filter has been initialized

/* 
 * TEST SIGNAL GENERATION via TIM2 (PWM)
 * 
 * This section configures STM32 Timer 2 to generate test START/STOP pulses
 * synchronized to an external clock input. This allows testing the TDC7200
 * without external signal sources.
 * 
 * Pin Configuration:
 *   PB10 = START signal (TIM2 Channel 3)
 *   PA1  = STOP signal (TIM2 Channel 2) 
 *   PA0  = External Clock input (TIM2 ETR/CH1)
 * 
 * Operation:
 *   - TIM2 is clocked from PA0 using External Clock Mode 1
 *   - START and STOP pulses are generated with configurable delay
 *   - Delay is adjustable via the 'tdc delay' shell command
 */

// PWM device specifications from device tree for test signal generation
static const struct pwm_dt_spec pwm_start = PWM_DT_SPEC_GET(DT_ALIAS(pwm_start));  // START pulse output
static const struct pwm_dt_spec pwm_stop = PWM_DT_SPEC_GET(DT_ALIAS(pwm_stop));    // STOP pulse output

// Base frequency for PWM test signals (actual frequency depends on external clock)
#define PWM_FREQ_HZ 100000  // 100 kHz target frequency

/**
 * Configure TIM2 to use external clock from PA0 (Channel 1)
 * 
 * This function sets up TIM2 in External Clock Mode 1, where the timer
 * increments on each rising edge of the external clock signal on PA0.
 * This allows the PWM outputs to be synchronized with the same clock
 * that drives the TDC7200.
 */
static void configure_tim2_external_clock(void)
{
	// Step 1: Configure Channel 1 as input capture (TI1)
	// Map Input Capture 1 to Timer Input 1 (direct connection)
	LL_TIM_IC_SetActiveInput(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_ACTIVEINPUT_DIRECTTI);
	
	// Step 2: Select TI1FP1 as the trigger source
	// TI1FP1 = Timer Input 1 Filtered and Polarity-adjusted
	LL_TIM_SetTriggerInput(TIM2, LL_TIM_TS_TI1FP1);
	
	// Step 3: Enable External Clock Mode 1
	// Timer will increment on each trigger event (external clock edge)
	LL_TIM_SetSlaveMode(TIM2, TIM_SLAVEMODE_EXTERNAL1);
	
	// Step 4: Configure input capture polarity to rising edge
	// Timer increments on rising edges of the external clock
	LL_TIM_IC_SetPolarity(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_IC_POLARITY_RISING);
	
	// Step 5: Disable input filter (no filtering on external clock)
	LL_TIM_IC_SetFilter(TIM2, LL_TIM_CHANNEL_CH1, LL_TIM_IC_FILTER_FDIV1);
}

// Global variable for configurable delay between START and STOP pulses (in nanoseconds)
static uint32_t g_delay_ns = 150;

/**
 * Update PWM test signals with current delay setting
 * 
 * This function reconfigures the PWM outputs to generate START and STOP pulses
 * with the specified delay. The timing is calculated based on the external clock
 * frequency to ensure accurate physical timing.
 */
static void update_test_signals(void)
{
	// Calculate PWM period in external clock cycles
	// Example: 8MHz / 100kHz = 80 cycles per PWM period
	uint32_t period_cycles = TDC_CLOCK_FREQ_HZ / PWM_FREQ_HZ;
	
	// START pulse: 50% duty cycle (symmetric square wave)
	uint32_t pulse_start_cycles = period_cycles / 2;
	
	// STOP pulse: Delayed by specified nanoseconds
	// Convert nanoseconds to clock cycles: delay_ns * (clock_freq / 1e9)
	uint32_t delay_cycles = (uint64_t)g_delay_ns * TDC_CLOCK_FREQ_HZ / 1000000000ULL;
	
	// Ensure at least 1 cycle delay if non-zero delay requested
	if (delay_cycles == 0 && g_delay_ns > 0) delay_cycles = 1;
	
	// Clamp delay to valid range (must be less than period)
	if (delay_cycles >= period_cycles) delay_cycles = period_cycles - 1;

	// Configure START pulse PWM
	// Uses pwm_set_cycles for direct register access (bypasses nanosecond conversion)
	pwm_set_cycles(pwm_start.dev, pwm_start.channel, 
				   period_cycles, pulse_start_cycles, 
				   pwm_start.flags);
	
	// Configure STOP pulse PWM with inverted polarity
	// Inverted polarity creates the delayed pulse
	pwm_set_cycles(pwm_stop.dev, pwm_stop.channel, 
				   period_cycles, delay_cycles, 
				   pwm_stop.flags | PWM_POLARITY_INVERTED);

	// Restore external clock configuration (pwm_set may modify timer registers)
	configure_tim2_external_clock();
	
	// Ensure timer counter is running
	LL_TIM_EnableCounter(TIM2);
}

/**
 * Initialize PWM test signal generation
 * 
 * Checks that PWM devices are ready and configures the test signals.
 * Called once during system initialization.
 */
static void test_signal_init(void)
{
	// Verify PWM devices are ready before configuration
	if (!device_is_ready(pwm_start.dev) || !device_is_ready(pwm_stop.dev)) {
		printk("Error: PWM device not ready\n");
		return;
	}
	
	// Configure PWM outputs with current delay setting
	update_test_signals();
}


// Forward declarations for SPI register access functions
static int tdc_write_reg(uint8_t reg, uint32_t val, uint8_t len);
static int tdc_read_reg(uint8_t reg, uint32_t *val, uint8_t len);

/**
 * Initialize TDC7200 for measurement
 * 
 * Configures the TDC7200 registers for time-of-flight measurements:
 * - Sets measurement mode (1 or 2)
 * - Enables forced calibration
 * - Configures trigger edge
 * - Sets calibration periods
 * - Configures overflow thresholds
 * 
 * @return 0 on success, negative error code on failure
 */
static int tdc_init_measurement(void)
{
	int ret;
	
	// Configure CONFIG1 register
	// Bit 0: START_MEAS - Set to 0 during init (will be set to 1 to start measurement)
	// Bit 2-1: MEAS_MODE - 00=Mode 1 (0-500ns), 01=Mode 2 (500ns-8ms)
	// Bit 3 - start edge
	// Bit 4 - stop edge
	// Bit 5 - trigg_edge
	// Bit 6 - parity_en
	// Bit 7 - force calibration
	uint8_t config1 = 0x80; // 
	
	// Add measurement mode bit if Mode 2 selected
	if (measurement_mode == 2) {
		config1 |= 0x02; // Set MEAS_MODE bit
	}
	
	// Add trigger edge bit if falling edge selected
	if (trigger_edge == 1) {
		config1 |= 0x38; // Set TRIGG_EDGE bit for start, stop, trigger
	}
	
	// Write CONFIG1 register
	ret = tdc_write_reg(REG_CONFIG1, config1, 1);
	if (ret < 0) return ret;
	
	// Configure CONFIG2 register
	// Bits 7-6: Caliubration2 periods
	// Bits 5:3: NUM_AVG
	// Bits 2-0: NUM_STOP
	ret = tdc_write_reg(REG_CONFIG2, 0x40, 1); //1 stop, 8 avgs - 0x18
	if (ret < 0) return ret;
	
	// Configure interrupt mask
	// Bit 0: NEW_MEAS_INT - 0=enable, 1=disable new measurement interrupt
	// Setting to 0x00 enables all interrupts
	ret = tdc_write_reg(REG_INT_MASK, 0x00, 1);
	if (ret < 0) return ret;
	
	// Configure coarse counter overflow threshold based on measurement mode
	if (measurement_mode == 1) {
		// Mode 1: Maximum ~500ns (8MHz * 500ns = 4000 clock cycles = 0x0FA0)
		ret = tdc_write_reg(REG_COARSE_CNTR_OVF_H, 0x0F, 1);
		if (ret < 0) return ret;
		ret = tdc_write_reg(REG_COARSE_CNTR_OVF_L, 0xA0, 1);
	} else {
		// Mode 2: Maximum 8ms (allows longer time measurements)
		ret = tdc_write_reg(REG_COARSE_CNTR_OVF_H, 0xFF, 1);
		if (ret < 0) return ret;
		ret = tdc_write_reg(REG_COARSE_CNTR_OVF_L, 0xFF, 1);
	}
	if (ret < 0) return ret;
	
	return 0;
}

/**
 * Write to a TDC7200 register via SPI
 * 
 * @param reg Register address (0x00-0x3F)
 * @param val Value to write (8-bit or 24-bit)
 * @param len Number of bytes to write (1 or 3)
 * @return 0 on success, negative error code on failure
 */
static int tdc_write_reg(uint8_t reg, uint32_t val, uint8_t len)
{
	// Build command byte: bit 6 = R/W (1=write), bits 5-0 = register address
	uint8_t cmd = 0x40 | (reg & 0x3F);
	uint8_t data[4];
	
	// Pack value into byte array (MSB first)
	if (len == 1) {
		// 8-bit register
		data[0] = (uint8_t)val;
	} else if (len == 3) {
		// 24-bit register (MSB first)
		data[0] = (val >> 16) & 0xFF;
		data[1] = (val >> 8) & 0xFF;
		data[2] = val & 0xFF;
	}

	// Build SPI transaction: command byte followed by data bytes
	const struct spi_buf tx_bufs[] = {
		{ .buf = &cmd, .len = 1 },
		{ .buf = data, .len = len }
	};
	const struct spi_buf_set tx = { .buffers = tx_bufs, .count = 2 };

	// Execute SPI write transaction
	return spi_write_dt(&tdc_spi, &tx);
}

/**
 * Read from a TDC7200 register via SPI
 * 
 * @param reg Register address (0x00-0x3F)
 * @param val Pointer to store read value
 * @param len Number of bytes to read (1 or 3)
 * @return 0 on success, negative error code on failure
 */
static int tdc_read_reg(uint8_t reg, uint32_t *val, uint8_t len)
{
	// Build command byte: bit 6 = R/W (0=read), bits 5-0 = register address
	uint8_t cmd = reg & 0x3F;
	uint8_t data[4] = {0};

	// Build SPI transmit buffer (command byte only)
	const struct spi_buf tx_bufs[] = { { .buf = &cmd, .len = 1 } };
	const struct spi_buf_set tx = { .buffers = tx_bufs, .count = 1 };

	// Build SPI receive buffer (discard first byte, then read data)
	const struct spi_buf rx_bufs[] = {
		{ .buf = NULL, .len = 1 },      // Discard byte during command transmission
		{ .buf = data, .len = len }     // Receive data bytes
	};
	const struct spi_buf_set rx = { .buffers = rx_bufs, .count = 2 };

	// Execute SPI read transaction
	int ret = spi_transceive_dt(&tdc_spi, &tx, &rx);
	
	// Unpack received data (MSB first)
	if (ret == 0) {
		if (len == 1) {
			// 8-bit register
			*val = data[0];
		} else if (len == 3) {
			// 24-bit register (MSB first)
			*val = (data[0] << 16) | (data[1] << 8) | data[2];
		}
	}
	return ret;
}

/**
 * Display measurement results and calculate time-of-flight
 * 
 * This function reads the TDC7200 measurement registers, performs calibration
 * calculations, and displays the time-of-flight result. It handles both Mode 1
 * and Mode 2 measurements with automatic calibration period detection.
 * 
 * @param sh Shell instance for formatted output (NULL for continuous mode)
 */
static void display_measurement(const struct shell *sh)
{
	// Read measurement and calibration registers
	uint32_t time1, cal1, cal2, int_status;
	tdc_read_reg(REG_TIME1, &time1, 3);           // Fine time at START edge
	tdc_read_reg(REG_CALIBRATION1, &cal1, 3);     // Calibration reference (1 period)
	tdc_read_reg(REG_CALIBRATION2, &cal2, 3);     // Calibration measurement (N periods)
	tdc_read_reg(REG_INT_STATUS, &int_status, 1); // Interrupt status flags

	// Shell mode: Detailed output with all register values
	if (sh) {
		shell_print(sh, "TIME1: 0x%06X (%u), CAL1: 0x%06X (%u), CAL2: 0x%06X (%u)", 
		            time1, time1, cal1, cal1, cal2, cal2);
		
		// Calculate time-of-flight using TI datasheet formulas
		// Validate calibration data before calculation
		if (cal1 > 0 && cal2 > cal1 && time1 > 0) {
			/*
			 * TDC7200 Calibration Formula (from TI datasheet):
			 * 
			 * calCount = (CALIBRATION2 - CALIBRATION1) / (CALIBRATION2_PERIODS - 1)
			 * normLSB = CLOCKperiod / calCount
			 * 
			 * Where:
			 * - CALIBRATION1 = measurement of 1 clock period
			 * - CALIBRATION2 = measurement of N clock periods
			 * - calCount = TDC LSB count per clock period
			 * - normLSB = normalized LSB in picoseconds
			 */
			
			// Read CONFIG2 register (contains calibration period setting)
            uint32_t config2_val;
            tdc_read_reg(REG_CONFIG2, &config2_val, 1);

            // Auto-detect actual calibration periods from measured data
			// CAL1 measures 1 clock period, CAL2 measures N clock periods
			// Calculate ratio to determine actual N (handles configuration mismatches)
			uint32_t ratio = 0;
			if (cal1 > 0) {
				ratio = (cal2 + (cal1/2)) / cal1; // Integer division with rounding
			}
			
			// Use detected ratio as actual calibration period count
			uint32_t real_cal_periods = ratio;
			
			// Sanity check: minimum 2 periods required for valid calibration
			if (real_cal_periods < 2) real_cal_periods = 2;

            // Calculate calibration difference
            uint32_t cal_diff = cal2 - cal1;

            // Apply calibration formula: (CAL2 - CAL1) / (N - 1)
            // This gives the TDC LSB count per clock period
            uint32_t divisor = real_cal_periods - 1;
            if (divisor == 0) divisor = 1; // Prevent divide by zero

            // Calculate with fixed-point math (x1000 for 3 decimal places)
            uint32_t cal_count_x1000 = (cal_diff * 1000) / divisor;
			
			// Display calibration results
			shell_print(sh, "CAL2_PERIODS: %u, calCount: %u.%03u", 
			            real_cal_periods, cal_count_x1000 / 1000, cal_count_x1000 % 1000);
			
			// Calculate normalized LSB (TDC resolution in picoseconds)
			// normLSB = CLOCKperiod / calCount
			// For 8MHz clock: CLOCKperiod = 125ns = 125000ps
			uint64_t norm_lsb_ps_x1000 = (TDC_PERIOD_PS * 1000ULL) / (cal_count_x1000 / 1000);
			
			uint64_t time_ps;  // Final time-of-flight in picoseconds
			
			// Calculate time-of-flight based on measurement mode
			if (measurement_mode == 1) {
				// Mode 1 (0-500ns range): Simple formula
				// TOF = TIME1 × normLSB
				time_ps = ((uint64_t)time1 * norm_lsb_ps_x1000) / 1000;
			} else {
				// Mode 2 (500ns-8ms range): Extended formula with coarse counting
				// TOF = (TIME1 × normLSB) + (CLOCK_COUNT1 × CLOCKperiod) - (TIME2 × normLSB)
				// TIME1 = fine time at START, TIME2 = fine time at STOP
				// CLOCK_COUNT1 = number of complete clock periods between START and STOP
				
				uint32_t clock_count1, time2;
				tdc_read_reg(REG_CLOCK_COUNT1, &clock_count1, 3); // Read 24-bit register
				tdc_read_reg(REG_TIME2, &time2, 3);
				
				// CLOCK_COUNT is stored in upper 18 bits of 24-bit register
				// No it is not!!!! Do not bit shift
				clock_count1 = clock_count1 & 0x00FFFF;
				
				shell_print(sh, "CLOCK_COUNT1: %u, TIME2: 0x%06X (%u)", 
				            clock_count1, time2, time2);
				
				// Calculate each component of the Mode 2 formula
				
				// Component 1: Fine time at START edge
				uint64_t time1_ps = ((uint64_t)time1 * norm_lsb_ps_x1000) / 1000;
				
				// Component 2: Coarse time (complete clock periods)
				uint64_t clock_ps = (uint64_t)clock_count1 * 125000ULL;
				
				// Component 3: Fine time at STOP edge (subtracted)
				uint64_t time2_ps = ((uint64_t)time2 * norm_lsb_ps_x1000) / 1000;
				
				// Combine components: TOF = TIME1 + CLOCK_COUNT - TIME2
				// Check for underflow (shouldn't happen with valid measurements)
				uint64_t total_positive = time1_ps + clock_ps;
				if (total_positive > time2_ps) {
					time_ps = total_positive - time2_ps;
				} else {
					time_ps = 0; // Invalid measurement (STOP before START?)
				}
			}
			
			// Convert picoseconds to nanoseconds and microseconds for display
			uint32_t time_ns = (uint32_t)(time_ps / 1000);      // Integer nanoseconds
			uint32_t ps_frac = (uint32_t)(time_ps % 1000);      // Fractional picoseconds
			uint32_t time_us = time_ns / 1000;                  // Integer microseconds
			uint32_t ns_frac = time_ns % 1000;                  // Fractional nanoseconds
			
			// Display results in multiple formats
			shell_print(sh, "Time: %u.%03u ns (%u ps) [Mode %d]", 
			            time_ns, ps_frac, (uint32_t)time_ps, measurement_mode);
			shell_print(sh, "      %u.%03u us", time_us, ns_frac);
		}
		
		// Check interrupt status for error conditions
		// Display warnings after calculation to show partial results
		if (int_status & 0x02) {
			shell_warn(sh, "WARNING: Coarse counter overflow!");
		}
		if (int_status & 0x04) {
			shell_warn(sh, "WARNING: Clock counter overflow!");
		}
	} else {
		// Continuous mode: Minimal output optimized for data logging/plotting
		// Same calculation as shell mode, but output only final result
		if (cal1 > 0 && cal2 > cal1 && time1 > 0) {
			// Read configuration (not used, but kept for consistency)
			uint32_t config2_val;
			tdc_read_reg(REG_CONFIG2, &config2_val, 1);
			
			// Auto-detect calibration periods (same as shell mode)
			uint32_t real_cal_periods = 10;  // Default assumption
			if (cal1 > 0) {
				real_cal_periods = (cal2 + (cal1/2)) / cal1;
				if (real_cal_periods < 2) real_cal_periods = 2;
			}
			
			// Calculate calibration count
			uint32_t divisor = real_cal_periods - 1;
            if (divisor == 0) divisor = 1;

			uint32_t cal_diff = cal2 - cal1;
			uint32_t cal_count_x1000 = (cal_diff * 1000) / divisor;
			
			// Calculate normalized LSB and time-of-flight
			uint64_t norm_lsb_ps_x1000 = (TDC_PERIOD_PS * 1000ULL) / (cal_count_x1000 / 1000);
			uint64_t time_ps;
			
			// Mode-specific calculation (same formulas as shell mode)
			if (measurement_mode == 1) {
				// Mode 1: Simple formula
				time_ps = ((uint64_t)time1 * norm_lsb_ps_x1000) / 1000;
			} else {
				// Mode 2: Extended formula
				uint32_t clock_count1, time2;
				tdc_read_reg(REG_CLOCK_COUNT1, &clock_count1, 3);
				tdc_read_reg(REG_TIME2, &time2, 3);
				clock_count1 = clock_count1 & 0x00FFFF;
				
				uint64_t time1_ps = ((uint64_t)time1 * norm_lsb_ps_x1000) / 1000;
				uint64_t clock_ps = (uint64_t)clock_count1 * TDC_PERIOD_PS;
				uint64_t time2_ps = ((uint64_t)time2 * norm_lsb_ps_x1000) / 1000;
				uint64_t total_positive = time1_ps + clock_ps;
				if (total_positive > time2_ps) {
					time_ps = total_positive - time2_ps;
				} else {
					time_ps = 0; 
				}
			}
			
			// Convert to nanoseconds
			uint32_t time_ns = (uint32_t)(time_ps / 1000);
			uint32_t ps_frac = (uint32_t)(time_ps % 1000);
		
			/*
			 * Running Average Filter for continuous_avg mode
			 * 
			 * Formula: y[n] = z * x[n] + (1 - z) * y[n-1]
			 * 
			 * Where:
			 * - x[n] = current measurement
			 * - y[n-1] = previous filtered output
			 * - z = filter coefficient (0.0 = heavy filtering, 1.0 = no filtering)
			 */
			float current_value_ps = (float)time_ps;
			float output_value_ps = current_value_ps;
			
			// Apply running average filter if continuous_avg mode is active
			if (continuous_avg_mode) {
				// Initialize filter on first measurement
				if (!g_avg_initialized) {
					g_avg_y_prev = current_value_ps;
					g_avg_initialized = true;
				}
				
				// Apply running average: y[n] = z*x[n] + (1-z)*y[n-1]
				output_value_ps = g_avg_z * current_value_ps + (1.0f - g_avg_z) * g_avg_y_prev;
				g_avg_y_prev = output_value_ps;
			}
			
			// Output format: "<nanoseconds>.<picoseconds>\n"
			// Only output if measurement is in valid range (< 500ns for Mode 1)
			if(time_ns < 500) {
				uint32_t live_int = (uint32_t)(output_value_ps / 1000.0f);
				uint32_t live_frac = (uint32_t)output_value_ps % 1000;
				printk("%u.%03u\n",live_int, live_frac);
			}
		}
	}
}

/**
 * Perform a single TDC7200 measurement
 * 
 * Triggers a measurement by setting the START_MEAS bit, waits for the
 * interrupt to indicate completion, and displays the result.
 * Used by both single and continuous measurement modes.
 */
static void do_measurement(void)
{
	// Build CONFIG1 value with START_MEAS bit set
	// This triggers the TDC7200 to begin waiting for START/STOP pulses
	uint8_t config1 = 0x05; // Base: FORCE_CAL=1, START_MEAS=1
	
	// Add mode and edge configuration bits
	if (measurement_mode == 2) {
		config1 |= 0x02; // Mode 2 (extended range)
	}
	if (trigger_edge == 1) {
		config1 |= 0x10; // Falling edge trigger
	}
	
	// Write CONFIG1 to start measurement
	tdc_write_reg(REG_CONFIG1, config1, 1);
	
	// Wait for INTB pin to go low (active low interrupt)
	// INTB goes low when measurement is complete
	int timeout = 1000;  // 1 second timeout
	while (gpio_pin_get_dt(&tdc_int) != 0 && timeout--) {
		k_msleep(1);
	}
	
	// Process measurement if interrupt was received
	if (timeout > 0) {
		// Read interrupt status to determine measurement result
		uint32_t int_status;
		tdc_read_reg(REG_INT_STATUS, &int_status, 1);
		
		// Check for successful measurement (NEW_MEAS_INT bit)
		if (int_status & 0x01) {
			display_measurement(NULL); // Display result (NULL = continuous mode)
		} else {
			// Display error messages if measurement failed
			if (int_status & 0x02) {
				printk("Error: Coarse Counter Overflow! (Signal missing or too long delay?)\n");
			}
			if (int_status & 0x04) {
				printk("Error: Clock Counter Overflow!\n");
			}
		}
	}
	// If timeout occurred, silently skip (no START/STOP pulses received)
}

/**
 * Work queue handler for continuous measurement mode
 * 
 * This function is called repeatedly to perform continuous measurements.
 * It triggers a measurement and resubmits itself to the work queue.
 * 
 * @param work Pointer to work structure (unused)
 */
static void continuous_handler(struct k_work *work)
{
	if (continuous_mode) {
		do_measurement();              // Perform one measurement
		k_work_submit(&continuous_work); // Resubmit for next measurement
	}
}

/**
 * Shell command: tdc test
 * 
 * Tests basic SPI communication with the TDC7200 by reading and writing
 * configuration registers. Also displays the state of control pins.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector
 * @return 0 on success
 */
static int cmd_tdc_test(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "Testing SPI communication...");
	
	// Test 1: Read CONFIG1 register (should be 0x00 after reset)
	uint32_t config1;
	int ret = tdc_read_reg(REG_CONFIG1, &config1, 1);
	shell_print(sh, "CONFIG1 read: ret=%d, value=0x%02X", ret, config1);
	
	// Test 2: Write and read back CONFIG2 register
	tdc_write_reg(REG_CONFIG2, 0x01, 1);
	uint32_t config2;
	tdc_read_reg(REG_CONFIG2, &config2, 1);
	shell_print(sh, "CONFIG2 write 0x01, read back: 0x%02X", config2);
	
	// Test 3: Check EN pin state (should be high when enabled)
	int en_state = gpio_pin_get_dt(&tdc_en);
	shell_print(sh, "EN pin state: %d", en_state);
	
	// Test 4: Check INT pin state (should be high when idle)
	int int_state = gpio_pin_get_dt(&tdc_int);
	shell_print(sh, "INT pin state: %d (should be 1 when idle)", int_state);
	
	return 0;
}

/**
 * Shell command: tdc regs
 * 
 * Dumps all important TDC7200 registers for debugging. Displays configuration,
 * measurement results, calibration values, and current settings.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector
 * @return 0 on success
 */
static int cmd_tdc_regs(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "TDC7200 Register Dump:");
	
	uint32_t val;
	
	// Configuration registers
	tdc_read_reg(REG_CONFIG1, &val, 1);
	shell_print(sh, "CONFIG1 (0x00):      0x%02X", val);
	
	tdc_read_reg(REG_CONFIG2, &val, 1);
	shell_print(sh, "CONFIG2 (0x01):      0x%02X", val);
	
	// Status registers
	tdc_read_reg(REG_INT_STATUS, &val, 1);
	shell_print(sh, "INT_STATUS (0x02):   0x%02X", val);
	
	tdc_read_reg(REG_INT_MASK, &val, 1);
	shell_print(sh, "INT_MASK (0x03):     0x%02X", val);
	
	// Measurement result registers
	tdc_read_reg(REG_TIME1, &val, 3);
	shell_print(sh, "TIME1 (0x10):        0x%06X", val);
	
	tdc_read_reg(REG_CLOCK_COUNT1, &val, 3);
	val = val >> 6; // Extract upper 18 bits
	shell_print(sh, "CLOCK_COUNT1 (0x11): 0x%06X (%u)", val, val);
	
	tdc_read_reg(REG_TIME2, &val, 3);
	shell_print(sh, "TIME2 (0x12):        0x%06X", val);
	
	// Calibration registers
	tdc_read_reg(REG_CALIBRATION1, &val, 3);
	shell_print(sh, "CALIBRATION1 (0x1B): 0x%06X", val);
	
	tdc_read_reg(REG_CALIBRATION2, &val, 3);
	shell_print(sh, "CALIBRATION2 (0x1C): 0x%06X", val);
	
	// Display current configuration
	shell_print(sh, "");
	shell_print(sh, "Current mode: %d, Trigger edge: %s", 
	            measurement_mode, trigger_edge ? "falling" : "rising");
	
	// Display usage reminder
	shell_print(sh, "");
	shell_print(sh, "IMPORTANT: TDC7200 requires:");
	shell_print(sh, "  1. External CLOCK input (typically 8MHz)");
	shell_print(sh, "  2. START pulse on START pin");
	shell_print(sh, "  3. STOP pulse on STOP pin (after START)");
	shell_print(sh, "  4. EN pin HIGH (currently: %d)", gpio_pin_get_dt(&tdc_en));
	
	return 0;
}

/**
 * Shell command: tdc edge <rising|falling>
 * 
 * Sets the trigger edge for START/STOP pulses. The TDC7200 can trigger on
 * either rising or falling edges.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = "rising" or "falling")
 * @return 0 on success, -EINVAL on invalid argument
 */
static int cmd_tdc_edge(const struct shell *sh, size_t argc, char **argv)
{
	// Display current setting if no argument provided
	if (argc < 2) {
		shell_print(sh, "Current trigger edge: %s", trigger_edge ? "falling" : "rising");
		shell_print(sh, "Usage: tdc edge <rising|falling>");
		return 0;
	}
	
	// Parse edge argument
	if (strcmp(argv[1], "rising") == 0) {
		trigger_edge = 0;
	} else if (strcmp(argv[1], "falling") == 0) {
		trigger_edge = 1;
	} else {
		shell_error(sh, "Invalid edge. Use 'rising' or 'falling'.");
		return -EINVAL;
	}
	
	shell_print(sh, "Switching to %s edge...", trigger_edge ? "falling" : "rising");
	
	// Reinitialize TDC7200 with new edge setting
	int ret = tdc_init_measurement();
	if (ret < 0) {
		shell_error(sh, "Failed to reinitialize: %d", ret);
		return ret;
	}
	
	shell_print(sh, "%s edge trigger active.", trigger_edge ? "Falling" : "Rising");
	return 0;
}

/**
 * Shell command: tdc mode <1|2>
 * 
 * Switches between TDC7200 measurement modes:
 * - Mode 1: 0-500ns range with higher resolution
 * - Mode 2: 500ns-8ms range with lower resolution
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = "1" or "2")
 * @return 0 on success, -EINVAL on invalid argument
 */
static int cmd_tdc_mode(const struct shell *sh, size_t argc, char **argv)
{
	// Display current mode if no argument provided
	if (argc < 2) {
		shell_print(sh, "Current mode: %d", measurement_mode);
		shell_print(sh, "Usage: tdc mode <1|2>");
		shell_print(sh, "  Mode 1: 0-500ns range (higher resolution)");
		shell_print(sh, "  Mode 2: 500ns-8ms range (lower resolution)");
		return 0;
	}
	
	// Parse and validate mode argument
	int new_mode = atoi(argv[1]);
	if (new_mode != 1 && new_mode != 2) {
		shell_error(sh, "Invalid mode. Use 1 or 2.");
		return -EINVAL;
	}
	
	// Update mode and reinitialize
	measurement_mode = new_mode;
	shell_print(sh, "Switching to Mode %d...", measurement_mode);
	
	// Reinitialize TDC7200 with new mode
	int ret = tdc_init_measurement();
	if (ret < 0) {
		shell_error(sh, "Failed to reinitialize: %d", ret);
		return ret;
	}
	
	shell_print(sh, "Mode %d active.", measurement_mode);
	return 0;
}

/**
 * Shell command: tdc init
 * 
 * Reinitializes the TDC7200 with current settings. Useful for recovering
 * from error states or applying configuration changes.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector
 * @return 0 on success
 */
static int cmd_tdc_init(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "Reinitializing TDC7200...");
	
	// Reinitialize TDC7200 with current configuration
	int ret = tdc_init_measurement();
	if (ret < 0) {
		shell_error(sh, "Initialization failed: %d", ret);
		return ret;
	}
	
	shell_print(sh, "Initialization complete. Mode %d active.", measurement_mode);
	
	// Read back and verify configuration registers
	uint32_t config1, config2;
	tdc_read_reg(REG_CONFIG1, &config1, 1);
	tdc_read_reg(REG_CONFIG2, &config2, 1);
	shell_print(sh, "CONFIG1: 0x%02X (expected 0x06)", config1);
	shell_print(sh, "CONFIG2: 0x%02X (expected 0x0A)", config2);
	
	return 0;
}

/**
 * Shell command: tdc single
 * 
 * Performs a single time-of-flight measurement. Waits for START and STOP
 * pulses, then displays the calculated time-of-flight with full details.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector
 * @return 0 on success
 */
static int cmd_tdc_single(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "Waiting for measurement (START/STOP pulses)...");
	
	// Verify TDC7200 configuration before starting
	uint32_t config_check;
	tdc_read_reg(REG_CONFIG1, &config_check, 1);
	uint8_t expected_config = (measurement_mode == 2) ? 0x06 : 0x04;
	if ((config_check & 0x06) != expected_config) {
		shell_warn(sh, "CONFIG1 not set correctly (0x%02X), reinitializing...", config_check);
		tdc_init_measurement();
	}
	
	// Build CONFIG1 value to start measurement
	uint8_t config1 = 0x80; // Base: FORCE_CAL=1, START_MEAS=1
	if (measurement_mode == 2) {
		config1 |= 0x02; // Add MEAS_MODE for Mode 2
	}
	if (trigger_edge == 1) {
		config1 |= 0x18; // Add TRIGG_EDGE for falling edge for start and stop
	}
	
	// Write CONFIG1 to trigger measurement
	int ret = tdc_write_reg(REG_CONFIG1, config1, 1);
	if (ret < 0) {
		shell_error(sh, "Failed to write CONFIG1: %d", ret);
		return ret;
	}
	
	// Wait for INTB pin to go low (measurement complete)
	int timeout = 5000; // 5 second timeout
	
	while (gpio_pin_get_dt(&tdc_int) != 0 && timeout--) {
		k_msleep(1);
	}
	
	// Process measurement result
	if (timeout > 0) {
		// Read interrupt status to check result
		uint32_t int_status;
		tdc_read_reg(REG_INT_STATUS, &int_status, 1);
		shell_print(sh, "INT_STATUS: 0x%02X", int_status);
		
		// Check for error conditions
		if (int_status & 0x02) {
			shell_error(sh, "Error: Coarse Counter Overflow! (Signal missing or too long delay?)");
		}
		if (int_status & 0x04) {
			shell_error(sh, "Error: Clock Counter Overflow!");
		}

		// Display measurement if successful
		if (int_status & 0x01) {
			display_measurement(sh);
		} else {
			// Provide troubleshooting hints
			shell_print(sh, "INT triggered but no new measurement flag.");
			shell_print(sh, "This usually means:");
			shell_print(sh, "  - No START pulse received");
			shell_print(sh, "  - No STOP pulse after START");
			shell_print(sh, "  - STOP arrived before START");
			shell_print(sh, "Try running 'tdc regs' to see register state.");
		}
	} else {
		shell_print(sh, "No measurement received (timeout).");
	}
	return 0;
}

/**
 * Shell command: tdc continuous <start|stop>
 * 
 * Starts or stops continuous measurement mode. In continuous mode, measurements
 * are performed repeatedly and output in a minimal format suitable for data
 * logging or real-time plotting.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = "start" or "stop")
 * @return 0 on success
 */
static int cmd_tdc_continuous(const struct shell *sh, size_t argc, char **argv)
{
	// Handle "stop" command
	if (argc > 1 && strcmp(argv[1], "stop") == 0) {
		continuous_mode = false;
		shell_print(sh, "Continuous measurement stopping...");
	} 
	// Handle "start" command
	else if (argc > 1 && strcmp(argv[1], "start") == 0) {
		if (continuous_mode) {
			shell_print(sh, "Continuous mode already running.");
			return 0;
		}
		// Start continuous measurement mode
		continuous_mode = true;
		shell_print(sh, "Starting continuous measurement (type 'tdc continuous stop' to stop)...");
		k_work_submit(&continuous_work);  // Submit first work item
	} 
	// Display usage if no valid argument
	else {
		shell_print(sh, "Usage: tdc continuous <start|stop>");
	}
	return 0;
}

/**
 * Shell command: tdc delay <nanoseconds>
 * 
 * Sets the delay between START and STOP test signals in nanoseconds.
 * This adjusts the PWM outputs to create a known time-of-flight for testing.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = delay in nanoseconds)
 * @return 0 on success
 */
static int cmd_tdc_delay(const struct shell *sh, size_t argc, char **argv)
{
	// Display current delay if no argument provided
	if (argc < 2) {
		shell_print(sh, "Current delay: %u ns", g_delay_ns);
		shell_print(sh, "Usage: tdc delay <ns>");
		return 0;
	}
	
	// Parse delay value and update test signals
	uint32_t ns = (uint32_t)atoi(argv[1]);
	shell_print(sh, "Setting delay to %u ns", ns);
	g_delay_ns = ns;
	
	// Reconfigure PWM outputs with new delay
	update_test_signals();
	return 0;
}

/**
 * Shell command: tdc alpha <value>
 * 
 * Sets the IIR low-pass filter alpha coefficient for continuous measurements.
 * Alpha ranges from 0.0 (heavy filtering) to 1.0 (no filtering).
 * Note: The filter is currently disabled in the code.
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = alpha value 0.0-1.0)
 * @return 0 on success, -EINVAL on invalid value
 */
static int cmd_tdc_alpha(const struct shell *sh, size_t argc, char **argv)
{
	// Display current alpha if no argument provided
	if (argc < 2) {
		shell_print(sh, "Current alpha: %.3f", g_lpf_alpha);
		shell_print(sh, "Usage: tdc alpha <value>");
		shell_print(sh, "  value: 0.0 to 1.0 (higher = less filtering)");
		return 0;
	}
	
	// Parse and validate alpha value
	float alpha = strtof(argv[1], NULL);
	if (alpha < 0.0f || alpha > 1.0f) {
		shell_error(sh, "Alpha must be between 0.0 and 1.0");
		return -EINVAL;
	}
	
	// Update filter coefficient and reset filter state
	g_lpf_alpha = alpha;
	g_lpf_initialized = false; // Reset filter to reinitialize on next measurement
	shell_print(sh, "IIR filter alpha set to %.3f", g_lpf_alpha);
	return 0;
}

/**
 * Shell command: tdc continuous_avg <start <z> | stop>
 * 
 * Starts or stops continuous measurement mode with running average filter.
 * The filter applies: y[n] = z*x[n] + (1-z)*y[n-1]
 * 
 * @param sh Shell instance
 * @param argc Argument count
 * @param argv Argument vector (argv[1] = "start" or "stop", argv[2] = z value)
 * @return 0 on success, -EINVAL on invalid argument
 */
static int cmd_tdc_continuous_avg(const struct shell *sh, size_t argc, char **argv)
{
	// Handle "stop" command
	if (argc > 1 && strcmp(argv[1], "stop") == 0) {
		continuous_avg_mode = false;
		continuous_mode = false;
		shell_print(sh, "Continuous average mode stopping...");
	} 
	// Handle "start <z>" command
	else if (argc > 2 && strcmp(argv[1], "start") == 0) {
		// Parse and validate z parameter
		float z = strtof(argv[2], NULL);
		if (z < 0.0f || z > 1.0f) {
			shell_error(sh, "z must be between 0.0 and 1.0");
			return -EINVAL;
		}
		
		// Check if already running
		if (continuous_avg_mode) {
			shell_print(sh, "Continuous average mode already running.");
			return 0;
		}
		
		// Configure and start continuous average mode
		g_avg_z = z;
		g_avg_initialized = false;  // Reset filter state
		continuous_avg_mode = true;
		continuous_mode = true;      // Enable continuous measurement loop
		
		shell_print(sh, "Starting continuous average mode with z=%.3f", g_avg_z);
		shell_print(sh, "(type 'tdc continuous_avg stop' to stop)");
		k_work_submit(&continuous_work);  // Submit first work item
	} 
	// Display usage if no valid argument
	else {
		shell_print(sh, "Usage: tdc continuous_avg <start <z> | stop>");
		shell_print(sh, "  z: filter coefficient 0.0-1.0");
		shell_print(sh, "     (higher z = less filtering, more responsive)");
		shell_print(sh, "     (lower z = more filtering, smoother output)");
		shell_print(sh, "Current z: %.3f, Mode: %s", g_avg_z, 
		            continuous_avg_mode ? "RUNNING" : "STOPPED");
	}
	return 0;
}


// Shell command structure definition
// Defines all available TDC7200 shell commands and their handlers
SHELL_STATIC_SUBCMD_SET_CREATE(sub_tdc,
	SHELL_CMD(test, NULL, "Test SPI communication", cmd_tdc_test),
	SHELL_CMD(mode, NULL, "Switch measurement mode (1 or 2)", cmd_tdc_mode),
	SHELL_CMD(edge, NULL, "Set trigger edge (rising or falling)", cmd_tdc_edge),
	SHELL_CMD(init, NULL, "Reinitialize TDC7200", cmd_tdc_init),
	SHELL_CMD(regs, NULL, "Dump all registers", cmd_tdc_regs),
	SHELL_CMD(single, NULL, "Single conversion", cmd_tdc_single),
	SHELL_CMD(continuous, NULL, "Continuous stream (start/stop)", cmd_tdc_continuous),
	SHELL_CMD(continuous_avg, NULL, "Continuous with running average (start <z> / stop)", cmd_tdc_continuous_avg),
	SHELL_CMD(delay, NULL, "Set PWM delay (ns) between ChA and ChB", cmd_tdc_delay),
	SHELL_CMD(alpha, NULL, "Set IIR filter alpha (0.0-1.0)", cmd_tdc_alpha),
	SHELL_SUBCMD_SET_END
);

// Register the "tdc" command with all subcommands
SHELL_CMD_REGISTER(tdc, &sub_tdc, "TDC7200 commands", NULL);

/**
 * Main application entry point
 * 
 * Initializes the TDC7200 hardware and PWM test signal generation.
 * After initialization, the shell interface is available for user commands.
 * 
 * @return 0 on success
 */
int main(void)
{
	int ret;

	// Verify SPI device is ready
	if (!spi_is_ready_dt(&tdc_spi)) {
		printk("SPI device not ready\n");
		return 0;
	}

	// Verify GPIO devices are ready
	if (!gpio_is_ready_dt(&tdc_en) || !gpio_is_ready_dt(&tdc_int)) {
		printk("GPIO devices not ready\n");
		return 0;
	}

	// Configure EN pin as output (active high to enable TDC7200)
	ret = gpio_pin_configure_dt(&tdc_en, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) return 0;

	// Configure INT pin as input (active low interrupt from TDC7200)
	ret = gpio_pin_configure_dt(&tdc_int, GPIO_INPUT);
	if (ret < 0) return 0;

	// Power up TDC7200 by setting EN pin high
	gpio_pin_set_dt(&tdc_en, 1);
	k_msleep(100); // Wait for TDC7200 power-up sequence

	// Initialize work queue for continuous measurement mode
	k_work_init(&continuous_work, continuous_handler);

	// Initialize TDC7200 registers with default configuration
	ret = tdc_init_measurement();
	if (ret < 0) {
		printk("Failed to initialize TDC7200: %d\n", ret);
		return 0;
	}

	printk("TDC7200 Serial Terminal Ready\n");
	
	// Initialize PWM test signal generation
	// test_signal_init();  
	
	// printk("PWM Test Signals Active (PB10=START, PA1=STOP, PA0=ExtClk)\n");

	/*
	 * Debug code for monitoring TIM2 counter (commented out)
	 * Uncomment to verify external clock is working
	 */
	/*
	while (1) {
		k_sleep(K_MSEC(100));
		static int spam = 0;
		if (spam++ < 5) {
			uint32_t c = LL_TIM_GetCounter(TIM2);
			printk("DEBUG: TIM2 CNT = %u (SMCR=0x%x)\n", c, TIM2->SMCR);
		}
	}
	*/
	
	return 0;
}
