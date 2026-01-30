#ifndef INA2XX_SLAVE_H
#define INA2XX_SLAVE_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/i2c.h"
#include "pico/i2c_slave.h"

// INA226 Register Map (emulated)
#define INA2XX_REG_CONFIG       0x00
#define INA2XX_REG_SHUNT_VOLTAGE 0x01
#define INA2XX_REG_BUS_VOLTAGE  0x02
#define INA2XX_REG_POWER        0x03
#define INA2XX_REG_CURRENT      0x04
#define INA2XX_REG_CALIBRATION  0x05
#define INA2XX_REG_MASK_ENABLE  0x06
#define INA2XX_REG_ALERT_LIMIT  0x07
#define INA2XX_REG_MANUFACTURER_ID 0xFE
#define INA2XX_REG_DIE_ID       0xFF

// Default configuration
#define INA2XX_CONFIG_DEFAULT   0x4127  // Default config value
#define INA2XX_MANUFACTURER_ID  0x5449  // "TI" Texas Instruments
#define INA2XX_DIE_ID          0x2260  // INA226

// Device structure
typedef struct {
    i2c_inst_t *i2c;
    uint8_t addr;
    
    // Register storage (16-bit registers)
    uint16_t config;
    uint16_t shunt_voltage;   // Raw shunt voltage (2.5 µV/bit)
    uint16_t bus_voltage;     // Raw bus voltage (1.25 mV/bit)
    uint16_t power;           // Power (calculated)
    uint16_t current;         // Current (calculated)
    uint16_t calibration;     // Calibration register
    uint16_t mask_enable;
    uint16_t alert_limit;
    
    // Current register pointer for I2C transactions
    uint8_t reg_pointer;
    bool pointer_written;
    
    // Conversion parameters
    float shunt_resistor;     // Shunt resistor value in ohms (e.g., 0.01)
    float current_lsb;        // Current LSB in A/bit
    
    // Store actual values (for recalculation when calibration changes)
    float actual_current_amps;
    float actual_bus_voltage;
    
    // Callback for data received (optional)
    void (*on_data_received)(uint8_t reg, uint16_t value);
} ina2xx_slave_t;

/**
 * Initialize INA2XX slave emulator
 * @param dev: Device structure
 * @param i2c: I2C instance
 * @param addr: I2C slave address (typically 0x40-0x4F)
 * @param shunt_resistor: Shunt resistor value in ohms (e.g., 0.01 for 10mΩ)
 * @return true if successful
 */
bool ina2xx_slave_init(ina2xx_slave_t *dev, i2c_inst_t *i2c, uint8_t addr, float shunt_resistor);

/**
 * Set bus voltage reading (what Pixhawk will read)
 * @param dev: Device structure
 * @param voltage: Bus voltage in volts
 */
void ina2xx_slave_set_bus_voltage(ina2xx_slave_t *dev, float voltage);

/**
 * Set current reading (what Pixhawk will read)
 * @param dev: Device structure
 * @param current: Current in amperes
 */
void ina2xx_slave_set_current(ina2xx_slave_t *dev, float current);

/**
 * Set shunt voltage (typically calculated from current)
 * @param dev: Device structure
 * @param voltage: Shunt voltage in volts
 */
void ina2xx_slave_set_shunt_voltage(ina2xx_slave_t *dev, float voltage);

/**
 * Get current bus voltage setting
 * @param dev: Device structure
 * @return Bus voltage in volts
 */
float ina2xx_slave_get_bus_voltage(ina2xx_slave_t *dev);

/**
 * Get current current setting
 * @param dev: Device structure
 * @return Current in amperes
 */
float ina2xx_slave_get_current(ina2xx_slave_t *dev);

/**
 * Set callback for when Pixhawk writes to registers
 * @param dev: Device structure
 * @param callback: Callback function
 */
void ina2xx_slave_set_callback(ina2xx_slave_t *dev, void (*callback)(uint8_t reg, uint16_t value));

/**
 * Internal I2C slave handler (called by Pico SDK)
 * User should not call this directly
 */
void ina2xx_slave_irq_handler(i2c_inst_t *i2c, i2c_slave_event_t event);

// Global pointer for IRQ handler (only one instance supported)
extern ina2xx_slave_t *g_ina2xx_device;

#endif // INA2XX_SLAVE_H
