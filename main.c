#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/uart.h"

#include "mcp4726.h"
#include "ina2xx_slave.h"

// I2C0 defines (slave for pixhawk 5x)
// Address in ground control set to 65 = 0x41
#define I2C_SLAVE_ADDRESS 0x41
#define I2C0_PORT i2c0
#define I2C0_SDA_PIN 8
#define I2C0_SCL_PIN 9

// I2C1 defines (for DAC output)
#define I2C1_PORT i2c1
#define I2C1_SDA 18
#define I2C1_SCL 19

// Callback for when Pixhawk writes configuration
void pixhawk_data_callback(uint8_t reg, uint16_t value) {
    printf("[Pixhawk Write] Reg: 0x%02X, Value: 0x%04X\n", reg, value);
}

void i2c_scan() {
    printf("\nI2C Bus Scan\n");
    printf("   0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F\n");

    for (int addr = 0; addr < (1 << 7); ++addr) {
        if (addr % 16 == 0) {
            printf("%02x ", addr);
        }

        int ret;
        uint8_t rxdata;
        // Use timeout version with short timeout (500us)
        ret = i2c_read_timeout_us(I2C0_PORT, addr, &rxdata, 1, false, 500);
        printf(ret < 0 ? "." : "@");
        
        printf(addr % 16 == 15 ? "\n" : "  ");
    }
    printf("Done.\n");
}

int main()
{
    stdio_init_all();

    // Initialize I2C0 pins for slave (Pixhawk communication)
    gpio_init(I2C0_SDA_PIN);
    gpio_set_function(I2C0_SDA_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C0_SDA_PIN);
    
    gpio_init(I2C0_SCL_PIN);
    gpio_set_function(I2C0_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C0_SCL_PIN);
    
    i2c_init(I2C0_PORT, 100000);  // 100kHz bus speed
    
    // Initialize INA2XX slave emulator
    ina2xx_slave_t ina_sensor;
    ina2xx_slave_init(&ina_sensor, I2C0_PORT, I2C_SLAVE_ADDRESS, 0.01f);  // 10mΩ shunt
    ina2xx_slave_set_callback(&ina_sensor, pixhawk_data_callback);
    
    // Set initial values
    ina2xx_slave_set_bus_voltage(&ina_sensor, 12.6f);  // 12.6V battery
    ina2xx_slave_set_current(&ina_sensor, 5.0f);       // 5A current

    sleep_ms(2000); // Allow time to connect terminal program
    
    printf("\n=== BMS Firmware Started ===\n");
    printf("INA2XX Slave @ 0x%02X (emulating power monitor)\n", I2C_SLAVE_ADDRESS);
    printf("  Bus Voltage: %.2fV\n", ina2xx_slave_get_bus_voltage(&ina_sensor));
    printf("  Current: %.2fA\n", ina2xx_slave_get_current(&ina_sensor));
    printf("Waiting for Pixhawk...\n\n");

    uint32_t last_print_time = 0;
    uint32_t last_update_time = 0;

    // I2C1 initialization for DAC
    i2c_init(I2C1_PORT, 400*1000);
    
    gpio_set_function(I2C1_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C1_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C1_SDA);
    gpio_pull_up(I2C1_SCL);
    
    // Initialize MCP4726 DAC
    mcp4726_t dac;
    mcp4726_init(&dac, I2C1_PORT, 0x60, 3.3f);
    mcp4726_set_voltage(&dac, 1.65f);  // Set to 1.65V

    printf("\n=== Main loop started ===\n\n");

    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        
        // Update sensor values every 1 second (simulate changing values)
        if (now - last_update_time > 1000) {
            // Example: slowly vary voltage and current
            static float voltage = 12.6f;
            static float current = 5.0f;
            
            ina2xx_slave_set_bus_voltage(&ina_sensor, voltage);
            ina2xx_slave_set_current(&ina_sensor, current);
            
            last_update_time = now;
        }
        
        // Periodically print status (every 5 seconds)
        if (now - last_print_time > 5000) {
            printf("--- Status Update ---\n");
            printf("  Bus Voltage: %.2fV\n", ina2xx_slave_get_bus_voltage(&ina_sensor));
            printf("  Current: %.2fA\n", ina2xx_slave_get_current(&ina_sensor));
            printf("---------------------\n\n");
            last_print_time = now;
        }
        
        tight_loop_contents();
        sleep_ms(10);
    }

    return 0;
}
