#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include "soc/gpio_num.h"
#include "pca9685-controller.hpp"
#include "sdkconfig.h"

class PCAController {
public:
    esp_err_t init(gpio_num_t sda, gpio_num_t scl) {

    }

private:
    i2c_master_bus_config_t bus_config = nullptr;
    i2c_device_config_t dev_config = nullptr;

    esp_err_t i2c_init(gpio_num_t sda, gpio_num_t scl) {


        bus_config = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enagle_internal_pullup = true,
        };

        dev_config = {
            .dev_addr_lenght = I2C_ADDR_BIT_LEN_7,
            .device_address = 0x40,
            .scl_speed_hz =
        }
    }
}