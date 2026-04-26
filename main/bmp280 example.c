#include <stdio.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

#define BMP280_ADDRESS 0x77
#define I2C_FREQ 100000
#define I2C_SDA_PIN GPIO_NUM_23
#define I2C_SCL_PIN GPIO_NUM_22

typedef struct {
    uint16_t    dig_T1;
    int16_t     dig_T2;
    int16_t     dig_T3;
    uint16_t    dig_P1;
    int16_t     dig_P2;
    int16_t     dig_P3;
    int16_t     dig_P4;
    int16_t     dig_P5;
    int16_t     dig_P6;
    int16_t     dig_P7;
    int16_t     dig_P8;
    int16_t     dig_P9;
} bmp280_NVS_t;

 typedef struct {
    bmp280_NVS_t bmp280_NVS;
    int32_t adc_P;
    int32_t adc_T;
    uint32_t compensated_P;
    int32_t compensated_T;
} bmp280_data_t;

// Compensation code provided by Bosch directly in the BMP280 datasheet.

/**
 * @brief Compensate raw BMP280 ADC readings and calculate temperature and pressure.
 *
 * Performs temperature and pressure compensation on raw ADC values from the BMP280 sensor
 * using factory calibration coefficients from the device's non-volatile storage (NVS).
 * The algorithm is based on the official Bosch BMP280 datasheet compensation formulas.
 *
 * Temperature compensation must be performed first, as the calculated t_fine value is
 * required for accurate pressure compensation.
 *
 * @param[in,out] bmp280_data Pointer to the BMP280 data structure containing:
 *                - bmp280_NVS: Calibration coefficients (dig_T1-T3, dig_P1-P9)
 *                - adc_T: Raw temperature ADC value (20-bit format)
 *                - adc_P: Raw pressure ADC value (20-bit format)
 *                Output fields filled:
 *                - compensated_T: Temperature in 0.01°C resolution (e.g., 5123 = 51.23°C)
 *                - compensated_P: Pressure in Pa, Q24.8 format (e.g., 24674867/256 = 963.862 hPa)
 *
 * @return ESP_OK if compensation succeeded.
 * @return ESP_ERR_INVALID_ARG if pressure calibration coefficient validation fails
 *         (division by zero protection; sensor likely not properly calibrated).
 *
 * @note The calibration coefficients (bmp280_data->bmp280_NVS) must be read from
 *       the sensor before calling this function (register 0x88-0xA1, 24 bytes).
 *
 * @note Raw ADC values must be in the correct 20-bit format:
 *       - adc_T = (MSB << 12) | (LSB << 4) | (XLSB >> 4)
 *       - adc_P = (MSB << 12) | (LSB << 4) | (XLSB >> 4)
 */
esp_err_t bmp280_compensate(bmp280_data_t *bmp280_data)
{
    int32_t var1, var2, t_fine;

    var1 = ((((bmp280_data->adc_T>>3) - ((int32_t)bmp280_data->bmp280_NVS.dig_T1<<1))) * ((int32_t)bmp280_data->bmp280_NVS.dig_T2)) >> 11;
    var2 = (((((bmp280_data->adc_T>>4) - ((int32_t)bmp280_data->bmp280_NVS.dig_T1)) * ((bmp280_data->adc_T>>4) - ((int32_t)bmp280_data->bmp280_NVS.dig_T1)))>> 12) * ((int32_t)bmp280_data->bmp280_NVS.dig_T3)) >> 14;
    t_fine = var1 + var2;
    bmp280_data->compensated_T = (t_fine * 5 + 128) >> 8;

    int64_t var1P, var2P, p;

    var1P = ((int64_t)t_fine) - 128000;
    var2P = var1P * var1P * (int64_t)bmp280_data->bmp280_NVS.dig_P6;
    var2P = var2P + ((var1P*(int64_t)bmp280_data->bmp280_NVS.dig_P5)<<17);
    var2P = var2P + (((int64_t)bmp280_data->bmp280_NVS.dig_P4)<<35);
    var1P = ((var1P * var1P * (int64_t)bmp280_data->bmp280_NVS.dig_P3)>>8) + ((var1P * (int64_t)bmp280_data->bmp280_NVS.dig_P2)<<12);
    var1P = (((((int64_t)1)<<47)+var1P))*((int64_t)bmp280_data->bmp280_NVS.dig_P1)>>33;
    
    if (var1P == 0){
        bmp280_data->compensated_P = 0; // avoid exception caused by division by zero
        return ESP_ERR_INVALID_ARG;
    }
    else{
        p = 1048576-bmp280_data->adc_P;
        p = (((p<<31)-var2P)*3125)/var1P;
        var1P = (((int64_t)bmp280_data->bmp280_NVS.dig_P9) * (p>>13) * (p>>13)) >> 25;
        var2P = (((int64_t)bmp280_data->bmp280_NVS.dig_P8) * p) >> 19;
        bmp280_data->compensated_P = ((p + var1P + var2P) >> 8) + (((int64_t)bmp280_data->bmp280_NVS.dig_P7)<<4);
        return ESP_OK;
    }
}


void app_main(void)
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    
    //Bus configuration and init
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    //Check for sensor availability
    for(;;){
        if(i2c_master_probe(bus_handle, 0x76, 100) == ESP_OK){
            ESP_LOGI("BMP280", "BMP280 successfully probed at address 0x76");
            ESP_LOGE("BMP280", "The code is setting up the device on the 0x77 address. Modify the setup.");
            break;
        }
        if(i2c_master_probe(bus_handle, 0x77, 100) == ESP_OK){
            ESP_LOGI("BMP280", "BMP280 successfully probed at address 0x77");
            break;
        }
        else
            ESP_LOGI("BMP280", "BMP280 not available on the bus");

        vTaskDelay(pdMS_TO_TICKS(500));
    }
    
    //Device setup on the I2C bus 
    //My module has the 0x77 address, change if needed

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMP280_ADDRESS,
        .scl_speed_hz = I2C_FREQ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));

    ESP_LOGI("BMP280", "BMP280 initialized successfully");
    vTaskDelay(pdMS_TO_TICKS(500));
    

    uint8_t cmd[2];
    uint8_t buff[24];
    bmp280_NVS_t bmp280_NVS;
    bmp280_data_t bmp280_data;

    //Send a soft reset command to the device
    cmd[0] = 0xE0;  //reset register
    cmd[1] = 0xB6;  //reset cmd    
    i2c_master_transmit(dev_handle,cmd,2,100);
    
    // Wait for the NVS data to be ready, then loads it in memory

    cmd[0] = 0xF3;  //address of status register, to read if the sensor is still loading NVS data

    //When the sensor is still loading the data wait, else go on.
    // Done by checking the bit 0 (LSB) of register 0xF3 ("im_update")
    do{
        printf("still waiting for NVS. \n");
        vTaskDelay(pdMS_TO_TICKS(100));
        i2c_master_transmit_receive(dev_handle,cmd,1,buff,1,100);
    }
    while((buff[0] & 0b00000001) != 0); // 

    //Set the beginning of NVS, read it all (24 bytes)
    cmd[0]=0x88;
    i2c_master_transmit_receive(dev_handle,cmd,1,buff,24,100);

    bmp280_NVS.dig_T1 = (uint16_t)((buff[1] << 8) | buff[0]);
    bmp280_NVS.dig_T2 = (int16_t)((buff[3] << 8)  | buff[2]);
    bmp280_NVS.dig_T3 = (int16_t)((buff[5] << 8)  | buff[4]);
    bmp280_NVS.dig_P1 = (uint16_t)((buff[7] << 8) | buff[6]);
    bmp280_NVS.dig_P2 = (int16_t)((buff[9] << 8)  | buff[8]);
    bmp280_NVS.dig_P3 = (int16_t)((buff[11] << 8) | buff[10]);
    bmp280_NVS.dig_P4 = (int16_t)((buff[13] << 8) | buff[12]);
    bmp280_NVS.dig_P5 = (int16_t)((buff[15] << 8) | buff[14]);
    bmp280_NVS.dig_P6 = (int16_t)((buff[17] << 8) | buff[16]);
    bmp280_NVS.dig_P7 = (int16_t)((buff[19] << 8) | buff[18]);
    bmp280_NVS.dig_P8 = (int16_t)((buff[21] << 8) | buff[20]);
    bmp280_NVS.dig_P9 = (int16_t)((buff[23] << 8) | buff[22]);

    memcpy(&bmp280_data.bmp280_NVS,&bmp280_NVS,sizeof(bmp280_NVS));

    ESP_LOGI("BMP280","NVS data:");
    ESP_LOGI("BMP280","     dig_T1: %u", bmp280_data.bmp280_NVS.dig_T1);
    ESP_LOGI("BMP280","     dig_T2: %d", bmp280_data.bmp280_NVS.dig_T2);
    ESP_LOGI("BMP280","     dig_T3: %d", bmp280_data.bmp280_NVS.dig_T3);
    ESP_LOGI("BMP280","     dig_P1: %u", bmp280_data.bmp280_NVS.dig_P1);
    ESP_LOGI("BMP280","     dig_P2: %d", bmp280_data.bmp280_NVS.dig_P2);
    ESP_LOGI("BMP280","     dig_P3: %d", bmp280_data.bmp280_NVS.dig_P3);
    ESP_LOGI("BMP280","     dig_P4: %d", bmp280_data.bmp280_NVS.dig_P4);
    ESP_LOGI("BMP280","     dig_P5: %d", bmp280_data.bmp280_NVS.dig_P5);
    ESP_LOGI("BMP280","     dig_P6: %d", bmp280_data.bmp280_NVS.dig_P6);
    ESP_LOGI("BMP280","     dig_P7: %d", bmp280_data.bmp280_NVS.dig_P7);
    ESP_LOGI("BMP280","     dig_P8: %d", bmp280_data.bmp280_NVS.dig_P8);
    ESP_LOGI("BMP280","     dig_P9: %d", bmp280_data.bmp280_NVS.dig_P9);

    //Read chip ID
    cmd[0] = 0xD0;  
    i2c_master_transmit_receive(dev_handle,cmd,1,buff,1,100);
    if(buff[0] == 0x58)
        ESP_LOGI("BMP280","Chip ID: 0x%02X", buff[0]);
    else{
        ESP_LOGE("BMP280","ERROR! Expected chip ID: 0x58, actual chip ID: 0x%02X", buff[0]);
        ESP_LOGE("BMP280","Check connections before proceding further", buff[0]);
    }

    //  Device setup and sampling start

    // Bit organization: MSB 7 6 5 4 3 2 1 0 LSB
    // T_stby = 1000 = 0b101 (bits 5 to 7)
    // IIR = 16 = 0b111 (bits 2 to 4)
    // 3-wire SPI disabled = 0b0 (bit 0)
    cmd[0] = 0xF5;
    cmd[1] = 0b10111100;
    i2c_master_transmit(dev_handle,&cmd[0],2,100);

    //osrs_t = 2 = 0b010 (bits 5 to 7)
    //osrs_p = 16 = 0b111 (bits 2 to 4)
    //Normal Mode (continuos measurement) = 0b11 (bits 0 to 1)
    
    cmd[0] = 0xF4;
    cmd[1] = 0b01011111;
    i2c_master_transmit(dev_handle,&cmd[0],2,100);

    //check if the sensor is still completing the first reading
    cmd[0] = 0xF3;
    do{
        i2c_master_transmit_receive(dev_handle,cmd,1,buff,1,100);
    }while((buff[0] & 0b00001000) != 0);   //If true the device it's still reading (bit "measuring"), so wait and check again

    uint32_t counter = 0;
    uint32_t rolling_average_arr[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
    uint32_t rolling_average;

    for(;;)
    {
        //Read data 
        cmd[0] = 0xF7;
        i2c_master_transmit_receive(dev_handle,cmd,1,buff,6,100);
        bmp280_data.adc_P = ((int32_t)buff[0] << 12) | ((int32_t)buff[1] << 4) | ((int32_t)buff[2] >> 4);
        bmp280_data.adc_T = ((int32_t)buff[3] << 12) | ((int32_t)buff[4] << 4) | ((int32_t)buff[5] >> 4);
        
        //Passes the raw readings to the compensating function.
        //The resulting corrected values are available in  bmp280.compensated_P and bmp280.compensated_T
        bmp280_compensate(&bmp280_data);

        counter++;
        if(counter > 15)
            counter = 0;

        rolling_average_arr[counter] = bmp280_data.compensated_P;

        rolling_average = 0;
        for(int i = 0;i<16;i++)
            rolling_average += rolling_average_arr[i];
        rolling_average /= 16;

        ESP_LOGI("BMP280","Pressure, Temperature:   %.2f Pa,    %.2f °C. Rolling avg P: %.2f Pa",(float)bmp280_data.compensated_P/256,(float)bmp280_data.compensated_T/100,(float)rolling_average/256);
        //ESP_LOGI("BMP280","Temperature: %.2f °C",(float)compensated_temperature/100);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
