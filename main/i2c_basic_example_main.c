#include <stdio.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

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
// Code straight from Bosch. Since t_fine is shared and depends on compensate_T (and i just need the pressure)
// I may just merge togheter the two methods, losing the use of a global variable in the process.

int32_t t_fine;

// Returns temperature in DegC, resolution is 0.01 DegC. Output value of “5123” equals 51.23 DegC.
// t_fine carries fine temperature as global value
int32_t bmp280_compensate_T_int32(int32_t adc_T, bmp280_NVS_t *bmp280_NVS)
{
    int32_t var1, var2, T;

    var1 = ((((adc_T>>3) - ((int32_t)bmp280_NVS->dig_T1<<1))) * ((int32_t)bmp280_NVS->dig_T2)) >> 11;
    var2 = (((((adc_T>>4) - ((int32_t)bmp280_NVS->dig_T1)) * ((adc_T>>4) - ((int32_t)bmp280_NVS->dig_T1)))>> 12) * ((int32_t)bmp280_NVS->dig_T3)) >> 14;
    t_fine = var1 + var2;
    T = (t_fine * 5 + 128) >> 8;
    return T;
}

// Returns pressure in Pa as unsigned 32 bit integer in Q24.8 format (24 integer bits and 8 fractional bits).
// Output value of “24674867” represents 24674867/256 = 96386.2 Pa = 963.862 hPa
uint32_t bmp280_compensate_P_int64(int32_t adc_P, bmp280_NVS_t *bmp280_NVS)
{
    int64_t var1, var2, p;

    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)bmp280_NVS->dig_P6;
    var2 = var2 + ((var1*(int64_t)bmp280_NVS->dig_P5)<<17);
    var2 = var2 + (((int64_t)bmp280_NVS->dig_P4)<<35);
    var1 = ((var1 * var1 * (int64_t)bmp280_NVS->dig_P3)>>8) + ((var1 * (int64_t)bmp280_NVS->dig_P2)<<12);
    var1 = (((((int64_t)1)<<47)+var1))*((int64_t)bmp280_NVS->dig_P1)>>33;
    
    if (var1 == 0)
        return 0; // avoid exception caused by division by zero

    p = 1048576-adc_P;
    p = (((p<<31)-var2)*3125)/var1;
    var1 = (((int64_t)bmp280_NVS->dig_P9) * (p>>13) * (p>>13)) >> 25;
    var2 = (((int64_t)bmp280_NVS->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)bmp280_NVS->dig_P7)<<4);
    return (uint32_t)p;
}


void app_main(void)
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_NUM_23,
        .scl_io_num = GPIO_NUM_22,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x77,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));

    ESP_LOGI("BMP280", "I2C initialized successfully");
    vTaskDelay(pdMS_TO_TICKS(500));

    if(i2c_master_probe(bus_handle, 0x77, 100) == ESP_OK)
        printf("ok 0x77 \n");

    vTaskDelay(pdMS_TO_TICKS(1000));
    

    uint8_t cmd[2];
    uint8_t data[6];
    uint8_t buff[24];
    bmp280_NVS_t bmp280_NVS;

    cmd[0] = 0xE0;  //reset register
    cmd[1] = 0xB6;  //reset cmd    
    i2c_master_transmit(dev_handle,cmd,2,100);
    
    cmd[0] = 0xF3;  //address of status register, to read if the sensor is still loading NVS data

    //When the sensor is still loading the data wait, else go on
    do{
        vTaskDelay(pdMS_TO_TICKS(100));
        printf("still waiting for NVS... \n");
        i2c_master_transmit_receive(dev_handle,cmd,1,buff,1,100);
    }
    while(buff[0] == pdTRUE);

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

    ESP_LOGI("BMP280","NVS data:");
    ESP_LOGI("BMP280","     dig_T1: %u", bmp280_NVS.dig_T1);
    ESP_LOGI("BMP280","     dig_T2: %d", bmp280_NVS.dig_T2);
    ESP_LOGI("BMP280","     dig_T3: %d", bmp280_NVS.dig_T3);
    ESP_LOGI("BMP280","     dig_P1: %u", bmp280_NVS.dig_P1);
    ESP_LOGI("BMP280","     dig_P2: %d", bmp280_NVS.dig_P2);
    ESP_LOGI("BMP280","     dig_P3: %d", bmp280_NVS.dig_P3);
    ESP_LOGI("BMP280","     dig_P4: %d", bmp280_NVS.dig_P4);
    ESP_LOGI("BMP280","     dig_P5: %d", bmp280_NVS.dig_P5);
    ESP_LOGI("BMP280","     dig_P6: %d", bmp280_NVS.dig_P6);
    ESP_LOGI("BMP280","     dig_P7: %d", bmp280_NVS.dig_P7);
    ESP_LOGI("BMP280","     dig_P8: %d", bmp280_NVS.dig_P8);
    ESP_LOGI("BMP280","     dig_P9: %d", bmp280_NVS.dig_P9);

    //Read chip ID (0x58)
    cmd[0] = 0xD0;  
    i2c_master_transmit_receive(dev_handle,cmd,1,buff,1,100);
    ESP_LOGI("BMP280","Chip ID: %02X", buff[0]);

    uint32_t counter = 0;
    uint32_t rolling_average_arr[16];
    uint32_t rolling_average;

    for(;;)
    {

        //  Device setup and sampling start
        data[0] = 0xF4;
        data[2] = 0xF5;
        
        //  Weather monitoring use case: osrs_p = x1, osrs_t = x1, IIR = Off, Idd = 0.14uA 
        //                              1/60hz, noise= 26cm RMS, forced mode (single shot)
        //reg 0xF4  (MSB)     osrs_t[2:0] | osrs_p[2:0] |   mode [1:0]  (LSB)
        //                      = 001     |       001   |       01
        //reg 0xF5  (MSB)     t_sb[2:0]   | filter[2:0] |   reserved[0] |   spi3w_en[0]  (LSB)
        //                      = 111     |     000     |       0       |       0
        
        //data[1] = 0b00100101;
        //data[3] = 0b11100000;

        //osrs_t = 2 
        //osrs_p = 16 
        //IIR = 16
        //T_stby = 4000
        //Forced Mode (single shot)
        data[1] = 0b010111;
        data[3] = 0b11100000;
        i2c_master_transmit(dev_handle,&data[2],2,100);
        i2c_master_transmit(dev_handle,&data[0],2,100); //This one starts the reading.
        
        cmd[0] = 0xF3;
        do{
            i2c_master_transmit_receive(dev_handle,cmd,1,data,1,100);
        }while(data[0] == pdTRUE);   //If data == True then the device it's still reading

        cmd[0] = 0xF7;
        i2c_master_transmit_receive(dev_handle,cmd,1,data,6,100);

        // I compose the data ina suitable 20bit format, ready to be received by the functions provided by bosch
        int32_t adc_P = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | ((int32_t)data[2] >> 4);
        int32_t adc_T = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | ((int32_t)data[5] >> 4);

        int32_t compensated_temperature = bmp280_compensate_T_int32(adc_T,&bmp280_NVS);
        uint32_t compensated_pressure = bmp280_compensate_P_int64(adc_P, &bmp280_NVS);

        counter++;
        if(counter > 15)
            counter = 0;

        rolling_average_arr[counter] = compensated_pressure;

        rolling_average = 0;
        for(int i =0;i<16;i++)
            rolling_average += rolling_average_arr[i];
        rolling_average /= 16;

        ESP_LOGI("BMP280","Pressure, Temperature:   %.2f Pa,    %.2f °C. Avg P: %.2f Pa",(float)compensated_pressure/256,(float)compensated_temperature/100,(float)rolling_average/256);
        //ESP_LOGI("BMP280","Temperature: %.2f °C",(float)compensated_temperature/100);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
    

}
