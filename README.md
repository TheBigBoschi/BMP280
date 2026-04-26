| Supported Targets | ESP32 | ESP32-C2 | ESP32-C3 | ESP32-C5 | ESP32-C6 | ESP32-C61 | ESP32-H2 | ESP32-H21 | ESP32-P4 | ESP32-S2 | ESP32-S3 |
| ----------------- | ----- | -------- | -------- | -------- | -------- | --------- | -------- | --------- | -------- | -------- | -------- |

# Basic BMP280 I2C Example

## Overview

This example demonstrates basic usage of BMP280 with the new I2C driver by setting up and reading from the sensor. 

## Hardware Required

* ESP32
* BMP280

#### Pin Assignment

By default pin 23 is used for SDA and pin 22 for SCL, you can change these by modifying line 10 and 11 in "bmp280 example.c".

There's no need to add external pull-up resistors for SDA/SCL pin, because the driver will enable the internal pull-up resistors.
In case of random readings try adding pull up resistor with a value between 1K and 10K ohms. 
## Note

It's not possible to write multiple registers in a single transaction, according to the BMP280 datasheet (section 5.2.1). Each register must be written individually, there is no auto-increment during write operations.

However, you can read multiple registers in a single operation, in read mode the device automatically increments the register address after each byte read.

## Example Output

```bash
I (289) main_task: Started on CPU0
I (299) main_task: Calling app_main()
I (299) BMP280: BMP280 successfully probed at address 0x77
I (299) BMP280: BMP280 initialized successfully
still waiting for NVS. 
I (899) BMP280: NVS data:
I (899) BMP280:      dig_T1: 27687
I (899) BMP280:      dig_T2: 26101
I (899) BMP280:      dig_T3: 50
I (899) BMP280:      dig_P1: 38999
I (899) BMP280:      dig_P2: -10397
I (909) BMP280:      dig_P3: 3024
I (909) BMP280:      dig_P4: 8011
I (909) BMP280:      dig_P5: -185
I (909) BMP280:      dig_P6: -7
I (919) BMP280:      dig_P7: 15500
I (919) BMP280:      dig_P8: -14600
I (919) BMP280:      dig_P9: 6000
I (929) BMP280: Chip ID: 0x58
I (969) BMP280: Pressure, Temperature:   98950.78 Pa,    20.95 °C. Rolling avg P: 6184.42 Pa
I (2969) BMP280: Pressure, Temperature:   98952.16 Pa,    20.95 °C. Rolling avg P: 12368.93 Pa
I (4969) BMP280: Pressure, Temperature:   98953.54 Pa,    20.96 °C. Rolling avg P: 18553.53 Pa

...

I (46969) BMP280: Pressure, Temperature:   98963.71 Pa,    20.98 °C. Rolling avg P: 98962.55 Pa
I (48969) BMP280: Pressure, Temperature:   98963.39 Pa,    20.98 °C. Rolling avg P: 98962.80 Pa
I (50969) BMP280: Pressure, Temperature:   98963.07 Pa,    20.98 °C. Rolling avg P: 98962.98 Pa
I (52969) BMP280: Pressure, Temperature:   98962.75 Pa,    20.98 °C. Rolling avg P: 98963.11 Pa
```

The last variable printed is a rolling average having a depth of 16 samples. it takes around 30s (16 samples) to fill the queue with all the values and get a proper reading.
