#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/spi_master.h"

#define TAG "BME280"

#define PIN_NUM_MOSI 11
#define PIN_NUM_MISO 13
#define PIN_NUM_CLK  12
#define PIN_NUM_CS   10

static spi_device_handle_t bme280_spi;

static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static uint8_t  dig_H1, dig_H3;
static int16_t  dig_H2, dig_H4, dig_H5;
static int8_t   dig_H6;

static int32_t t_fine;

static uint64_t last_update = 0;


void display_update(char *text)
{
    printf("DISPLAY: %s\n", text);
}

static esp_err_t bme280_write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { reg & 0x7F, value };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx
    };

    return spi_device_transmit(bme280_spi, &t);
}

static esp_err_t bme280_read(uint8_t reg, uint8_t *data, size_t len)
{
    uint8_t tx[len + 1];
    uint8_t rx[len + 1];

    tx[0] = reg | 0x80;
    memset(&tx[1], 0xFF, len);

    spi_transaction_t t = {
        .length = (len + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx
    };

    esp_err_t ret = spi_device_transmit(bme280_spi, &t);

    if (ret == ESP_OK)
        memcpy(data, &rx[1], len);

    return ret;
}

static void bme280_read_calibration(void)
{
    uint8_t buf1[26];
    uint8_t buf2[7];

    bme280_read(0x88, buf1, 26);
    bme280_read(0xE1, buf2, 7);

    dig_T1 = (buf1[1] << 8) | buf1[0];
    dig_T2 = (buf1[3] << 8) | buf1[2];
    dig_T3 = (buf1[5] << 8) | buf1[4];

    dig_P1 = (buf1[7] << 8) | buf1[6];
    dig_P2 = (buf1[9] << 8) | buf1[8];
    dig_P3 = (buf1[11] << 8) | buf1[10];
    dig_P4 = (buf1[13] << 8) | buf1[12];
    dig_P5 = (buf1[15] << 8) | buf1[14];
    dig_P6 = (buf1[17] << 8) | buf1[16];
    dig_P7 = (buf1[19] << 8) | buf1[18];
    dig_P8 = (buf1[21] << 8) | buf1[20];
    dig_P9 = (buf1[23] << 8) | buf1[22];

    dig_H1 = buf1[25];
    dig_H2 = (buf2[1] << 8) | buf2[0];
    dig_H3 = buf2[2];
    dig_H4 = (buf2[3] << 4) | (buf2[4] & 0x0F);
    dig_H5 = (buf2[5] << 4) | (buf2[4] >> 4);
    dig_H6 = (int8_t)buf2[6];
}

static float compensate_temperature(int32_t adc_T)
{
    float var1 = (((float)adc_T)/16384.0 - ((float)dig_T1)/1024.0) * dig_T2;
    float var2 = ((((float)adc_T)/131072.0 - ((float)dig_T1)/8192.0) *
                 (((float)adc_T)/131072.0 - ((float)dig_T1)/8192.0)) * dig_T3;

    t_fine = (int32_t)(var1 + var2);
    return (var1 + var2) / 5120.0;
}

static float compensate_pressure(int32_t adc_P)
{
    float var1 = ((float)t_fine/2.0) - 64000.0;
    float var2 = var1 * var1 * dig_P6 / 32768.0;

    var2 = var2 + var1 * dig_P5 * 2.0;
    var2 = (var2/4.0) + (dig_P4 * 65536.0);

    var1 = (dig_P3 * var1 * var1 / 524288.0 + dig_P2 * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * dig_P1;

    if (var1 == 0)
        return 0;

    float p = 1048576.0 - adc_P;
    p = (p - var2/4096.0) * 6250.0 / var1;

    var1 = dig_P9 * p * p / 2147483648.0;
    var2 = p * dig_P8 / 32768.0;

    return (p + (var1 + var2 + dig_P7) / 16.0) / 100.0;
}

static float compensate_humidity(int32_t adc_H)
{
    float h = t_fine - 76800.0;

    h = (adc_H - (dig_H4 * 64.0 + dig_H5 / 16384.0 * h)) *
        (dig_H2 / 65536.0 *
        (1.0 + dig_H6 / 67108864.0 * h *
        (1.0 + dig_H3 / 67108864.0 * h)));

    h = h * (1.0 - dig_H1 * h / 524288.0);

    if (h > 100) h = 100;
    if (h < 0) h = 0;

    return h;
}

void app_main(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1
    };

    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1000000,
        .mode = 0,
        .spics_io_num = PIN_NUM_CS,
        .queue_size = 1
    };

    spi_bus_add_device(SPI2_HOST, &devcfg, &bme280_spi);

    uint8_t chip_id;

    bme280_read(0xD0, &chip_id, 1);

    ESP_LOGI(TAG, "Chip ID: 0x%02X", chip_id);

    bme280_write(0xE0, 0xB6);

    vTaskDelay(pdMS_TO_TICKS(10));

    bme280_write(0xF2, 0x01);
    bme280_write(0xF4, 0x27);
    bme280_write(0xF5, 0xA0);

    bme280_read_calibration();

    while (1)
    {
        uint64_t now = esp_timer_get_time() / 1000;

        if (now - last_update >= 1000)
        {
            last_update = now;

            uint8_t raw[8];
            bme280_read(0xF7, raw, 8);

            int32_t adc_P = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4);
            int32_t adc_T = (raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4);
            int32_t adc_H = (raw[6] << 8)  | raw[7];

            float temp  = compensate_temperature(adc_T);
            float press = compensate_pressure(adc_P);
            float hum   = compensate_humidity(adc_H);

            char text[64];

            snprintf(text, sizeof(text),
                     "T: %.1fC RH: %.1f%% P: %.0f hPa",
                     temp, hum, press);

            display_update(text);

            ESP_LOGI(TAG, "%s", text);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}