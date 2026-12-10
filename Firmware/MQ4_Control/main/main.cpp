/*
 * MQ4_Control - Firmware del control remoto del MQ4.
 * Framework: ESP-IDF v6 (extension Espressif IDF de VS Code).
 *
 * Hardware del control:
 *   - Placa de desarrollo con ESP32-C3 (ESP32-C3-DevKitM-1 o similar).
 *   - Enlace, segun MQ4_ENLACE en mq4_protocolo.h:
 *       RF433 : transmisor OOK de 433 MHz (tipo FS1000A): DATA -> GPIO4, VCC -> 5 V, GND.
 *               Antena: cable rigido de 17.3 cm (un cuarto de onda a 433 MHz).
 *       ESPNOW: no lleva modulo; usa la radio Wi-Fi integrada del ESP32-C3.
 *   - Joystick analogico de dos ejes alimentado a 3.3 V:
 *       VRy (adelante/atras)   -> GPIO0 (ADC1 canal 0)
 *       VRx (izquierda/derecha) -> GPIO1 (ADC1 canal 1)
 *       SW (pulsador)           -> GPIO5  = claxon
 *   - Pulsador de luces -> GPIO6 (cada pulsacion las enciende o las apaga)
 *   - Pulsador de freno -> GPIO7 (freno activo mientras se mantiene)
 *   Los pulsadores van entre el pin y GND; se usan las resistencias de pull-up internas.
 *
 * Que hace: lee el joystick y los botones, arma la trama de mq4_protocolo.h y la
 * transmite unas 12 veces por segundo, por RMT (RF433) o como paquete ESP-NOW.
 */
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

#include "mq4_protocolo.h"

#if MQ4_ENLACE == MQ4_ENLACE_ESPNOW
#include <string.h>
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#endif

static const char *TAG = "MQ4_CTRL";

#define PIN_TX          GPIO_NUM_4
#define PIN_CLAXON      GPIO_NUM_5
#define PIN_LUCES       GPIO_NUM_6
#define PIN_FRENO       GPIO_NUM_7
#define ADC_ACELERADOR  ADC_CHANNEL_0     /* GPIO0 */
#define ADC_DIRECCION   ADC_CHANNEL_1     /* GPIO1 */

#define INVERTIR_ACELERADOR 0             /* poner a 1 si "adelante" sale negativo */
#define INVERTIR_DIRECCION  0             /* poner a 1 si "derecha" sale negativo  */
#define ZONA_MUERTA_ADC     120           /* cuentas alrededor del centro (de 4095) */
#define PERIODO_TX_MS       80

#if MQ4_ENLACE == MQ4_ENLACE_RF433
/* ------------------------------------------- Opcion 1: RMT -> FS1000A (433 MHz) */
static rmt_channel_handle_t s_tx = NULL;
static rmt_encoder_handle_t s_copia = NULL;

/* Preambulo + sincronia + 40 bits */
#define N_SIMBOLOS (MQ4_N_PREAMBULO + MQ4_TRAMA_BITS)
static rmt_symbol_word_t s_simbolos[N_SIMBOLOS];

static void simbolo(rmt_symbol_word_t *s, uint32_t alto_us, uint32_t bajo_us)
{
    s->level0 = 1; s->duration0 = alto_us;    /* resolucion de 1 MHz: 1 tick = 1 us */
    s->level1 = 0; s->duration1 = bajo_us;
}

static void tx_iniciar(void)
{
    rmt_tx_channel_config_t cfg = {};
    cfg.gpio_num          = PIN_TX;
    cfg.clk_src           = RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz     = 1000 * 1000;
    cfg.mem_block_symbols = 48;
    cfg.trans_queue_depth = 2;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&cfg, &s_tx));

    rmt_copy_encoder_config_t enc = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&enc, &s_copia));
    ESP_ERROR_CHECK(rmt_enable(s_tx));
}

static void tx_enviar(const uint8_t trama[MQ4_TRAMA_BYTES])
{
    int k = 0;
    for (int i = 0; i < MQ4_N_PREAMBULO - 1; i++)
        simbolo(&s_simbolos[k++], MQ4_T_PREAMBULO_US, MQ4_T_PREAMBULO_US);
    simbolo(&s_simbolos[k++], MQ4_T_PREAMBULO_US, MQ4_T_SYNC_BAJO_US);   /* sincronia */

    for (int b = 0; b < MQ4_TRAMA_BITS; b++) {
        int bit = (trama[b / 8] >> (7 - (b % 8))) & 1;                  /* MSB primero */
        if (bit) simbolo(&s_simbolos[k++], MQ4_T_LARGO_US, MQ4_T_CORTO_US);
        else     simbolo(&s_simbolos[k++], MQ4_T_CORTO_US, MQ4_T_LARGO_US);
    }

    rmt_transmit_config_t t = {};
    t.loop_count = 0;
    t.flags.eot_level = 0;              /* la portadora queda apagada al terminar */
    ESP_ERROR_CHECK(rmt_transmit(s_tx, s_copia, s_simbolos, sizeof(s_simbolos), &t));
    rmt_tx_wait_all_done(s_tx, pdMS_TO_TICKS(200));
}

#else
/* ------------------------------------- Opcion 2: ESP-NOW (radio Wi-Fi integrada) */
static const uint8_t DIFUSION[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static void tx_iniciar(void)
{
    /* El Wi-Fi necesita la memoria NVS inicializada */
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));     /* sin conectarse a ninguna red */
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(MQ4_CANAL_ESPNOW, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());

    /* Se envia en difusion: el vehiculo filtra por MQ4_ID y CRC */
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, DIFUSION, 6);
    peer.channel = MQ4_CANAL_ESPNOW;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    ESP_LOGI(TAG, "Enlace: ESP-NOW en el canal %d", MQ4_CANAL_ESPNOW);
}

static void tx_enviar(const uint8_t trama[MQ4_TRAMA_BYTES])
{
    esp_now_send(DIFUSION, trama, MQ4_TRAMA_BYTES);
}
#endif

/* ------------------------------------------------------------- joystick */
static adc_oneshot_unit_handle_t s_adc;
static int s_centro_acel = 2048, s_centro_dir = 2048;

static int leer_adc(adc_channel_t ch)
{
    int suma = 0, v;
    for (int i = 0; i < 4; i++) {
        adc_oneshot_read(s_adc, ch, &v);
        suma += v;
    }
    return suma / 4;
}

static void adc_iniciar(void)
{
    adc_oneshot_unit_init_cfg_t u = {};
    u.unit_id = ADC_UNIT_1;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &s_adc));

    adc_oneshot_chan_cfg_t c = {};
    c.atten    = ADC_ATTEN_DB_12;       /* rango completo de 0 a 3.3 V */
    c.bitwidth = ADC_BITWIDTH_12;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_ACELERADOR, &c));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_DIRECCION, &c));

    /* Calibracion del centro: el joystick debe estar suelto al encender */
    int a = 0, d = 0;
    for (int i = 0; i < 16; i++) {
        a += leer_adc(ADC_ACELERADOR);
        d += leer_adc(ADC_DIRECCION);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    s_centro_acel = a / 16;
    s_centro_dir  = d / 16;
    ESP_LOGI(TAG, "Centro del joystick: acel=%d dir=%d", s_centro_acel, s_centro_dir);
}

/* Lleva una lectura de 0..4095 a -100..100 tomando el centro calibrado como 0 */
static int8_t a_porcentaje(int v, int centro, bool invertir)
{
    int d = v - centro;
    int r;
    if (abs(d) < ZONA_MUERTA_ADC) r = 0;
    else if (d > 0) r = (d - ZONA_MUERTA_ADC) * 100 / (4095 - centro - ZONA_MUERTA_ADC);
    else            r = (d + ZONA_MUERTA_ADC) * 100 / (centro - ZONA_MUERTA_ADC);
    if (r > 100) r = 100;
    if (r < -100) r = -100;
    return (int8_t)(invertir ? -r : r);
}

/* ------------------------------------------------------------- botones */
static void botones_iniciar(void)
{
    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << PIN_CLAXON) | (1ULL << PIN_LUCES) | (1ULL << PIN_FRENO);
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io));
}

static bool pulsado(gpio_num_t pin) { return gpio_get_level(pin) == 0; }

/* ------------------------------------------------------------------ main */
extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "MQ4 - control remoto, arrancando");
    botones_iniciar();
    adc_iniciar();
    tx_iniciar();

    bool luces = false;
    bool luces_antes = false;
    TickType_t despertar = xTaskGetTickCount();

    for (;;) {
        /* El boton de luces cambia de estado en cada pulsacion (flanco) */
        bool l = pulsado(PIN_LUCES);
        if (l && !luces_antes) luces = !luces;
        luces_antes = l;

        mq4_comando_t c = {};
        c.acelerador = a_porcentaje(leer_adc(ADC_ACELERADOR), s_centro_acel, INVERTIR_ACELERADOR);
        c.direccion  = a_porcentaje(leer_adc(ADC_DIRECCION),  s_centro_dir,  INVERTIR_DIRECCION);
        c.botones    = (luces ? MQ4_BTN_LUCES : 0) |
                       (pulsado(PIN_CLAXON) ? MQ4_BTN_CLAXON : 0) |
                       (pulsado(PIN_FRENO)  ? MQ4_BTN_FRENO  : 0);

        uint8_t trama[MQ4_TRAMA_BYTES];
        mq4_empaquetar(&c, trama);
        tx_enviar(trama);

        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(PERIODO_TX_MS));
    }
}
