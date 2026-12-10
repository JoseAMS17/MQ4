/*
 * MQ4_Vehiculo - Firmware del carrito MQ4 (placa con ESP32-C3-WROOM-02).
 * Framework: ESP-IDF v6 (extension Espressif IDF de VS Code).
 *
 * Que hace:
 *   - Recibe las tramas del control por uno de dos enlaces, elegido con MQ4_ENLACE en
 *     mq4_protocolo.h: el receptor de 433 MHz (J5 -> GPIO8) o ESP-NOW (radio Wi-Fi
 *     integrada del ESP32-C3, sin modulo externo).
 *   - Mueve los cuatro motores con los DRV8871: dos canales, izquierdo y derecho,
 *     con PWM de 20 kHz y 10 bits. Los motores son de 3 V y la bateria de 4 x 18650
 *     (14,8 V), asi que el PWM se limita a ~18 % para no pasar de 3 V en el motor.
 *   - Si deja de recibir tramas validas durante 500 ms, para los motores y no vuelve
 *     a arrancar hasta que el control mande la palanca al centro (RF-07).
 *   - Gobierna los cuatro LED WS2812D (GPIO7), el buzzer (GPIO4) y el HC-SR04
 *     (Trig GPIO6, Echo GPIO5), que frena el avance si hay un obstaculo cerca.
 *
 * Asignacion de pines: la misma de la tabla del apartado 1 del manual.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#include "mq4_protocolo.h"

#if MQ4_ENLACE == MQ4_ENLACE_ESPNOW
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#endif

static const char *TAG = "MQ4";

/* ------------------------------------------------------------------ pines */
#define PIN_IZQ_IN1   GPIO_NUM_3    /* motores izquierdos M1 y M3 (U3, U4) */
#define PIN_IZQ_IN2   GPIO_NUM_10
#define PIN_DER_IN1   GPIO_NUM_0    /* motores derechos M2 y M4 (U1, U2)   */
#define PIN_DER_IN2   GPIO_NUM_1
#define PIN_BUZZER    GPIO_NUM_4
#define PIN_ECHO      GPIO_NUM_5
#define PIN_TRIG      GPIO_NUM_6
#define PIN_RGB       GPIO_NUM_7
#define PIN_RF        GPIO_NUM_8

/* ------------------------------------------------------------- parametros */
#define PWM_FREQ_HZ        20000   /* RF-03: fuera del rango audible            */
#define PWM_BITS           LEDC_TIMER_10_BIT
#define PWM_MAX            1023
/* Motores de 3 V alimentados con la bateria de 4 x 18650 en serie (hasta 16,8 V):
 * el PWM se limita para que la tension media en el motor no pase de MOTOR_MV.
 * Con la bateria llena el maximo queda en 3000 / 16800 = 18 % de ciclo de trabajo.
 * No subir MOTOR_MV por encima de la tension nominal del motor: se calienta y se quema. */
#define MOTOR_MV           3000    /* tension nominal de los motores            */
#define BATERIA_MAX_MV     16800   /* 4 celdas de 4,2 V con la carga llena      */
#define DUTY_MAX           ((uint32_t)PWM_MAX * MOTOR_MV / BATERIA_MAX_MV)  /* 182 */
#define DUTY_MIN           (DUTY_MAX / 3)  /* ~1 V: lo justo para que arranque  */
#define ZONA_MUERTA        8       /* |comando| menor que esto se toma como 0  */

#define PERIODO_CONTROL_MS 20      /* lazo de control a 50 Hz                  */
#define FAILSAFE_MS        500     /* RF-07                                    */
#define REARME_UMBRAL      10      /* palanca "al centro" para volver a armar  */

#define BUZZER_HZ          2000    /* resonancia del buzzer                    */

#define USAR_ULTRASONICO   1       /* 0 para ignorar el HC-SR04                */
#define DIST_FRENO_CM      15.0f   /* por debajo de esto no se deja avanzar    */

/* Orden de los LED en la cadena WS2812D (DIN -> LED1 -> LED2 -> LED3 -> LED4).
 * Ajustar si en el montaje quedan en otro orden. */
#define LED_DEL_IZQ        0
#define LED_DEL_DER        1
#define LED_TRA_IZQ        2
#define LED_TRA_DER        3
#define N_LEDS             4

/* ------------------------------------------------------------ LEDC (PWM) */
enum { CH_IZQ_IN1 = 0, CH_IZQ_IN2, CH_DER_IN1, CH_DER_IN2, CH_BUZZER };

static void pwm_canal(ledc_channel_t ch, gpio_num_t pin, ledc_timer_t timer)
{
    ledc_channel_config_t c = {};
    c.gpio_num   = pin;
    c.speed_mode = LEDC_LOW_SPEED_MODE;
    c.channel    = ch;
    c.timer_sel  = timer;
    c.duty       = 0;
    c.hpoint     = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

static void pwm_iniciar(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = LEDC_LOW_SPEED_MODE;
    t.duty_resolution = PWM_BITS;
    t.timer_num       = LEDC_TIMER_0;
    t.freq_hz         = PWM_FREQ_HZ;
    t.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    t.timer_num = LEDC_TIMER_1;            /* timer aparte para el buzzer */
    t.freq_hz   = BUZZER_HZ;
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    pwm_canal((ledc_channel_t)CH_IZQ_IN1, PIN_IZQ_IN1, LEDC_TIMER_0);
    pwm_canal((ledc_channel_t)CH_IZQ_IN2, PIN_IZQ_IN2, LEDC_TIMER_0);
    pwm_canal((ledc_channel_t)CH_DER_IN1, PIN_DER_IN1, LEDC_TIMER_0);
    pwm_canal((ledc_channel_t)CH_DER_IN2, PIN_DER_IN2, LEDC_TIMER_0);
    pwm_canal((ledc_channel_t)CH_BUZZER,  PIN_BUZZER,  LEDC_TIMER_1);
}

static void pwm_poner(int ch, uint32_t duty)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
}

/* --------------------------------------------------------------- motores */
/* Convierte -100..100 en el ciclo de trabajo de 10 bits, entre DUTY_MIN y DUTY_MAX.
 * Con la palanca a fondo los motores reciben, en promedio, MOTOR_MV como maximo. */
static uint32_t a_duty(int v)
{
    v = abs(v);
    if (v < ZONA_MUERTA) return 0;
    if (v > 100) v = 100;
    return (uint32_t)(DUTY_MIN + (v * (DUTY_MAX - DUTY_MIN)) / 100);
}

/* Un lado del carro (dos DRV8871 en paralelo). Tabla de verdad del apartado 2.1:
 *   adelante: IN1 = PWM, IN2 = 0     atras: IN1 = 0, IN2 = PWM
 *   reposo  : IN1 = IN2 = 0           freno: IN1 = IN2 = 1 */
static void lado(int ch_in1, int ch_in2, int velocidad, bool freno)
{
    if (freno) {
        pwm_poner(ch_in1, PWM_MAX);
        pwm_poner(ch_in2, PWM_MAX);
        return;
    }
    uint32_t d = a_duty(velocidad);
    if (d == 0) {
        pwm_poner(ch_in1, 0);
        pwm_poner(ch_in2, 0);
    } else if (velocidad > 0) {
        pwm_poner(ch_in2, 0);
        pwm_poner(ch_in1, d);
    } else {
        pwm_poner(ch_in1, 0);
        pwm_poner(ch_in2, d);
    }
}

static int limitar(int v) { return v > 100 ? 100 : (v < -100 ? -100 : v); }

static int signo(int v) { return (v > 0) - (v < 0); }

/* --------------------------------------------------------- buzzer */
static void buzzer(bool on) { pwm_poner(CH_BUZZER, on ? PWM_MAX / 2 : 0); }

static void pitido(int ms)
{
    buzzer(true);
    vTaskDelay(pdMS_TO_TICKS(ms));
    buzzer(false);
}

/* ------------------------------------------------- LED WS2812D por RMT */
static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc  = NULL;
static uint8_t s_grb[N_LEDS * 3];

static void leds_iniciar(void)
{
    rmt_tx_channel_config_t tx = {};
    tx.gpio_num          = PIN_RGB;
    tx.clk_src           = RMT_CLK_SRC_DEFAULT;
    tx.resolution_hz     = 10 * 1000 * 1000;      /* 1 tick = 0.1 us */
    tx.mem_block_symbols = 48;
    tx.trans_queue_depth = 4;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx, &s_led_chan));

    rmt_bytes_encoder_config_t enc = {};
    enc.bit0.level0 = 1; enc.bit0.duration0 = 3;   /* T0H 0.3 us */
    enc.bit0.level1 = 0; enc.bit0.duration1 = 9;   /* T0L 0.9 us */
    enc.bit1.level0 = 1; enc.bit1.duration0 = 9;   /* T1H 0.9 us */
    enc.bit1.level1 = 0; enc.bit1.duration1 = 3;   /* T1L 0.3 us */
    enc.flags.msb_first = 1;
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&enc, &s_led_enc));
    ESP_ERROR_CHECK(rmt_enable(s_led_chan));
}

static void led_color(int i, uint8_t r, uint8_t g, uint8_t b)
{
    s_grb[i * 3 + 0] = g;      /* el WS2812D espera el orden G, R, B */
    s_grb[i * 3 + 1] = r;
    s_grb[i * 3 + 2] = b;
}

static void leds_mostrar(void)
{
    rmt_transmit_config_t cfg = {};
    cfg.loop_count = 0;
    rmt_transmit(s_led_chan, s_led_enc, s_grb, sizeof(s_grb), &cfg);
    rmt_tx_wait_all_done(s_led_chan, pdMS_TO_TICKS(10));
    esp_rom_delay_us(300);     /* pausa de reset > 280 us */
}

/* ------------------------------------------- enlace con el control remoto */
/* Las tramas recibidas, por RF433 o por ESP-NOW, llegan a esta cola */
static QueueHandle_t s_cola_enlace;

#if MQ4_ENLACE == MQ4_ENLACE_RF433
/* ---- Opcion 1: receptor de 433 MHz en J5 (GPIO8) */
typedef struct {
    int64_t ultimo_flanco;
    bool    recibiendo;
    int     n_bits;
    uint8_t buf[MQ4_TRAMA_BYTES];
} rf_estado_t;

static rf_estado_t s_rf = {};

/* Se ejecuta en cada flanco de GPIO8 y mide cuanto duro el nivel anterior. */
static void rf_isr(void *arg)
{
    int64_t ahora = esp_timer_get_time();
    uint32_t dur  = (uint32_t)(ahora - s_rf.ultimo_flanco);
    s_rf.ultimo_flanco = ahora;
    int nivel = gpio_get_level(PIN_RF);

    if (nivel == 1) {
        /* Flanco de subida: acaba de terminar un periodo en BAJO */
        if (dur >= MQ4_SYNC_MIN_US && dur <= MQ4_SYNC_MAX_US) {
            s_rf.recibiendo = true;          /* sincronia: empieza una trama */
            s_rf.n_bits = 0;
            memset(s_rf.buf, 0, sizeof(s_rf.buf));
        } else if (s_rf.recibiendo && (dur < MQ4_CORTO_MIN_US || dur > MQ4_LARGO_MAX_US)) {
            s_rf.recibiendo = false;         /* hueco fuera de rango: ruido */
        }
        return;
    }

    /* Flanco de bajada: acaba de terminar un periodo en ALTO = un bit */
    if (!s_rf.recibiendo) return;
    int bit;
    if (dur >= MQ4_CORTO_MIN_US && dur <= MQ4_CORTO_MAX_US)      bit = 0;
    else if (dur >= MQ4_LARGO_MIN_US && dur <= MQ4_LARGO_MAX_US) bit = 1;
    else { s_rf.recibiendo = false; return; }

    int i = s_rf.n_bits / 8;
    s_rf.buf[i] = (uint8_t)((s_rf.buf[i] << 1) | bit);
    if (++s_rf.n_bits == MQ4_TRAMA_BITS) {
        s_rf.recibiendo = false;
        BaseType_t despertar = pdFALSE;
        xQueueSendFromISR(s_cola_enlace, s_rf.buf, &despertar);
        if (despertar) portYIELD_FROM_ISR();
    }
}

static void enlace_iniciar(void)
{
    s_cola_enlace = xQueueCreate(4, MQ4_TRAMA_BYTES);

    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << PIN_RF;
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&io));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_RF, rf_isr, NULL));
    ESP_LOGI(TAG, "Enlace: receptor de 433 MHz en GPIO8");
}

#else
/* ---- Opcion 2: ESP-NOW con la radio Wi-Fi integrada (no usa el conector J5) */

/* Lo llama la tarea de Wi-Fi cada vez que llega un paquete ESP-NOW */
static void espnow_recibido(const esp_now_recv_info_t *info, const uint8_t *datos, int len)
{
    if (len != MQ4_TRAMA_BYTES) return;               /* no es una trama del MQ4 */
    xQueueSend(s_cola_enlace, datos, 0);
}

static void enlace_iniciar(void)
{
    s_cola_enlace = xQueueCreate(4, MQ4_TRAMA_BYTES);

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
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recibido));
    ESP_LOGI(TAG, "Enlace: ESP-NOW en el canal %d", MQ4_CANAL_ESPNOW);
}
#endif

/* ------------------------------------------------ HC-SR04 (ultrasonido) */
static volatile float s_distancia_cm = 999.0f;

static bool esperar_nivel(gpio_num_t pin, int nivel, int64_t timeout_us, int64_t *t)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(pin) != nivel) {
        if (esp_timer_get_time() - t0 > timeout_us) return false;
    }
    *t = esp_timer_get_time();
    return true;
}

static void tarea_ultrasonido(void *arg)
{
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << PIN_TRIG;
    io.mode = GPIO_MODE_OUTPUT;
    gpio_config(&io);
    io.pin_bit_mask = 1ULL << PIN_ECHO;
    io.mode = GPIO_MODE_INPUT;
    gpio_config(&io);
    gpio_set_level(PIN_TRIG, 0);

    for (;;) {
        gpio_set_level(PIN_TRIG, 1);
        esp_rom_delay_us(10);                 /* pulso de disparo de 10 us */
        gpio_set_level(PIN_TRIG, 0);

        int64_t t_sube, t_baja;
        if (esperar_nivel(PIN_ECHO, 1, 5000, &t_sube) &&
            esperar_nivel(PIN_ECHO, 0, 30000, &t_baja)) {
            s_distancia_cm = (float)(t_baja - t_sube) * 0.0343f / 2.0f;
        } else {
            s_distancia_cm = 999.0f;          /* sin eco: nada al frente */
        }
        vTaskDelay(pdMS_TO_TICKS(60));        /* el HC-SR04 pide >= 60 ms entre medidas */
    }
}

/* ------------------------------------------------------ lazo de control */
static void tarea_control(void *arg)
{
    mq4_comando_t cmd = {};
    int64_t ultima_trama_us = 0;
    bool hay_enlace = false;
    bool armado = false;
    int prev_izq = 0, prev_der = 0;
    uint32_t ciclo = 0;
    int aviso_ciclos = 0;

    TickType_t despertar = xTaskGetTickCount();
    for (;;) {
        /* 1. Leer todas las tramas que hayan llegado y quedarse con la ultima valida */
        uint8_t t[MQ4_TRAMA_BYTES];
        while (xQueueReceive(s_cola_enlace, t, 0) == pdTRUE) {
            mq4_comando_t c;
            if (mq4_desempaquetar(t, &c)) {
                cmd = c;
                ultima_trama_us = esp_timer_get_time();
            }
        }

        /* 2. Perdida de enlace (RF-07) */
        bool enlace = ultima_trama_us != 0 &&
                      (esp_timer_get_time() - ultima_trama_us) < (int64_t)FAILSAFE_MS * 1000;
        if (hay_enlace && !enlace) {
            ESP_LOGW(TAG, "Sin senal del control: motores detenidos");
            armado = false;
            aviso_ciclos = 300 / PERIODO_CONTROL_MS;
        }
        if (!hay_enlace && enlace) ESP_LOGI(TAG, "Senal del control recibida");
        hay_enlace = enlace;

        /* 3. Rearme: solo con la palanca al centro, nunca solo */
        if (enlace && !armado &&
            abs(cmd.acelerador) < REARME_UMBRAL && abs(cmd.direccion) < REARME_UMBRAL) {
            armado = true;
            ESP_LOGI(TAG, "Armado");
        }

        /* 4. Mezcla de acelerador y direccion (giro tipo tanque) */
        int izq = 0, der = 0;
        bool freno = false;
        if (enlace && armado) {
            freno = cmd.botones & MQ4_BTN_FRENO;
            izq = limitar(cmd.acelerador + cmd.direccion);
            der = limitar(cmd.acelerador - cmd.direccion);
#if USAR_ULTRASONICO
            if (s_distancia_cm < DIST_FRENO_CM) {   /* obstaculo: no dejar avanzar */
                if (izq > 0) izq = 0;
                if (der > 0) der = 0;
            }
#endif
        }

        /* 5. Inversion de sentido: pasar siempre por 0 durante un ciclo (20 ms) */
        int out_izq = (signo(izq) * signo(prev_izq) < 0) ? 0 : izq;
        int out_der = (signo(der) * signo(prev_der) < 0) ? 0 : der;
        lado(CH_IZQ_IN1, CH_IZQ_IN2, out_izq, freno);
        lado(CH_DER_IN1, CH_DER_IN2, out_der, freno);
        prev_izq = out_izq;
        prev_der = out_der;

        /* 6. Claxon, o el pitido de aviso de 300 ms al perder la senal */
        if (aviso_ciclos > 0) aviso_ciclos--;
        buzzer(aviso_ciclos > 0 || (enlace && (cmd.botones & MQ4_BTN_CLAXON)));

        /* 7. Luces, a 25 Hz */
        if (ciclo % 2 == 0) {
            bool parpadeo = (ciclo / 15) % 2;           /* ~1.7 Hz */
            for (int i = 0; i < N_LEDS; i++) led_color(i, 0, 0, 0);
            if (!enlace || !armado) {
                /* Sin senal o sin armar: todos en ambar intermitente */
                if (parpadeo) for (int i = 0; i < N_LEDS; i++) led_color(i, 80, 40, 0);
            } else {
                if (cmd.botones & MQ4_BTN_LUCES) {
                    led_color(LED_DEL_IZQ, 120, 120, 120);
                    led_color(LED_DEL_DER, 120, 120, 120);
                    led_color(LED_TRA_IZQ, 40, 0, 0);
                    led_color(LED_TRA_DER, 40, 0, 0);
                }
                if (freno || cmd.acelerador < -ZONA_MUERTA) {   /* freno o reversa */
                    led_color(LED_TRA_IZQ, 255, 0, 0);
                    led_color(LED_TRA_DER, 255, 0, 0);
                }
                if (parpadeo && cmd.direccion < -30) {          /* direccionales */
                    led_color(LED_DEL_IZQ, 255, 100, 0);
                    led_color(LED_TRA_IZQ, 255, 100, 0);
                }
                if (parpadeo && cmd.direccion > 30) {
                    led_color(LED_DEL_DER, 255, 100, 0);
                    led_color(LED_TRA_DER, 255, 100, 0);
                }
            }
            leds_mostrar();
        }

        ciclo++;
        vTaskDelayUntil(&despertar, pdMS_TO_TICKS(PERIODO_CONTROL_MS));
    }
}

/* ------------------------------------------------------------------ main */
extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "MQ4 - vehiculo, arrancando");
    pwm_iniciar();
    lado(CH_IZQ_IN1, CH_IZQ_IN2, 0, false);
    lado(CH_DER_IN1, CH_DER_IN2, 0, false);
    leds_iniciar();
    leds_mostrar();
    enlace_iniciar();

    pitido(80);                                /* listo */

#if USAR_ULTRASONICO
    xTaskCreate(tarea_ultrasonido, "ultrasonido", 3072, NULL, 3, NULL);
#endif
    xTaskCreate(tarea_control, "control", 4096, NULL, 5, NULL);
}
