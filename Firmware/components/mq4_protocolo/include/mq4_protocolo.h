/*
 * mq4_protocolo.h - Protocolo del enlace entre el control remoto y el MQ4.
 *
 * Lo comparten los dos proyectos (MQ4_Control y MQ4_Vehiculo). Cualquier cambio aqui
 * se aplica a los dos lados a la vez, asi que no pueden quedar desincronizados.
 *
 * El enlace puede ir por uno de dos medios, elegido con MQ4_ENLACE (mas abajo):
 *
 *   MQ4_ENLACE_RF433   Modulo de radio de 433 MHz: transmisor FS1000A en el control
 *                      y receptor en el conector J5 de la placa (GPIO8).
 *   MQ4_ENLACE_ESPNOW  ESP-NOW: la radio Wi-Fi integrada de los dos ESP32-C3, sin
 *                      modulo externo. La trama viaja como un paquete de difusion.
 *
 * En los dos casos la trama de datos es la misma (5 bytes, descrita abajo).
 *
 * Formato en el aire con RF433 - OOK (encendido/apagado de la portadora),
 * codificada por ancho de pulso:
 *
 *   Preambulo : 8 pulsos de 500 us en alto + 500 us en bajo (estabiliza el AGC del receptor)
 *   Sincronia : el ultimo bajo del preambulo se alarga a 4000 us
 *   Bit 0     : 300 us en alto + 900 us en bajo
 *   Bit 1     : 900 us en alto + 300 us en bajo
 *   Datos     : 5 bytes = 40 bits, el bit mas significativo primero
 *
 *   Byte 0  ID del control (MQ4_ID). El vehiculo descarta tramas con otro ID.
 *   Byte 1  Acelerador, int8 de -100 (atras) a +100 (adelante)
 *   Byte 2  Direccion,  int8 de -100 (izquierda) a +100 (derecha)
 *   Byte 3  Botones: bit0 luces, bit1 claxon, bit2 freno
 *   Byte 4  CRC-8 (polinomio 0x07) de los bytes 0 a 3
 *
 * Con RF433 una trama dura unos 62 ms; con ESP-NOW, menos de 1 ms. En los dos casos el
 * control la repite cada ~80 ms (unas 12 por segundo).
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------- seleccion del enlace */
#define MQ4_ENLACE_RF433    1
#define MQ4_ENLACE_ESPNOW   2

/* Elegir aqui el medio. Se compila igual en el control y en el vehiculo. */
#define MQ4_ENLACE          MQ4_ENLACE_ESPNOW

/* Canal Wi-Fi para ESP-NOW (1 a 13). Los dos equipos deben usar el mismo. */
#define MQ4_CANAL_ESPNOW    1

#define MQ4_ID              0xA7    /* cambiarlo si hay otro MQ4 en la misma aula */
#define MQ4_TRAMA_BYTES     5
#define MQ4_TRAMA_BITS      (MQ4_TRAMA_BYTES * 8)

#define MQ4_BTN_LUCES       (1u << 0)
#define MQ4_BTN_CLAXON      (1u << 1)
#define MQ4_BTN_FRENO       (1u << 2)

/* Tiempos de emision, en microsegundos */
#define MQ4_T_PREAMBULO_US  500
#define MQ4_N_PREAMBULO     8
#define MQ4_T_SYNC_BAJO_US  4000
#define MQ4_T_CORTO_US      300
#define MQ4_T_LARGO_US      900

/* Ventanas de aceptacion en el receptor (holgadas: el receptor deforma los pulsos) */
#define MQ4_SYNC_MIN_US     3000
#define MQ4_SYNC_MAX_US     6000
#define MQ4_CORTO_MIN_US    120
#define MQ4_CORTO_MAX_US    600
#define MQ4_LARGO_MIN_US    601
#define MQ4_LARGO_MAX_US    1300

typedef struct {
    int8_t  acelerador;   /* -100 .. 100 */
    int8_t  direccion;    /* -100 .. 100 */
    uint8_t botones;      /* MQ4_BTN_* */
} mq4_comando_t;

static inline uint8_t mq4_crc8(const uint8_t *d, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* Arma la trama de 5 bytes a partir de un comando */
static inline void mq4_empaquetar(const mq4_comando_t *c, uint8_t t[MQ4_TRAMA_BYTES])
{
    t[0] = MQ4_ID;
    t[1] = (uint8_t)c->acelerador;
    t[2] = (uint8_t)c->direccion;
    t[3] = c->botones;
    t[4] = mq4_crc8(t, 4);
}

/* Devuelve 1 si la trama es valida (ID y CRC correctos) y llena el comando */
static inline int mq4_desempaquetar(const uint8_t t[MQ4_TRAMA_BYTES], mq4_comando_t *c)
{
    if (t[0] != MQ4_ID) return 0;
    if (mq4_crc8(t, 4) != t[4]) return 0;
    int8_t a = (int8_t)t[1], d = (int8_t)t[2];
    if (a < -100 || a > 100 || d < -100 || d > 100) return 0;
    c->acelerador = a;
    c->direccion  = d;
    c->botones    = t[3];
    return 1;
}

#ifdef __cplusplus
}
#endif
