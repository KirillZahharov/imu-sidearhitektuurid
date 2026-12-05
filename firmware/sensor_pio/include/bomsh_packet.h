/*
 * bomsh_packet.h - andmepaketi kirjeldus (36 baiti, kõigil sidearhitektuuridel sama).
 *
 * Sama fail on andurimooduli ja vastuvõtja püsivaras.
 * Pythoni vaste: shared/bomsh_packet.py.
 */

#ifndef BOMSH_PACKET_H
#define BOMSH_PACKET_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOMSH_MAGIC          0xB0u
#define BOMSH_PACKET_SIZE    36u

/* Sidearhitektuuride numbrid (käsk "ch <N>") */
typedef enum {
    BOMSH_CH_USB            = 0,  /* ainult USB                    */
    BOMSH_CH_ESPNOW         = 1,
    BOMSH_CH_UDP            = 2,
    BOMSH_CH_TCP            = 3,
    BOMSH_CH_MQTT_Q0_LOCAL  = 4,  /* MQTT QoS 0                    */
    BOMSH_CH_MQTT_Q1_LOCAL  = 5,  /* MQTT QoS 1                    */
    BOMSH_CH_COUNT          = 6
} bomsh_channel_t;

/* Välja flags bitid */
#define BOMSH_FLAG_REPLAY       (1u << 0)  /* näit on taasesituse failist */
#define BOMSH_FLAG_USB_MIRROR   (1u << 4)  /* paketi USB-koopia           */

typedef struct __attribute__((packed)) {
    uint8_t  magic;        /*  0  alati BOMSH_MAGIC                          */
    uint8_t  sensor_id;    /*  1  anduri number (1 või 2)                    */
    uint8_t  channel_id;   /*  2  bomsh_channel_t                            */
    uint8_t  flags;        /*  3  BOMSH_FLAG_*                               */
    uint32_t packet_id;    /*  4  paketi number; USB- ja raadiokoopial sama  */
    uint32_t t_sample_us;  /*  8  näidu võtmise aeg (anduri kell, us)        */
    uint32_t t_tx_us;      /* 12  saatmise aeg (anduri kell, us)             */
    float    qi;           /* 16  kvaternioon                                */
    float    qj;           /* 20                                             */
    float    qk;           /* 24                                             */
    float    qr;           /* 28                                             */
    uint16_t battery_mv;   /* 32  aku pinge, mV                              */
    uint8_t  seq_ch;       /* 34  paketi numbri madalaim bait                */
    uint8_t  crc8;         /* 35  kontrollsumma baitidest 0-34               */
} bomsh_packet_t;

_Static_assert(sizeof(bomsh_packet_t) == BOMSH_PACKET_SIZE, "pakett peab olema 36 baiti");

/* CRC-8 (polünoom 0x07, algväärtus 0x00) */
static inline uint8_t bomsh_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* Lisab paketile algusmärgi ja kontrollsumma. */
static inline void bomsh_packet_finalize(bomsh_packet_t *p)
{
    p->magic = BOMSH_MAGIC;
    p->crc8  = bomsh_crc8((const uint8_t *)p, BOMSH_PACKET_SIZE - 1u);
}

#ifdef __cplusplus
}
#endif

#endif /* BOMSH_PACKET_H */
