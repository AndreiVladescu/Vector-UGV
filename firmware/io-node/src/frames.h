#ifndef FRAMES_H
#define FRAMES_H

#include <stdbool.h>
#include <stdint.h>

/* Framers for the three serial devices: each takes one byte at a time and says when a
   whole frame with a good checksum is in its buffer. The IO MCU passes the frames to the
   CM5 untouched; it only reads what it needs itself (CRSF link, GNSS position). */

/* CRSF from the ELRS receiver: sync 0xC8, length (type..CRC), type, payload, CRC-8 0xD5 */
#define CRSF_SYNC 0xC8
#define CRSF_RC_CHANNELS 0x16
#define CRSF_MAX 64

struct crsf {
    uint8_t buf[CRSF_MAX];
    int n;
    int keep; /* bytes after the frame just returned (found after a resync), kept for the next one */
    uint32_t bad;
};

bool crsf_feed(struct crsf *c, uint8_t b); /* frame in buf[0 .. buf[1] + 1] */
uint8_t crsf_crc8(const uint8_t *p, int n);

/* Neato XV-11 protocol (Xiaomi LDS02RR): 0xFA, index 0xA0-0xF9 (90 packets a turn, 4 degrees
   each), speed in 1/64 rpm, 4 x (distance 14 bits + flags, strength), 15-bit checksum */
#define XV11_LEN 22

struct xv11 {
    uint8_t buf[XV11_LEN];
    int n;
    uint32_t bad;
};

bool xv11_feed(struct xv11 *l, uint8_t b);
uint16_t xv11_checksum(const uint8_t *p); /* over the first 20 bytes */
static inline uint16_t xv11_rpm64(const uint8_t *p) { return (uint16_t)(p[2] | p[3] << 8); }

/* LDROBOT LD06 / LD19: 0x54, 0x2C, u16 speed deg/s, u16 start angle 0.01 deg, 12 x (u16 distance mm,
   u8 intensity), u16 end angle, u16 timestamp ms, CRC-8 (poly 0x4D, init 0) over the first 46 bytes */
#define LD_LEN 47
#define LD_HEADER 0x54
#define LD_VERLEN 0x2C

struct ldl {
    uint8_t buf[LD_LEN];
    int n;
    uint32_t bad;
};

bool ld_feed(struct ldl *l, uint8_t b);
uint8_t ld_crc8(const uint8_t *p, int n);

/* NMEA 0183: '$' ... '*' two hex digits, CR LF */
#define NMEA_MAX 96

struct nmea {
    char buf[NMEA_MAX];
    int n, len;
    uint32_t bad;
};

bool nmea_feed(struct nmea *m, uint8_t b); /* sentence in buf, len chars, '$' to the checksum */

struct gga {
    int32_t lat_e7, lon_e7; /* degrees x 1e7 */
    int32_t alt_dm;         /* metres above MSL x 10 */
    uint8_t quality, sats;
};

/* true for a GGA sentence (any talker); a sentence with no fix gives quality 0 */
bool nmea_gga(const char *s, int n, struct gga *g);

#endif
