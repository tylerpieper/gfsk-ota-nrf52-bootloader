/*
 * MIT License
 * Compact SHA-256, HMAC-SHA256, RNG, and persistent auth handoff for Meshtastic GFSK DFU.
 */
#ifndef GDFU_AUTH_H
#define GDFU_AUTH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GDFU_AUTH_MAGIC         0x47444655u // "GDFU"
#define GDFU_AUTH_VERSION       1u
#define GDFU_AUTH_FLAG_PIN_HASH 0x01u
#define GDFU_AUTH_FLASH_OFFSET  0x100u // BOOTLOADER_SETTINGS_ADDRESS + 0x100 = 0xFF100

#define GDFU_AUTH_KEY_LEN       16u
#define GDFU_AUTH_TAG_LEN       16u
#define GDFU_AUTH_NONCE_LEN     8u
#define GDFU_SHA256_LEN         32u

typedef struct __attribute__((packed, aligned(4)))
{
  uint32_t magic;               // GDFU_AUTH_MAGIC
  uint8_t  version;             // GDFU_AUTH_VERSION (1)
  uint8_t  flags;               // bit 0: expected_sha256 is pinned
  uint8_t  max_tx_dbm;          // regional TX power cap (1..22 dBm)
  uint8_t  rf_mode;             // 0 = NARROW (250 kHz / 80k), 1 = WIDE (500 kHz / 250k)
  uint32_t freq_hz;             // exact center frequency in Hz
  uint8_t  auth_key[16];        // 128-bit HMAC key
  uint8_t  expected_sha256[32]; // optional pinned firmware SHA-256 (0s if unpinned)
  uint16_t crc16;               // Nordic CRC16-CCITT over preceding 60 bytes
  uint16_t pad;                 // 0 (64 bytes total)
} gdfu_auth_record_t;

_Static_assert(sizeof(gdfu_auth_record_t) == 64u, "gdfu_auth_record_t must be 64 bytes");

typedef struct
{
  uint32_t state[8];
  uint64_t count;
  uint8_t  buf[64];
} gdfu_sha256_ctx_t;

void gdfu_sha256_init(gdfu_sha256_ctx_t *ctx);
void gdfu_sha256_update(gdfu_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void gdfu_sha256_final(gdfu_sha256_ctx_t *ctx, uint8_t out[GDFU_SHA256_LEN]);
void gdfu_sha256(const uint8_t *data, size_t len, uint8_t out[GDFU_SHA256_LEN]);

void gdfu_hmac_sha256(const uint8_t *key, size_t key_len,
                      const uint8_t *msg, size_t msg_len,
                      uint8_t out[GDFU_SHA256_LEN]);

bool gdfu_ct_memcmp(const void *a, const void *b, size_t len);

bool gdfu_auth_record_valid(const gdfu_auth_record_t *rec);
void gdfu_auth_record_seal(gdfu_auth_record_t *rec);

void gdfu_auth_tag_start(const uint8_t key[GDFU_AUTH_KEY_LEN],
                         uint32_t target_id,
                         const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                         const uint8_t start_pkt[16],
                         const uint8_t fw_sha256[GDFU_SHA256_LEN],
                         uint8_t out_tag[GDFU_AUTH_TAG_LEN]);

void gdfu_auth_tag_test(const uint8_t key[GDFU_AUTH_KEY_LEN],
                        uint32_t target_id,
                        const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                        uint8_t tx_dbm,
                        uint8_t out_tag[GDFU_AUTH_TAG_LEN]);

void gdfu_auth_tag_exit(const uint8_t key[GDFU_AUTH_KEY_LEN],
                        uint32_t target_id,
                        const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                        uint8_t out_tag[GDFU_AUTH_TAG_LEN]);

#if !defined(GDFU_HOST_TEST)
void gdfu_rng_bytes(uint8_t *out, size_t len);
void gdfu_auth_ingest_handoff(void);
bool gdfu_auth_load(gdfu_auth_record_t *out);
#endif

#endif
