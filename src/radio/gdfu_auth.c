#include "gdfu_auth.h"

#include <string.h>

#include "crc16.h"
#include "gdfu_config.h"

static const uint32_t k_sha256[64] = {
  0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
  0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
  0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
  0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
  0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
  0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
  0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
  0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

static inline uint32_t rotr32(uint32_t x, uint32_t n)
{
  return (x >> n) | (x << (32u - n));
}

static void sha256_transform(uint32_t state[8], const uint8_t block[64])
{
  uint32_t w[64];
  for (uint32_t i = 0; i < 16u; ++i)
  {
    w[i] = ((uint32_t)block[i * 4u] << 24) |
           ((uint32_t)block[i * 4u + 1u] << 16) |
           ((uint32_t)block[i * 4u + 2u] << 8) |
           (uint32_t)block[i * 4u + 3u];
  }
  for (uint32_t i = 16u; i < 64u; ++i)
  {
    uint32_t s0 = rotr32(w[i - 15u], 7u) ^ rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
    uint32_t s1 = rotr32(w[i - 2u], 17u) ^ rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
    w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
  }

  uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
  uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
  for (uint32_t i = 0; i < 64u; ++i)
  {
    uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
    uint32_t ch = (e & f) ^ ((~e) & g);
    uint32_t t1 = h + S1 + ch + k_sha256[i] + w[i];
    uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
    uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
    uint32_t t2 = S0 + maj;

    h = g; g = f; f = e; e = d + t1;
    d = c; c = b; b = a; a = t1 + t2;
  }

  state[0] += a; state[1] += b; state[2] += c; state[3] += d;
  state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

void gdfu_sha256_init(gdfu_sha256_ctx_t *ctx)
{
  ctx->state[0] = 0x6a09e667u;
  ctx->state[1] = 0xbb67ae85u;
  ctx->state[2] = 0x3c6ef372u;
  ctx->state[3] = 0xa54ff53au;
  ctx->state[4] = 0x510e527fu;
  ctx->state[5] = 0x9b05688cu;
  ctx->state[6] = 0x1f83d9abu;
  ctx->state[7] = 0x5be0cd19u;
  ctx->count = 0u;
}

void gdfu_sha256_update(gdfu_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
  size_t idx = (size_t)(ctx->count & 63u);
  ctx->count += len;
  size_t off = 0u;

  if (idx > 0u)
  {
    size_t avail = 64u - idx;
    if (len < avail)
    {
      memcpy(ctx->buf + idx, data, len);
      return;
    }
    memcpy(ctx->buf + idx, data, avail);
    sha256_transform(ctx->state, ctx->buf);
    off = avail;
  }
  while (off + 64u <= len)
  {
    sha256_transform(ctx->state, data + off);
    off += 64u;
  }
  if (off < len)
  {
    memcpy(ctx->buf, data + off, len - off);
  }
}

void gdfu_sha256_final(gdfu_sha256_ctx_t *ctx, uint8_t out[GDFU_SHA256_LEN])
{
  uint64_t bits = ctx->count * 8u;
  uint8_t pad = 0x80u;
  gdfu_sha256_update(ctx, &pad, 1u);
  uint8_t zero = 0x00u;
  while ((ctx->count & 63u) != 56u)
  {
    gdfu_sha256_update(ctx, &zero, 1u);
  }
  uint8_t len_be[8];
  for (int i = 0; i < 8; ++i)
  {
    len_be[7 - i] = (uint8_t)(bits >> (i * 8));
  }
  gdfu_sha256_update(ctx, len_be, 8u);

  for (uint32_t i = 0; i < 8u; ++i)
  {
    out[i * 4u]      = (uint8_t)(ctx->state[i] >> 24);
    out[i * 4u + 1u] = (uint8_t)(ctx->state[i] >> 16);
    out[i * 4u + 2u] = (uint8_t)(ctx->state[i] >> 8);
    out[i * 4u + 3u] = (uint8_t)ctx->state[i];
  }
}

void gdfu_sha256(const uint8_t *data, size_t len, uint8_t out[GDFU_SHA256_LEN])
{
  gdfu_sha256_ctx_t ctx;
  gdfu_sha256_init(&ctx);
  gdfu_sha256_update(&ctx, data, len);
  gdfu_sha256_final(&ctx, out);
}

void gdfu_hmac_sha256(const uint8_t *key, size_t key_len,
                      const uint8_t *msg, size_t msg_len,
                      uint8_t out[GDFU_SHA256_LEN])
{
  uint8_t k_pad[64];
  uint8_t key_hash[GDFU_SHA256_LEN];
  if (key_len > 64u)
  {
    gdfu_sha256(key, key_len, key_hash);
    key = key_hash;
    key_len = GDFU_SHA256_LEN;
  }

  memset(k_pad, 0x36, sizeof(k_pad));
  for (size_t i = 0; i < key_len; ++i) k_pad[i] ^= key[i];

  gdfu_sha256_ctx_t ctx;
  gdfu_sha256_init(&ctx);
  gdfu_sha256_update(&ctx, k_pad, sizeof(k_pad));
  gdfu_sha256_update(&ctx, msg, msg_len);
  uint8_t inner[GDFU_SHA256_LEN];
  gdfu_sha256_final(&ctx, inner);

  memset(k_pad, 0x5c, sizeof(k_pad));
  for (size_t i = 0; i < key_len; ++i) k_pad[i] ^= key[i];

  gdfu_sha256_init(&ctx);
  gdfu_sha256_update(&ctx, k_pad, sizeof(k_pad));
  gdfu_sha256_update(&ctx, inner, sizeof(inner));
  gdfu_sha256_final(&ctx, out);
}

bool gdfu_ct_memcmp(const void *a, const void *b, size_t len)
{
  const volatile uint8_t *pa = (const volatile uint8_t *)a;
  const volatile uint8_t *pb = (const volatile uint8_t *)b;
  uint8_t diff = 0u;
  for (size_t i = 0; i < len; ++i)
  {
    diff |= (uint8_t)(pa[i] ^ pb[i]);
  }
  return diff == 0u;
}

bool gdfu_auth_record_valid(const gdfu_auth_record_t *rec)
{
  if (!rec) return false;
  if (rec->magic != GDFU_AUTH_MAGIC || rec->version != GDFU_AUTH_VERSION) return false;
  if (rec->rf_mode > GDFU_RF_MODE_WIDE) return false;
  if (rec->freq_hz < 150000000u || rec->freq_hz > 960000000u) return false;
  if (rec->max_tx_dbm < GDFU_MIN_TX_POWER_DBM || rec->max_tx_dbm > GDFU_MAX_TX_POWER_DBM) return false;
  uint16_t crc = crc16_compute((const uint8_t *)rec, 60u, NULL);
  return crc == rec->crc16;
}

void gdfu_auth_record_seal(gdfu_auth_record_t *rec)
{
  rec->magic = GDFU_AUTH_MAGIC;
  rec->version = GDFU_AUTH_VERSION;
  rec->pad = 0u;
  rec->crc16 = crc16_compute((const uint8_t *)rec, 60u, NULL);
}

static void put_be32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}

void gdfu_auth_tag_start(const uint8_t key[GDFU_AUTH_KEY_LEN],
                         uint32_t target_id,
                         const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                         const uint8_t start_pkt[16],
                         const uint8_t fw_sha256[GDFU_SHA256_LEN],
                         uint8_t out_tag[GDFU_AUTH_TAG_LEN])
{
  // "GDFU-START-v1" (13) + BE32(target_id) (4) + nonce (8) + start_pkt (16) + fw_sha256 (32) = 73 B
  uint8_t msg[73];
  memcpy(msg, "GDFU-START-v1", 13u);
  put_be32(&msg[13], target_id);
  memcpy(&msg[17], nonce, GDFU_AUTH_NONCE_LEN);
  memcpy(&msg[25], start_pkt, 16u);
  memcpy(&msg[41], fw_sha256, GDFU_SHA256_LEN);

  uint8_t full[GDFU_SHA256_LEN];
  gdfu_hmac_sha256(key, GDFU_AUTH_KEY_LEN, msg, sizeof(msg), full);
  memcpy(out_tag, full, GDFU_AUTH_TAG_LEN);
}

void gdfu_auth_tag_test(const uint8_t key[GDFU_AUTH_KEY_LEN],
                        uint32_t target_id,
                        const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                        uint8_t tx_dbm,
                        uint8_t out_tag[GDFU_AUTH_TAG_LEN])
{
  // "GDFU-TEST-v1" (12) + BE32(target_id) (4) + nonce (8) + tx_dbm (1) = 25 B
  uint8_t msg[25];
  memcpy(msg, "GDFU-TEST-v1", 12u);
  put_be32(&msg[12], target_id);
  memcpy(&msg[16], nonce, GDFU_AUTH_NONCE_LEN);
  msg[24] = tx_dbm;

  uint8_t full[GDFU_SHA256_LEN];
  gdfu_hmac_sha256(key, GDFU_AUTH_KEY_LEN, msg, sizeof(msg), full);
  memcpy(out_tag, full, GDFU_AUTH_TAG_LEN);
}

void gdfu_auth_tag_exit(const uint8_t key[GDFU_AUTH_KEY_LEN],
                        uint32_t target_id,
                        const uint8_t nonce[GDFU_AUTH_NONCE_LEN],
                        uint8_t out_tag[GDFU_AUTH_TAG_LEN])
{
  // "GDFU-EXIT-v1" (12) + BE32(target_id) (4) + nonce (8) = 24 B
  uint8_t msg[24];
  memcpy(msg, "GDFU-EXIT-v1", 12u);
  put_be32(&msg[12], target_id);
  memcpy(&msg[16], nonce, GDFU_AUTH_NONCE_LEN);

  uint8_t full[GDFU_SHA256_LEN];
  gdfu_hmac_sha256(key, GDFU_AUTH_KEY_LEN, msg, sizeof(msg), full);
  memcpy(out_tag, full, GDFU_AUTH_TAG_LEN);
}

#if !defined(GDFU_HOST_TEST)
#include "bootloader_types.h"
#include "dfu_types.h"
#include "nrf.h"
#include "nrf_wdt.h"
#include "nrfx_nvmc.h"

static inline void wdt_feed(void)
{
  if (nrf_wdt_started_check(NRF_WDT))
  {
    for (uint8_t i = 0; i < 8u; ++i) nrf_wdt_reload_request_set(NRF_WDT, i);
  }
}

void gdfu_rng_bytes(uint8_t *out, size_t len)
{
  NRF_RNG->CONFIG = RNG_CONFIG_DERCEN_Enabled;
  NRF_RNG->EVENTS_VALRDY = 0u;
  NRF_RNG->TASKS_START = 1u;
  for (size_t i = 0; i < len; ++i)
  {
    while (NRF_RNG->EVENTS_VALRDY == 0u)
    {
      wdt_feed();
    }
    out[i] = (uint8_t)NRF_RNG->VALUE;
    NRF_RNG->EVENTS_VALRDY = 0u;
  }
  NRF_RNG->TASKS_STOP = 1u;
}

#if defined(GFSK_DFU_REPEATER) && (GFSK_DFU_REPEATER == 1)
static gdfu_auth_record_t m_gdfu_handoff __attribute__((section(".noinit.gdfu_auth")));

void gdfu_auth_ingest_handoff(void)
{
  if (gdfu_auth_record_valid(&m_gdfu_handoff))
  {
    const gdfu_auth_record_t *flash_rec =
        (const gdfu_auth_record_t *)(BOOTLOADER_SETTINGS_ADDRESS + GDFU_AUTH_FLASH_OFFSET);
    if (memcmp(&m_gdfu_handoff, flash_rec, sizeof(m_gdfu_handoff)) != 0)
    {
      __attribute__((aligned(4))) bootloader_settings_t settings_copy;
      memcpy(&settings_copy, (const void *)BOOTLOADER_SETTINGS_ADDRESS, sizeof(settings_copy));
      wdt_feed();
      nrfx_nvmc_page_erase(BOOTLOADER_SETTINGS_ADDRESS);
      wdt_feed();
      nrfx_nvmc_words_write(BOOTLOADER_SETTINGS_ADDRESS, (const uint32_t *)&settings_copy,
                            sizeof(settings_copy) / 4u);
      nrfx_nvmc_words_write(BOOTLOADER_SETTINGS_ADDRESS + GDFU_AUTH_FLASH_OFFSET,
                            (const uint32_t *)&m_gdfu_handoff, sizeof(m_gdfu_handoff) / 4u);
      wdt_feed();
    }
  }
  memset(&m_gdfu_handoff, 0, sizeof(m_gdfu_handoff));
}

bool gdfu_auth_load(gdfu_auth_record_t *out)
{
  if (!out) return false;
  memcpy(out, (const void *)(BOOTLOADER_SETTINGS_ADDRESS + GDFU_AUTH_FLASH_OFFSET), sizeof(*out));
  return gdfu_auth_record_valid(out);
}
#endif // GFSK_DFU_REPEATER
#endif // !GDFU_HOST_TEST
