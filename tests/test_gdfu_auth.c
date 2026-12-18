#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gdfu_auth.h"
#include "gdfu_frame.h"
#include "gdfu_radio_profile.h"
#include "gdfu_state.h"

uint16_t crc16_compute(uint8_t const *p_data, uint32_t size, uint16_t const *p_crc)
{
  uint16_t crc = (p_crc == NULL) ? 0xFFFFu : *p_crc;
  for (uint32_t i = 0; i < size; i++)
  {
    crc = (uint16_t)((uint8_t)(crc >> 8) | (crc << 8));
    crc ^= p_data[i];
    crc ^= (uint8_t)(crc & 0xFFu) >> 4;
    crc ^= (uint16_t)((crc << 8) << 4);
    crc ^= (uint16_t)(((crc & 0xFFu) << 4) << 1);
  }
  return crc;
}

static void hex_to_bytes(const char *hex, uint8_t *out, size_t n)
{
  for (size_t i = 0; i < n; ++i)
  {
    unsigned int v = 0;
    sscanf(hex + i * 2u, "%2x", &v);
    out[i] = (uint8_t)v;
  }
}

static void test_sha256_vectors(void)
{
  uint8_t out[32], exp[32];

  // Empty string
  gdfu_sha256((const uint8_t *)"", 0u, out);
  hex_to_bytes("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", exp, 32u);
  assert(memcmp(out, exp, 32u) == 0);

  // "abc"
  gdfu_sha256((const uint8_t *)"abc", 3u, out);
  hex_to_bytes("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", exp, 32u);
  assert(memcmp(out, exp, 32u) == 0);

  printf("  [PASS] SHA-256 vectors\n");
}

static void test_hmac_rfc4231(void)
{
  uint8_t out[32], exp[32];

  // RFC 4231 Case 1: Key = 20 bytes of 0x0b, Data = "Hi There"
  uint8_t key1[20];
  memset(key1, 0x0b, sizeof(key1));
  gdfu_hmac_sha256(key1, sizeof(key1), (const uint8_t *)"Hi There", 8u, out);
  hex_to_bytes("b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7", exp, 32u);
  assert(memcmp(out, exp, 32u) == 0);

  // RFC 4231 Case 2: Key = "Jefe", Data = "what do ya want for nothing?"
  const char *msg2 = "what do ya want for nothing?";
  gdfu_hmac_sha256((const uint8_t *)"Jefe", 4u, (const uint8_t *)msg2, strlen(msg2), out);
  hex_to_bytes("5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843", exp, 32u);
  assert(memcmp(out, exp, 32u) == 0);

  // RFC 4231 Case 3: Key = 20 bytes of 0xaa, Data = 50 bytes of 0xdd
  uint8_t key3[20], data3[50];
  memset(key3, 0xaa, sizeof(key3));
  memset(data3, 0xdd, sizeof(data3));
  gdfu_hmac_sha256(key3, sizeof(key3), data3, sizeof(data3), out);
  hex_to_bytes("773ea91e36800e46854db8ebd09181a72959098b3ef8c122d9635514ced565fe", exp, 32u);
  assert(memcmp(out, exp, 32u) == 0);

  printf("  [PASS] HMAC-SHA256 RFC 4231 cases 1-3\n");
}

static void test_auth_record_and_tags(void)
{
  assert(sizeof(gdfu_auth_record_t) == 64u);

  gdfu_auth_record_t rec;
  memset(&rec, 0, sizeof(rec));
  rec.flags = GDFU_AUTH_FLAG_PIN_HASH;
  rec.max_tx_dbm = 14u;
  rec.rf_mode = GDFU_RF_MODE_WIDE;
  rec.freq_hz = 903875000u;
  for (size_t i = 0; i < 16u; ++i) rec.auth_key[i] = (uint8_t)(i + 1u);
  for (size_t i = 0; i < 32u; ++i) rec.expected_sha256[i] = (uint8_t)(0xA0u + i);

  gdfu_auth_record_seal(&rec);
  assert(gdfu_auth_record_valid(&rec));

  // Flip a bit in auth_key -> CRC failure
  rec.auth_key[3] ^= 0x01u;
  assert(!gdfu_auth_record_valid(&rec));
  rec.auth_key[3] ^= 0x01u;
  assert(gdfu_auth_record_valid(&rec));

  // Invalid rf_mode / freq_hz / max_tx_dbm -> rejected even if CRC matches
  rec.rf_mode = 2u;
  gdfu_auth_record_seal(&rec);
  assert(!gdfu_auth_record_valid(&rec));
  rec.rf_mode = GDFU_RF_MODE_WIDE;

  rec.max_tx_dbm = 0u;
  gdfu_auth_record_seal(&rec);
  assert(!gdfu_auth_record_valid(&rec));
  rec.max_tx_dbm = 14u;

  rec.freq_hz = 999000000u;
  gdfu_auth_record_seal(&rec);
  assert(!gdfu_auth_record_valid(&rec));

  // Constant-time compare
  uint8_t a[16] = {1, 2, 3, 4}, b[16] = {1, 2, 3, 4};
  assert(gdfu_ct_memcmp(a, b, sizeof(a)));
  b[15] = 9u;
  assert(!gdfu_ct_memcmp(a, b, sizeof(a)));

  // Domain separation across START / TEST / EXIT tags
  uint8_t nonce[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  uint8_t sp[16] = {4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 16, 0, 0};
  uint8_t tag_start[16], tag_test[16], tag_exit[16], tag_exit2[16];
  gdfu_auth_tag_start(rec.auth_key, 0xE665DE14u, nonce, sp, rec.expected_sha256, tag_start);
  gdfu_auth_tag_test(rec.auth_key, 0xE665DE14u, nonce, 10u, tag_test);
  gdfu_auth_tag_exit(rec.auth_key, 0xE665DE14u, nonce, tag_exit);
  gdfu_auth_tag_exit(rec.auth_key, 0xE665DE14u, nonce, tag_exit2);
  assert(memcmp(tag_exit, tag_exit2, 16u) == 0);
  assert(memcmp(tag_start, tag_test, 16u) != 0);
  assert(memcmp(tag_test, tag_exit, 16u) != 0);

  printf("  [PASS] Auth record sealing, CT compare & HMAC tags\n");
}

static void test_frames_profiles_and_state(void)
{
  uint8_t buf[GDFU_MAX_FRAME_SIZE];
  size_t len = 0u;
  gdfu_frame_t tx, rx;

  // 10B BEACON with caps & nonce on custom profile
  memset(&tx, 0, sizeof(tx));
  tx.type = GDFU_PKT_BEACON;
  tx.profile = GDFU_PROFILE_CUSTOM;
  tx.target_id = 0xE665DE14u;
  tx.length = 10u;
  tx.payload[0] = 10u;
  tx.payload[1] = GDFU_CAP_FAST_LINK | GDFU_CAP_AUTH | GDFU_CAP_TEST;
  for (int i = 0; i < 8; ++i) tx.payload[2 + i] = (uint8_t)(0xF0 + i);
  assert(gdfu_frame_encode(&tx, buf, sizeof(buf), &len));
  assert(gdfu_frame_decode(buf, len, &rx));
  assert(rx.type == GDFU_PKT_BEACON && rx.profile == GDFU_PROFILE_CUSTOM);
  assert(rx.length == 10u && rx.payload[1] == (GDFU_CAP_FAST_LINK | GDFU_CAP_AUTH | GDFU_CAP_TEST));

  // TEST, EXIT, and NACK(GDFU_NACK_AUTH) roundtrip
  gdfu_packet_type_t types[] = { GDFU_PKT_TEST, GDFU_PKT_EXIT, GDFU_PKT_NACK };
  for (size_t i = 0; i < 3u; ++i)
  {
    memset(&tx, 0, sizeof(tx));
    tx.type = types[i];
    tx.profile = GDFU_PROFILE_CUSTOM;
    tx.target_id = 0xE665DE14u;
    tx.session_id = 0x123456789ABCDEF0ULL;
    tx.offset = (types[i] == GDFU_PKT_NACK) ? GDFU_NACK_AUTH : 0u;
    assert(gdfu_frame_encode(&tx, buf, sizeof(buf), &len));
    assert(gdfu_frame_decode(buf, len, &rx));
    assert(rx.type == types[i] && rx.session_id == tx.session_id);
  }

  // SX1262 Table 9-2 CalibrateImage bands
  gdfu_cal_image_t c433 = gdfu_cal_image_for_freq(433175000u);
  gdfu_cal_image_t c490 = gdfu_cal_image_for_freq(490000000u);
  gdfu_cal_image_t c783 = gdfu_cal_image_for_freq(783000000u);
  gdfu_cal_image_t c868 = gdfu_cal_image_for_freq(869525000u);
  gdfu_cal_image_t c915 = gdfu_cal_image_for_freq(903875000u);
  assert(c433.lo == 0x6Bu && c433.hi == 0x6Fu);
  assert(c490.lo == 0x75u && c490.hi == 0x81u);
  assert(c783.lo == 0xC1u && c783.hi == 0xC5u);
  assert(c868.lo == 0xD7u && c868.hi == 0xDBu);
  assert(c915.lo == 0xE1u && c915.hi == 0xE9u);

  assert(gdfu_profile_for_freq(915000000u) == GDFU_PROFILE_ID_915);
  assert(gdfu_profile_for_freq(903875000u) == GDFU_PROFILE_ID_CUSTOM);
  assert(gdfu_rx_bandwidth_hz(GDFU_RF_MODE_WIDE) == GDFU_RX_BANDWIDTH_WIDE_HZ);

  // Session accept with custom profile
  gdfu_session_t sess;
  gdfu_session_init(&sess, 0xE665DE14u);
  assert(gdfu_session_advertise(&sess) == GDFU_OK);
  assert(gdfu_session_accept_profile(&sess, 0xE665DE14u, GDFU_PROFILE_ID_868,
                                     GDFU_PROFILE_ID_CUSTOM, 42u) == GDFU_ERR_PROFILE);
  assert(gdfu_session_accept_profile(&sess, 0xE665DE14u, GDFU_PROFILE_ID_CUSTOM,
                                     GDFU_PROFILE_ID_CUSTOM, 42u) == GDFU_OK);
  assert(gdfu_session_active(&sess, 42u));

  printf("  [PASS] Frames, radio profiles & custom session state\n");
}

int main(void)
{
  printf("Running gdfu host unit tests...\n");
  test_sha256_vectors();
  test_hmac_rfc4231();
  test_auth_record_and_tags();
  test_frames_profiles_and_state();
  printf("ALL HOST TESTS PASSED\n");
  return 0;
}
