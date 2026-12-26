/* Host-side unit tests for the SHA-1/HMAC/PBKDF2 code in wifi_setup.c. */
#define WIFI_SETUP_HOST_TEST
#include "../../tools/esp32s31-wifi/wifi_setup.c"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_sha1_and_hmac_vectors(void) {
    uint8_t digest[20];
    sha1_ctx ctx;
    sha1_init(&ctx);
    sha1_update(&ctx, (const uint8_t *)"abc", 3);
    sha1_final(&ctx, digest);
    static const uint8_t sha1_abc[20] = {
        0xa9, 0x99, 0x3e, 0x36, 0x47, 0x06, 0x81, 0x6a, 0xba, 0x3e,
        0x25, 0x71, 0x78, 0x50, 0xc2, 0x6c, 0x9c, 0xd0, 0xd8, 0x9d,
    };
    assert(memcmp(digest, sha1_abc, sizeof(sha1_abc)) == 0);

    const uint8_t *key = (const uint8_t *)"Jefe";
    const uint8_t *data = (const uint8_t *)"what do ya want for nothing?";
    hmac_sha1(key, 4, data, 28, digest);
    static const uint8_t hmac_expected[20] = {
        0xef, 0xfc, 0xdf, 0x6a, 0xe5, 0xeb, 0x2f, 0xa2, 0xd2, 0x74,
        0x16, 0xd5, 0xf1, 0x84, 0xdf, 0x9c, 0x25, 0x9a, 0x7c, 0x79,
    };
    assert(memcmp(digest, hmac_expected, sizeof(hmac_expected)) == 0);
}

static void test_wpa2_pbkdf2_vector(void) {
    static const uint8_t expected[WPA2_PMK_SIZE] = {
        0xf4, 0x2c, 0x6f, 0xc5, 0x2d, 0xf0, 0xeb, 0xef,
        0x9e, 0xbb, 0x4b, 0x90, 0xb3, 0x8a, 0x5f, 0x90,
        0x2e, 0x83, 0xfe, 0x1b, 0x13, 0x5a, 0x70, 0xe2,
        0x3a, 0xed, 0x76, 0x2e, 0x97, 0x10, 0xa1, 0x2e,
    };
    uint8_t pmk[WPA2_PMK_SIZE];
    pbkdf2_sha1_pmk((const uint8_t *)"password", 8, (const uint8_t *)"IEEE", 4, pmk);
    assert(memcmp(pmk, expected, sizeof(expected)) == 0);
}

int main(void) {
    test_sha1_and_hmac_vectors();
    test_wpa2_pbkdf2_vector();
    puts("wifi_setup host tests passed");
    return 0;
}
