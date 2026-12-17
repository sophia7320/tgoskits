/* Host-side unit tests for the pure ATT/GATT code in ble_peripheral.c. */
#define BLE_HOST_TEST
#include "ble_peripheral.c"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int call_att(const uint8_t *req, uint16_t req_len,
                    uint8_t replies[][ATT_MAX_PDU], uint16_t *lens, struct att_event *ev) {
    return att_handle(req, req_len, replies, lens, ATT_MAX_REPLIES, ev);
}

static void test_service_discovery(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;
    uint16_t expected_handles[4] = {0x0001, 0x0006, 0x000a, 0x000f};
    uint16_t expected_ends[4] = {0x0005, 0x0009, 0x000e, 0x0012};
    uint16_t expected_uuids[4] = {0x1800, 0x1801, 0x180a, 0xa000};
    int found = 0;
    uint16_t start = 0x0001;
    while (start != 0) {
        uint8_t req[7] = {0x10, (uint8_t)(start & 0xff), (uint8_t)(start >> 8),
                          0xff, 0xff, 0x00, 0x28};
        int n = call_att(req, sizeof(req), replies, lens, &ev);
        assert(n == 1);
        assert(replies[0][0] == 0x11);
        assert(replies[0][1] == 6);
        uint16_t last_end = 0;
        for (uint16_t off = 2; off + 6 <= lens[0]; off = (uint16_t)(off + 6)) {
            uint16_t handle = (uint16_t)(replies[0][off] | (replies[0][off + 1] << 8));
            uint16_t end = (uint16_t)(replies[0][off + 2] | (replies[0][off + 3] << 8));
            uint16_t uuid = (uint16_t)(replies[0][off + 4] | (replies[0][off + 5] << 8));
            assert(found < 4);
            assert(handle == expected_handles[found]);
            assert(end == expected_ends[found]);
            assert(uuid == expected_uuids[found]);
            found++;
            last_end = end;
        }
        assert(last_end != 0);
        start = (uint16_t)(last_end + 1);
        if (start > 0x0012) {
            break;
        }
    }
    assert(found == 4);
}

static void test_reads(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    uint8_t read_name[3] = {0x0a, 0x03, 0x00};
    int n = call_att(read_name, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 10 && memcmp(&replies[0][1], "StarryS31", 9) == 0);

    uint8_t read_custom[3] = {0x0a, 0x11, 0x00};
    n = call_att(read_custom, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 15 && memcmp(&replies[0][1], "StarryS31 BLE", 14) == 0);

    uint8_t read_blob[5] = {0x0c, 0x03, 0x00, 0x06, 0x00};
    n = call_att(read_blob, 5, replies, lens, &ev);
    assert(n == 1 && lens[0] == 4 && memcmp(&replies[0][1], "S31", 3) == 0);

    uint8_t read_bad[3] = {0x0a, 0x77, 0x00};
    n = call_att(read_bad, 3, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][4] == 0x01);
}

static void test_discover_characteristics_and_read_by_type(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    uint8_t req[7] = {0x08, 0x0f, 0x00, 0x12, 0x00, 0x03, 0x28};
    int n = call_att(req, sizeof(req), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x09 && replies[0][1] == 7);
    assert(lens[0] >= 9);
    assert(memcmp(&replies[0][2], "\x10\x00\x1a\x11\x00\x01\xa0", 7) == 0);
}

static void test_write_notify_and_prepare_write(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    uint8_t enable_cccd[5] = {0x12, 0x12, 0x00, 0x01, 0x00};
    int n = call_att(enable_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(ev.notify_changed && ev.notify_enabled);

    uint8_t write_value[6] = {0x12, 0x11, 0x00, 'h', 'i', '!'};
    n = call_att(write_value, 6, replies, lens, &ev);
    assert(n == 2);
    assert(replies[0][0] == 0x13);
    assert(lens[1] == 6 && replies[1][0] == 0x1b && replies[1][1] == 0x11 &&
           replies[1][2] == 0x00 && memcmp(&replies[1][3], "hi!", 3) == 0);
    assert(ev.write_seen && ev.write_handle == 0x0011 && ev.write_len == 3 &&
           memcmp(ev.write_data, "hi!", 3) == 0);

    uint8_t read_back[3] = {0x0a, 0x11, 0x00};
    n = call_att(read_back, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 4 && memcmp(&replies[0][1], "hi!", 3) == 0);

    /* Prepare Write / Execute Write replaces the custom value. */
    uint8_t prepare[8] = {0x16, 0x11, 0x00, 0x00, 0x00, 'X', 'Y', 'Z'};
    n = call_att(prepare, 8, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x17);
    uint8_t execute[2] = {0x18, 0x01};
    n = call_att(execute, 2, replies, lens, &ev);
    assert(n >= 1 && replies[0][0] == 0x19);
    n = call_att(read_back, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 4 && memcmp(&replies[0][1], "XYZ", 3) == 0);
}

static void test_write_read_only_rejected(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;
    uint8_t req[4] = {0x12, 0x03, 0x00, 'x'};
    int n = call_att(req, 4, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][4] == 0x03);
}

static void test_exchange_mtu(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;
    uint8_t req[3] = {0x02, 0xf7, 0x00};
    int n = call_att(req, 3, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x03 && replies[0][1] == 0x80 && replies[0][2] == 0x00);
    assert(att_mtu == 128);
}

int main(void) {
    test_service_discovery();
    test_reads();
    test_discover_characteristics_and_read_by_type();
    test_write_notify_and_prepare_write();
    test_write_read_only_rejected();
    test_exchange_mtu();
    puts("ble_peripheral host tests passed");
    return 0;
}
