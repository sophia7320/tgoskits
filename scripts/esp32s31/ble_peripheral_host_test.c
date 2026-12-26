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
    assert(attr_count == 39);
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;
    uint16_t expected_handles[5] = {0x0001, 0x0006, 0x000a, 0x000f, 0x0013};
    uint16_t expected_ends[5] = {0x0005, 0x0009, 0x000e, 0x0012, 0x0027};
    uint16_t expected_uuids[5] = {0x1800, 0x1801, 0x180a, 0xa000, 0x1812};
    int found = 0;
    uint16_t start = 0x0001;
    while (start <= 0x0027) {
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
            assert(found < 5);
            assert(handle == expected_handles[found]);
            assert(end == expected_ends[found]);
            assert(uuid == expected_uuids[found]);
            found++;
            last_end = end;
        }
        assert(last_end != 0);
        start = (uint16_t)(last_end + 1);
    }
    assert(found == 5);
}

static void test_reads(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    const uint8_t read_name[3] = {0x0a, 0x03, 0x00};
    int n = call_att(read_name, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 10 && memcmp(&replies[0][1], "StarryS31", 9) == 0);

    const uint8_t read_appearance[3] = {0x0a, 0x05, 0x00};
    n = call_att(read_appearance, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 3);
    assert(replies[0][1] == 0xc1 && replies[0][2] == 0x03);

    const uint8_t read_custom[3] = {0x0a, 0x11, 0x00};
    n = call_att(read_custom, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 14 && memcmp(&replies[0][1], "StarryS31 BLE", 13) == 0);

    const uint8_t read_blob[5] = {0x0c, 0x03, 0x00, 0x06, 0x00};
    n = call_att(read_blob, 5, replies, lens, &ev);
    assert(n == 1 && lens[0] == 4 && memcmp(&replies[0][1], "S31", 3) == 0);

    const uint8_t read_bad[3] = {0x0a, 0x77, 0x00};
    n = call_att(read_bad, 3, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][4] == 0x01);

    const uint8_t read_hid_info[3] = {0x0a, 0x15, 0x00};
    n = call_att(read_hid_info, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 5);
    const uint8_t hid_info[4] = {0x11, 0x01, 0x00, 0x02};
    assert(memcmp(&replies[0][1], hid_info, 4) == 0);

    const uint8_t read_proto[3] = {0x0a, 0x1b, 0x00};
    n = call_att(read_proto, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0x01);

    const uint8_t read_input[3] = {0x0a, 0x1d, 0x00};
    n = call_att(read_input, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 9);
    for (int i = 1; i < 9; i++) {
        assert(replies[0][i] == 0);
    }

    const uint8_t read_output[3] = {0x0a, 0x21, 0x00};
    n = call_att(read_output, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0);

    /* Report Map is longer than the default MTU and is read with Read Blob. */
    uint8_t report_map[ATTR_VALUE_MAX];
    uint16_t got = 0;
    const uint8_t read_map_head[3] = {0x0a, 0x17, 0x00};
    n = call_att(read_map_head, 3, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x0b);
    assert(lens[0] == DEFAULT_MTU);
    memcpy(report_map, &replies[0][1], (size_t)(lens[0] - 1));
    got = (uint16_t)(lens[0] - 1);
    while (got < sizeof(hid_report_map)) {
        uint8_t blob[5] = {0x0c, 0x17, 0x00, (uint8_t)(got & 0xff),
                           (uint8_t)(got >> 8)};
        n = call_att(blob, sizeof(blob), replies, lens, &ev);
        assert(n == 1 && replies[0][0] == 0x0d);
        assert(lens[0] > 1 && (size_t)(got + lens[0] - 1) <= sizeof(hid_report_map));
        memcpy(&report_map[got], &replies[0][1], (size_t)(lens[0] - 1));
        got = (uint16_t)(got + lens[0] - 1);
    }
    assert(got == sizeof(hid_report_map));
    assert(sizeof(hid_report_map) == 63);
    assert(memcmp(report_map, hid_report_map, sizeof(hid_report_map)) == 0);
    assert(report_map[0] == 0x05 && report_map[1] == 0x01 &&
           report_map[sizeof(hid_report_map) - 1] == 0xc0);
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

    /* Walk HID characteristic declarations. */
    struct {
        uint8_t props;
        uint16_t value_handle;
        uint16_t uuid;
    } expected[8] = {
        {0x02, 0x0015, 0x2a4a}, {0x02, 0x0017, 0x2a4b}, {0x04, 0x0019, 0x2a4c},
        {0x06, 0x001b, 0x2a4e}, {0x12, 0x001d, 0x2a4d}, {0x0e, 0x0021, 0x2a4d},
        {0x12, 0x0024, 0x2a22}, {0x0e, 0x0027, 0x2a32},
    };
    int found = 0;
    uint16_t start = 0x0014;
    while (start <= 0x0027) {
        uint8_t decl_req[7] = {0x08, (uint8_t)(start & 0xff), (uint8_t)(start >> 8),
                               0x27, 0x00, 0x03, 0x28};
        n = call_att(decl_req, sizeof(decl_req), replies, lens, &ev);
        if (replies[0][0] == 0x01) {
            assert(replies[0][4] == 0x0a);
            break;
        }
        assert(n == 1 && replies[0][0] == 0x09 && replies[0][1] == 7);
        uint16_t last = start;
        for (uint16_t off = 2; off + 7 <= lens[0]; off = (uint16_t)(off + 7)) {
            uint16_t handle = (uint16_t)(replies[0][off] | (replies[0][off + 1] << 8));
            uint8_t props = replies[0][off + 2];
            uint16_t value_handle =
                (uint16_t)(replies[0][off + 3] | (replies[0][off + 4] << 8));
            uint16_t uuid = (uint16_t)(replies[0][off + 5] | (replies[0][off + 6] << 8));
            assert(found < 8);
            assert(props == expected[found].props);
            assert(value_handle == expected[found].value_handle);
            assert(uuid == expected[found].uuid);
            found++;
            last = handle;
        }
        start = (uint16_t)(last + 1);
    }
    assert(found == 8);

    const uint8_t read_ref_in[3] = {0x0a, 0x1e, 0x00};
    n = call_att(read_ref_in, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 3 && replies[0][1] == 0x00 && replies[0][2] == 0x01);
    const uint8_t read_ref_out[3] = {0x0a, 0x22, 0x00};
    n = call_att(read_ref_out, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 3 && replies[0][1] == 0x00 && replies[0][2] == 0x02);
}

static void test_write_notify_and_prepare_write(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    uint8_t enable_cccd[5] = {0x12, 0x12, 0x00, 0x01, 0x00};
    int n = call_att(enable_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(ev.notify_changed && ev.notify_enabled && ev.notify_handle == HANDLE_CUSTOM_CCCD);
    assert(!hid_input_notify_enabled);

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

static void test_hid_writes_and_cccds(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    /* Protocol Mode: Write Command, then Write Request, and read back. */
    const uint8_t proto_boot[4] = {0x52, 0x1b, 0x00, 0x00};
    int n = call_att(proto_boot, 4, replies, lens, &ev);
    assert(n == 0 && ev.write_seen && ev.write_handle == HANDLE_PROTOCOL_MODE_VALUE &&
           ev.write_len == 1 && ev.write_data[0] == 0x00);
    const uint8_t read_proto[3] = {0x0a, 0x1b, 0x00};
    n = call_att(read_proto, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0x00);
    const uint8_t proto_report[4] = {0x12, 0x1b, 0x00, 0x01};
    n = call_att(proto_report, 4, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    n = call_att(read_proto, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0x01);

    /* HID Control Point and Output Report are Write Without Response. */
    const uint8_t control_point[4] = {0x52, 0x19, 0x00, 0x01};
    n = call_att(control_point, 4, replies, lens, &ev);
    assert(n == 0 && ev.write_seen && ev.write_handle == HANDLE_HID_CONTROL_POINT_VALUE &&
           ev.write_len == 1 && ev.write_data[0] == 0x01);
    const uint8_t output_leds[4] = {0x52, 0x21, 0x00, 0x05};
    n = call_att(output_leds, 4, replies, lens, &ev);
    assert(n == 0 && ev.write_seen && ev.write_handle == HANDLE_HID_OUTPUT_REPORT_VALUE &&
           ev.write_data[0] == 0x05);
    const uint8_t read_output[3] = {0x0a, 0x21, 0x00};
    n = call_att(read_output, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0x05);

    /* Input Report is read-only. */
    const uint8_t write_input[5] = {0x12, 0x1d, 0x00, 0x00, 0x00};
    n = call_att(write_input, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][4] == 0x03);

    /* HID Input CCCD is independent of custom and boot CCCDs. */
    const uint8_t enable_hid_cccd[5] = {0x12, 0x1f, 0x00, 0x01, 0x00};
    n = call_att(enable_hid_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(ev.notify_changed && ev.notify_handle == HANDLE_HID_INPUT_REPORT_CCCD &&
           ev.notify_enabled && ev.hid_input_notify_changed);
    assert(hid_input_notify_enabled && !custom_notify_enabled && !hid_boot_input_notify_enabled);

    const uint8_t enable_boot_cccd[5] = {0x12, 0x25, 0x00, 0x01, 0x00};
    n = call_att(enable_boot_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(hid_boot_input_notify_enabled && hid_input_notify_enabled &&
           !custom_notify_enabled);

    const uint8_t enable_custom_cccd[5] = {0x12, 0x12, 0x00, 0x01, 0x00};
    n = call_att(enable_custom_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(custom_notify_enabled && hid_input_notify_enabled && hid_boot_input_notify_enabled);

    const uint8_t disable_hid_cccd[5] = {0x12, 0x1f, 0x00, 0x00, 0x00};
    n = call_att(disable_hid_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(!hid_input_notify_enabled && hid_boot_input_notify_enabled && custom_notify_enabled);

    /* Service Changed CCCD is writable but is not a tracked notification target. */
    const uint8_t enable_sc_cccd[5] = {0x12, 0x09, 0x00, 0x01, 0x00};
    n = call_att(enable_sc_cccd, 5, replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
    assert(ev.write_seen && !ev.notify_changed);

    /* Boot Keyboard Output Report is writable. */
    const uint8_t boot_out[4] = {0x52, 0x27, 0x00, 0x07};
    n = call_att(boot_out, 4, replies, lens, &ev);
    assert(n == 0 && ev.write_seen && ev.write_handle == HANDLE_HID_BOOT_OUTPUT_VALUE &&
           ev.write_data[0] == 0x07);
    const uint8_t read_boot_out[3] = {0x0a, 0x27, 0x00};
    n = call_att(read_boot_out, 3, replies, lens, &ev);
    assert(n == 1 && lens[0] == 2 && replies[0][1] == 0x07);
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

static void test_smp_crypto(void) {
    /* FIPS-197 AES-128 block expressed as Bluetooth LS-byte-first arrays. */
    uint8_t key[16], out[16];
    static const uint8_t plaintext[16] = {
        0xff, 0xee, 0xdd, 0xcc, 0xbb, 0xaa, 0x99, 0x88,
        0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x00,
    };
    for (int i = 0; i < 16; i++) {
        key[i] = (uint8_t)(15 - i);
    }
    smp_e(key, plaintext, out);
    const uint8_t e_expected[16] = {
        0x5a, 0xc5, 0xb4, 0x70, 0x80, 0xb7, 0xcd, 0xd8,
        0x30, 0x04, 0x7b, 0x6a, 0xd8, 0xe0, 0xc4, 0x69,
    };
    assert(memcmp(out, e_expected, 16) == 0);

    uint8_t tk[16];
    uint8_t local_rand[16], remote_rand[16];
    memset(tk, 0, sizeof(tk));
    for (int i = 0; i < 16; i++) {
        local_rand[i] = (uint8_t)i;
        remote_rand[i] = (uint8_t)(0x20 + i);
    }
    const uint8_t preq[7] = {0x01, 0x03, 0x00, 0x01, 0x10, 0x00, 0x01};
    const uint8_t pres[7] = {0x02, 0x03, 0x00, 0x01, 0x10, 0x00, 0x01};
    const uint8_t ia[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    const uint8_t ra[6] = {0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc};
    const uint8_t c1_local_expected[16] = {
        0x43, 0x0b, 0x8e, 0xca, 0xb3, 0xc9, 0xc8, 0xed,
        0x1b, 0xcb, 0x4a, 0x2d, 0x2d, 0x52, 0xf4, 0x8f,
    };
    const uint8_t c1_remote_expected[16] = {
        0x73, 0xd2, 0x35, 0x23, 0x1f, 0x52, 0x84, 0xed,
        0x08, 0x19, 0x3d, 0xf7, 0xdb, 0xf6, 0x07, 0xf8,
    };
    const uint8_t s1_expected[16] = {
        0x24, 0x52, 0xe0, 0xf1, 0xec, 0xea, 0xcd, 0x4a,
        0xcc, 0xfc, 0x93, 0x8c, 0x63, 0x63, 0xc9, 0x5e,
    };
    smp_c1(tk, local_rand, preq, pres, 1, ia, 0, ra, out);
    assert(memcmp(out, c1_local_expected, 16) == 0);
    smp_c1(tk, remote_rand, preq, pres, 1, ia, 0, ra, out);
    assert(memcmp(out, c1_remote_expected, 16) == 0);
    smp_s1(tk, local_rand, remote_rand, out);
    assert(memcmp(out, s1_expected, 16) == 0);
}

static void test_smp_key_distribution(void) {
    uint8_t req[7] = {0x01, 0x04, 0x00, 0x2d, 0x10, 0x0f, 0x0f};
    uint8_t rsp[7];
    smp_build_pairing_response(req, rsp);
    assert(rsp[0] == 0x02 && rsp[1] == 0x03 && rsp[2] == 0x00 && rsp[3] == 0x01);
    assert(rsp[4] == 0x10 && rsp[5] == 0x00 && rsp[6] == 0x03);

    req[4] = 0x07;
    smp_build_pairing_response(req, rsp);
    assert(rsp[4] == 0x07);
    req[4] = 0x10;
    req[6] = 0x01;
    smp_build_pairing_response(req, rsp);
    assert(rsp[6] == 0x01);
    req[6] = 0x0f;
    req[3] = 0x2c; /* no bonding bit */
    smp_build_pairing_response(req, rsp);
    assert(rsp[3] == 0x00 && rsp[6] == 0x00);

    uint8_t own_addr[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    struct smp_bond_keys keys_a, keys_b;
    smp_derive_fixed_bond_keys(own_addr, &keys_a);
    smp_derive_fixed_bond_keys(own_addr, &keys_b);
    assert(memcmp(&keys_a, &keys_b, sizeof(keys_a)) == 0);
    assert(keys_a.ediv != 0);
    int rand_nonzero = 0;
    for (int i = 0; i < 8; i++) {
        if (keys_a.rand[i]) rand_nonzero = 1;
    }
    assert(rand_nonzero);
    uint8_t other_addr[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x61};
    struct smp_bond_keys keys_c;
    smp_derive_fixed_bond_keys(other_addr, &keys_c);
    assert(memcmp(keys_a.ltk, keys_c.ltk, 16) != 0);

    struct smp_key_pdu pdus[4];
    int count = smp_build_bond_key_pdus(&keys_a, own_addr, 0x01, pdus);
    assert(count == 2);
    assert(pdus[0].len == 17 && pdus[0].data[0] == 0x06 &&
           memcmp(&pdus[0].data[1], keys_a.ltk, 16) == 0);
    assert(pdus[1].len == 11 && pdus[1].data[0] == 0x07);
    assert(pdus[1].data[1] == (keys_a.ediv & 0xff) &&
           pdus[1].data[2] == (keys_a.ediv >> 8));
    assert(memcmp(&pdus[1].data[3], keys_a.rand, 8) == 0);

    count = smp_build_bond_key_pdus(&keys_a, own_addr, 0x03, pdus);
    assert(count == 4);
    assert(pdus[2].len == 17 && pdus[2].data[0] == 0x08 &&
           memcmp(&pdus[2].data[1], keys_a.irk, 16) == 0);
    assert(pdus[3].len == 8 && pdus[3].data[0] == 0x09 && pdus[3].data[1] == 0x00 &&
           memcmp(&pdus[3].data[2], own_addr, 6) == 0);
    assert(smp_bond_key_matches(&keys_a, keys_a.rand, keys_a.ediv));
    uint8_t bad_rand[8];
    memcpy(bad_rand, keys_a.rand, 8);
    bad_rand[0] ^= 0x01;
    assert(!smp_bond_key_matches(&keys_a, bad_rand, keys_a.ediv));
    assert(!smp_bond_key_matches(&keys_a, keys_a.rand, (uint16_t)(keys_a.ediv ^ 1)));
}

static void test_prepare_write_bounds(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    /* The default 23-byte MTU rejects an oversized Prepare Write PDU. */
    uint8_t oversized[ATT_MAX_PDU + 1];
    oversized[0] = 0x16;
    oversized[1] = HANDLE_CUSTOM_VALUE & 0xff;
    oversized[2] = HANDLE_CUSTOM_VALUE >> 8;
    oversized[3] = 0;
    oversized[4] = 0;
    memset(&oversized[5], 0x41, sizeof(oversized) - 5);
    int n = call_att(oversized, sizeof(oversized), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][1] == 0x16 &&
           replies[0][4] == 0x04);
    assert(!prepare_active);

    /* After MTU exchange, a full 128-byte Prepare Write fits the response. */
    uint8_t exchange[3] = {0x02, ATT_MAX_PDU, 0x00};
    n = call_att(exchange, sizeof(exchange), replies, lens, &ev);
    assert(n == 1 && att_mtu == ATT_MAX_PDU);

    uint8_t max_pdu[ATT_MAX_PDU];
    max_pdu[0] = 0x16;
    max_pdu[1] = HANDLE_CUSTOM_VALUE & 0xff;
    max_pdu[2] = HANDLE_CUSTOM_VALUE >> 8;
    max_pdu[3] = 0;
    max_pdu[4] = 0;
    for (int i = 5; i < ATT_MAX_PDU; i++) {
        max_pdu[i] = (uint8_t)i;
    }
    n = call_att(max_pdu, sizeof(max_pdu), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x17 && lens[0] == ATT_MAX_PDU);
    uint8_t execute[2] = {0x18, 0x01};
    n = call_att(execute, sizeof(execute), replies, lens, &ev);
    assert(n >= 1 && replies[0][0] == 0x19);
    int custom = att_find(HANDLE_CUSTOM_VALUE);
    assert(custom >= 0 && attrs[custom].value_len == ATT_MAX_PDU - 5);
    assert(attrs[custom].value[0] == 5);
    assert(attrs[custom].value[ATT_MAX_PDU - 6] == ATT_MAX_PDU - 1);

    /* Defense in depth: a payload that does not fit the response buffer is
       rejected even if att_mtu is inconsistent with the PDU buffer bound. */
    att_mtu = ATT_MAX_PDU + 32;
    n = call_att(oversized, sizeof(oversized), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x01 && replies[0][1] == 0x16 &&
           replies[0][4] == 0x0d);
    assert(!prepare_active);
}

static void test_connection_reset_clears_att_state(void) {
    att_reset("StarryS31");
    uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
    uint16_t lens[ATT_MAX_REPLIES];
    struct att_event ev;

    uint8_t exchange[3] = {0x02, ATT_MAX_PDU, 0x00};
    int n = call_att(exchange, sizeof(exchange), replies, lens, &ev);
    assert(n == 1 && att_mtu == ATT_MAX_PDU);

    const uint8_t cccd_handles[3] = {
        HANDLE_CUSTOM_CCCD,
        HANDLE_HID_INPUT_REPORT_CCCD,
        HANDLE_HID_BOOT_INPUT_CCCD,
    };
    for (int i = 0; i < 3; i++) {
        uint8_t enable[5] = {0x12, (uint8_t)(cccd_handles[i] & 0xff),
                             (uint8_t)(cccd_handles[i] >> 8), 0x01, 0x00};
        n = call_att(enable, sizeof(enable), replies, lens, &ev);
        assert(n == 1 && replies[0][0] == 0x13);
    }
    assert(custom_notify_enabled && hid_input_notify_enabled &&
           hid_boot_input_notify_enabled);

    uint8_t prepare[8] = {0x16, HANDLE_CUSTOM_VALUE & 0xff,
                          HANDLE_CUSTOM_VALUE >> 8, 0x00, 0x00, 'a', 'b', 'c'};
    n = call_att(prepare, sizeof(prepare), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x17);
    assert(prepare_active && prepare_len == 3);

    att_reset_connection();
    assert(att_mtu == DEFAULT_MTU);
    assert(!custom_notify_enabled && !hid_input_notify_enabled &&
           !hid_boot_input_notify_enabled);
    assert(!prepare_active && prepare_len == 0);
    for (int i = 0; i < 3; i++) {
        int index = att_find(cccd_handles[i]);
        assert(index >= 0 && attrs[index].value_len == 2);
        assert(attrs[index].value[0] == 0 && attrs[index].value[1] == 0);
    }

    /* A pending prepare from the previous connection is never executed. */
    uint8_t execute[2] = {0x18, 0x01};
    n = call_att(execute, sizeof(execute), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x19);
    int custom = att_find(HANDLE_CUSTOM_VALUE);
    assert(custom >= 0 && attrs[custom].value_len == 13 &&
           memcmp(attrs[custom].value, "StarryS31 BLE", 13) == 0);

    /* Writes no longer emit notifications until the new client subscribes. */
    uint8_t write_value[6] = {0x12, HANDLE_CUSTOM_VALUE & 0xff,
                              HANDLE_CUSTOM_VALUE >> 8, 'x', 'y', 'z'};
    n = call_att(write_value, sizeof(write_value), replies, lens, &ev);
    assert(n == 1 && replies[0][0] == 0x13);
}

static void test_acl_credit_reset_and_handle_matching(void) {
    acl_configure_buffer(27, 7);
    acl_reset_connection(0x0040);
    assert(g_conn == 0x0040 && g_acl_mtu == 27 && g_acl_credits == 7);

    g_acl_credits = 0;
    acl_complete_packets(0x0041, 2);
    assert(g_acl_credits == 0);

    acl_reset_connection(0xffff);
    assert(g_conn == 0xffff && g_acl_credits == 7);
    acl_reset_connection(0x0055);
    assert(g_acl_credits == 7 && g_acl_credits == g_acl_credit_limit);
    acl_complete_packets(0x0055, 2);
    assert(g_acl_credits == 9);
    acl_complete_packets(0x0040, 3);
    assert(g_acl_credits == 9);

    acl_configure_buffer(0, 0);
    assert(g_acl_mtu == ACL_DEFAULT_MTU);
    assert(g_acl_credit_limit == ACL_DEFAULT_CREDITS);
    assert(g_acl_credits == ACL_DEFAULT_CREDITS);
}

int main(void) {
    test_smp_crypto();
    test_smp_key_distribution();
    test_service_discovery();
    test_reads();
    test_discover_characteristics_and_read_by_type();
    test_write_notify_and_prepare_write();
    test_hid_writes_and_cccds();
    test_write_read_only_rejected();
    test_exchange_mtu();
    test_prepare_write_bounds();
    test_connection_reset_clears_att_state();
    test_acl_credit_reset_and_handle_matching();
    puts("ble_peripheral host tests passed");
    return 0;
}
