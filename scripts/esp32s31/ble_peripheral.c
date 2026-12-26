/*
 * Minimal BLE peripheral for StarryOS on ESP32-S31 over /dev/hci0.
 *
 * Pure HCI/ATT protocol code is compiled without OS dependencies for the host
 * test (ble_peripheral_host_test.c).  The freestanding RV32 build uses raw
 * Linux syscalls to open /dev/hci0, configure connectable advertising, and
 * serve a small GATT database with a custom read/write/notify characteristic
 * plus a minimal HOGP keyboard service.
 */

#include <stddef.h>
#include <stdint.h>

#define ATTR_COUNT 40
#define ATTR_VALUE_MAX 128
#define ATT_MAX_PDU 128
#define ATT_MAX_REPLIES 4

#define SERVICE_GENERIC_ACCESS 0x1800
#define SERVICE_GENERIC_ATTRIBUTE 0x1801
#define SERVICE_DEVICE_INFORMATION 0x180a
#define SERVICE_CUSTOM 0xa000
#define SERVICE_HID 0x1812

#define UUID_PRIMARY_SERVICE 0x2800
#define UUID_CHARACTERISTIC 0x2803
#define UUID_CCCD 0x2902
#define UUID_REPORT_REFERENCE 0x2908
#define UUID_DEVICE_NAME 0x2a00
#define UUID_APPEARANCE 0x2a01
#define UUID_SERVICE_CHANGED 0x2a05
#define UUID_MANUFACTURER_NAME 0x2a29
#define UUID_MODEL_NUMBER 0x2a24
#define UUID_CUSTOM_CHAR 0xa001
#define UUID_HID_INFORMATION 0x2a4a
#define UUID_REPORT_MAP 0x2a4b
#define UUID_HID_CONTROL_POINT 0x2a4c
#define UUID_HID_REPORT 0x2a4d
#define UUID_PROTOCOL_MODE 0x2a4e
#define UUID_BOOT_KEYBOARD_INPUT_REPORT 0x2a22
#define UUID_BOOT_KEYBOARD_OUTPUT_REPORT 0x2a32

#define APPEARANCE_HID_KEYBOARD 0x03c1

#define HANDLE_DEVICE_NAME_VALUE 0x0003
#define HANDLE_APPEARANCE_VALUE 0x0005
#define HANDLE_CUSTOM_VALUE 0x0011
#define HANDLE_CUSTOM_CCCD 0x0012
#define HANDLE_HID_SERVICE 0x0013
#define HANDLE_HID_INFORMATION_VALUE 0x0015
#define HANDLE_REPORT_MAP_VALUE 0x0017
#define HANDLE_HID_CONTROL_POINT_VALUE 0x0019
#define HANDLE_PROTOCOL_MODE_VALUE 0x001b
#define HANDLE_HID_INPUT_REPORT_VALUE 0x001d
#define HANDLE_HID_INPUT_REPORT_CCCD 0x001f
#define HANDLE_HID_OUTPUT_REPORT_VALUE 0x0021
#define HANDLE_HID_BOOT_INPUT_VALUE 0x0024
#define HANDLE_HID_BOOT_INPUT_CCCD 0x0025
#define HANDLE_HID_BOOT_OUTPUT_VALUE 0x0027

#define HID_REPORT_ID_KEYBOARD 0x00
#define HID_REPORT_TYPE_INPUT 0x01
#define HID_REPORT_TYPE_OUTPUT 0x02

#define ATT_CID 0x0004
#define SMP_CID 0x0006
#define DEFAULT_MTU 23
#define SERVER_MTU 128

enum cccd_kind {
    CCCD_NONE = 0,
    CCCD_SERVICE_CHANGED = 1,
    CCCD_CUSTOM = 2,
    CCCD_HID_INPUT = 3,
    CCCD_HID_BOOT_INPUT = 4,
};

struct attr {
    uint16_t handle;
    uint16_t uuid;
    uint16_t value_len;
    uint8_t value[ATTR_VALUE_MAX];
    uint8_t writable;
    uint8_t custom;
    uint8_t cccd;
};

struct att_event {
    int write_seen;
    uint16_t write_handle;
    uint16_t write_len;
    uint8_t write_data[ATTR_VALUE_MAX];
    int notify_changed;
    uint16_t notify_handle;
    int notify_enabled;
    int hid_input_notify_changed;
};

static struct attr attrs[ATTR_COUNT];
static int attr_count;
static uint16_t att_mtu;
static int custom_notify_enabled;
static int hid_input_notify_enabled;
static int hid_boot_input_notify_enabled;
static int prepare_active;
static uint16_t prepare_handle;
static uint16_t prepare_len;
static uint8_t prepare_data[ATTR_VALUE_MAX];

static void ble_memcpy(void *dst, const void *src, uint32_t len) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (len--) {
        *d++ = *s++;
    }
}

static void ble_memset(void *dst, uint8_t value, uint32_t len) {
    uint8_t *d = (uint8_t *)dst;
    while (len--) {
        *d++ = value;
    }
}

static int ble_memcmp(const void *a, const void *b, uint32_t len) {
    const uint8_t *x = (const uint8_t *)a;
    const uint8_t *y = (const uint8_t *)b;
    while (len--) {
        if (*x != *y) {
            return (int)*x - (int)*y;
        }
        x++;
        y++;
    }
    return 0;
}

static uint32_t ble_strlen(const char *s) {
    uint32_t len = 0;
    while (s[len] != 0) {
        len++;
    }
    return len;
}


static void add_attr(uint16_t handle, uint16_t uuid, const uint8_t *value,
                     uint16_t len, int writable, int custom, int cccd) {
    if (attr_count >= ATTR_COUNT) {
        return;
    }
    struct attr *a = &attrs[attr_count++];
    ble_memset(a, 0, sizeof(*a));
    a->handle = handle;
    a->uuid = uuid;
    a->value_len = len > ATTR_VALUE_MAX ? ATTR_VALUE_MAX : len;
    ble_memcpy(a->value, value, a->value_len);
    a->writable = (uint8_t)writable;
    a->custom = (uint8_t)custom;
    a->cccd = (uint8_t)cccd;
}

static void add_char_decl(uint16_t handle, uint8_t properties, uint16_t value_handle,
                          uint16_t uuid) {
    uint8_t value[5];
    value[0] = properties;
    value[1] = (uint8_t)(value_handle & 0xff);
    value[2] = (uint8_t)(value_handle >> 8);
    value[3] = (uint8_t)(uuid & 0xff);
    value[4] = (uint8_t)(uuid >> 8);
    add_attr(handle, UUID_CHARACTERISTIC, value, 5, 0, 0, 0);
}

static void add_service(uint16_t handle, uint16_t uuid) {
    uint8_t value[2];
    value[0] = (uint8_t)(uuid & 0xff);
    value[1] = (uint8_t)(uuid >> 8);
    add_attr(handle, UUID_PRIMARY_SERVICE, value, 2, 0, 0, 0);
}

/* Standard boot keyboard report descriptor without Report IDs. */
static const uint8_t hid_report_map[] = {
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07,
    0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xc0,
};

static void add_report_reference(uint16_t handle, uint8_t report_id, uint8_t report_type) {
    uint8_t value[2] = {report_id, report_type};
    add_attr(handle, UUID_REPORT_REFERENCE, value, 2, 0, 0, CCCD_NONE);
}

static void add_cccd(uint16_t handle, uint8_t kind) {
    uint8_t value[2] = {0, 0};
    add_attr(handle, UUID_CCCD, value, 2, 1, 0, kind);
}

static void att_reset_connection(void) {
    att_mtu = DEFAULT_MTU;
    custom_notify_enabled = 0;
    hid_input_notify_enabled = 0;
    hid_boot_input_notify_enabled = 0;
    prepare_active = 0;
    prepare_handle = 0;
    prepare_len = 0;
    for (int i = 0; i < attr_count; i++) {
        if (attrs[i].cccd != CCCD_NONE) {
            attrs[i].value[0] = 0;
            attrs[i].value[1] = 0;
            attrs[i].value_len = 2;
        }
    }
}

static void att_reset(const char *device_name) {
    attr_count = 0;
    att_reset_connection();

    /* Generic Access (0x1800). */
    add_service(0x0001, SERVICE_GENERIC_ACCESS);
    add_char_decl(0x0002, 0x02, HANDLE_DEVICE_NAME_VALUE, UUID_DEVICE_NAME);
    add_attr(HANDLE_DEVICE_NAME_VALUE, UUID_DEVICE_NAME,
             (const uint8_t *)device_name, (uint16_t)ble_strlen(device_name), 0, 0, 0);
    add_char_decl(0x0004, 0x02, HANDLE_APPEARANCE_VALUE, UUID_APPEARANCE);
    {
        uint8_t appearance[2] = {(uint8_t)(APPEARANCE_HID_KEYBOARD & 0xff),
                                 (uint8_t)(APPEARANCE_HID_KEYBOARD >> 8)};
        add_attr(HANDLE_APPEARANCE_VALUE, UUID_APPEARANCE, appearance, 2, 0, 0, 0);
    }

    /* Generic Attribute (0x1801). */
    add_service(0x0006, SERVICE_GENERIC_ATTRIBUTE);
    add_char_decl(0x0007, 0x20, 0x0008, UUID_SERVICE_CHANGED);
    {
        uint8_t changed[4] = {0, 0, 0, 0};
        add_attr(0x0008, UUID_SERVICE_CHANGED, changed, 4, 0, 0, 0);
    }
    add_cccd(0x0009, CCCD_SERVICE_CHANGED);

    /* Device Information (0x180A). */
    add_service(0x000a, SERVICE_DEVICE_INFORMATION);
    add_char_decl(0x000b, 0x02, 0x000c, UUID_MANUFACTURER_NAME);
    add_attr(0x000c, UUID_MANUFACTURER_NAME, (const uint8_t *)"Starry", 6, 0, 0, 0);
    add_char_decl(0x000d, 0x02, 0x000e, UUID_MODEL_NUMBER);
    add_attr(0x000e, UUID_MODEL_NUMBER, (const uint8_t *)"ESP32-S31", 9, 0, 0, 0);

    /* Custom service (0xA000) with read/write/notify characteristic (0xA001). */
    add_service(0x000f, SERVICE_CUSTOM);
    add_char_decl(0x0010, 0x1a, HANDLE_CUSTOM_VALUE, UUID_CUSTOM_CHAR);
    add_attr(HANDLE_CUSTOM_VALUE, UUID_CUSTOM_CHAR,
             (const uint8_t *)"StarryS31 BLE", (uint16_t)ble_strlen("StarryS31 BLE"), 1, 1, 0);
    add_cccd(HANDLE_CUSTOM_CCCD, CCCD_CUSTOM);

    /* HID over GATT keyboard service (0x1812). */
    add_service(HANDLE_HID_SERVICE, SERVICE_HID);
    add_char_decl(0x0014, 0x02, HANDLE_HID_INFORMATION_VALUE, UUID_HID_INFORMATION);
    {
        uint8_t info[4] = {0x11, 0x01, 0x00, 0x02}; /* bcdHID 1.11, US, NormallyConnectable */
        add_attr(HANDLE_HID_INFORMATION_VALUE, UUID_HID_INFORMATION, info, 4, 0, 0, 0);
    }
    add_char_decl(0x0016, 0x02, HANDLE_REPORT_MAP_VALUE, UUID_REPORT_MAP);
    add_attr(HANDLE_REPORT_MAP_VALUE, UUID_REPORT_MAP, hid_report_map,
             (uint16_t)sizeof(hid_report_map), 0, 0, 0);
    add_char_decl(0x0018, 0x04, HANDLE_HID_CONTROL_POINT_VALUE, UUID_HID_CONTROL_POINT);
    {
        uint8_t control_point = 0;
        add_attr(HANDLE_HID_CONTROL_POINT_VALUE, UUID_HID_CONTROL_POINT,
                 &control_point, 1, 1, 0, 0);
    }
    add_char_decl(0x001a, 0x06, HANDLE_PROTOCOL_MODE_VALUE, UUID_PROTOCOL_MODE);
    {
        uint8_t protocol_mode = 0x01; /* Report Protocol */
        add_attr(HANDLE_PROTOCOL_MODE_VALUE, UUID_PROTOCOL_MODE, &protocol_mode, 1, 1, 0, 0);
    }
    add_char_decl(0x001c, 0x12, HANDLE_HID_INPUT_REPORT_VALUE, UUID_HID_REPORT);
    {
        uint8_t input_report[8] = {0};
        add_attr(HANDLE_HID_INPUT_REPORT_VALUE, UUID_HID_REPORT, input_report, 8, 0, 0, 0);
    }
    add_report_reference(0x001e, HID_REPORT_ID_KEYBOARD, HID_REPORT_TYPE_INPUT);
    add_cccd(HANDLE_HID_INPUT_REPORT_CCCD, CCCD_HID_INPUT);
    add_char_decl(0x0020, 0x0e, HANDLE_HID_OUTPUT_REPORT_VALUE, UUID_HID_REPORT);
    {
        uint8_t output_report = 0;
        add_attr(HANDLE_HID_OUTPUT_REPORT_VALUE, UUID_HID_REPORT,
                 &output_report, 1, 1, 0, 0);
    }
    add_report_reference(0x0022, HID_REPORT_ID_KEYBOARD, HID_REPORT_TYPE_OUTPUT);
    add_char_decl(0x0023, 0x12, HANDLE_HID_BOOT_INPUT_VALUE,
                  UUID_BOOT_KEYBOARD_INPUT_REPORT);
    {
        uint8_t boot_input[8] = {0};
        add_attr(HANDLE_HID_BOOT_INPUT_VALUE, UUID_BOOT_KEYBOARD_INPUT_REPORT,
                 boot_input, 8, 0, 0, 0);
    }
    add_cccd(HANDLE_HID_BOOT_INPUT_CCCD, CCCD_HID_BOOT_INPUT);
    add_char_decl(0x0026, 0x0e, HANDLE_HID_BOOT_OUTPUT_VALUE,
                  UUID_BOOT_KEYBOARD_OUTPUT_REPORT);
    {
        uint8_t boot_output = 0;
        add_attr(HANDLE_HID_BOOT_OUTPUT_VALUE, UUID_BOOT_KEYBOARD_OUTPUT_REPORT,
                 &boot_output, 1, 1, 0, 0);
    }
}

static int att_find(uint16_t handle) {
    for (int i = 0; i < attr_count; i++) {
        if (attrs[i].handle == handle) {
            return i;
        }
    }
    return -1;
}

static uint16_t att_group_end(int index) {
    for (int i = index + 1; i < attr_count; i++) {
        if (attrs[i].uuid == UUID_PRIMARY_SERVICE) {
            return (uint16_t)(attrs[i].handle - 1);
        }
    }
    return attrs[attr_count - 1].handle;
}

static void att_emit(uint8_t replies[][ATT_MAX_PDU], uint16_t *reply_lens, int *out_count,
                     int max_replies, const uint8_t *pdu, uint16_t len) {
    if (*out_count >= max_replies || len > ATT_MAX_PDU) {
        return;
    }
    ble_memcpy(replies[*out_count], pdu, len);
    reply_lens[*out_count] = len;
    (*out_count)++;
}

static void att_error(uint8_t replies[][ATT_MAX_PDU], uint16_t *reply_lens, int *out_count,
                      int max_replies, uint8_t request, uint16_t handle, uint8_t code) {
    uint8_t pdu[5];
    pdu[0] = 0x01;
    pdu[1] = request;
    pdu[2] = (uint8_t)(handle & 0xff);
    pdu[3] = (uint8_t)(handle >> 8);
    pdu[4] = code;
    att_emit(replies, reply_lens, out_count, max_replies, pdu, 5);
}

static void att_record_write(struct att_event *ev, uint16_t handle, const uint8_t *data,
                             uint16_t len) {
    if (!ev) {
        return;
    }
    ev->write_seen = 1;
    ev->write_handle = handle;
    ev->write_len = len > ATTR_VALUE_MAX ? ATTR_VALUE_MAX : len;
    ble_memcpy(ev->write_data, data, ev->write_len);
}

static void att_apply_value(uint16_t handle, const uint8_t *data, uint16_t len,
                            struct att_event *ev, uint8_t replies[][ATT_MAX_PDU],
                            uint16_t *reply_lens, int *out_count, int max_replies) {
    int index = att_find(handle);
    if (index < 0) {
        return;
    }
    struct attr *a = &attrs[index];
    uint16_t copy_len = len > ATTR_VALUE_MAX ? ATTR_VALUE_MAX : len;
    ble_memcpy(a->value, data, copy_len);
    a->value_len = copy_len;
    att_record_write(ev, handle, data, copy_len);
    if (a->cccd != CCCD_NONE) {
        int enabled = copy_len >= 2 && (data[0] & 1) != 0;
        switch (a->cccd) {
        case CCCD_CUSTOM:
            custom_notify_enabled = enabled;
            break;
        case CCCD_HID_INPUT:
            hid_input_notify_enabled = enabled;
            break;
        case CCCD_HID_BOOT_INPUT:
            hid_boot_input_notify_enabled = enabled;
            break;
        default:
            break;
        }
        if (a->cccd == CCCD_CUSTOM || a->cccd == CCCD_HID_INPUT ||
            a->cccd == CCCD_HID_BOOT_INPUT) {
            if (ev) {
                ev->notify_changed = 1;
                ev->notify_handle = handle;
                ev->notify_enabled = enabled;
                ev->hid_input_notify_changed =
                    a->cccd == CCCD_HID_INPUT || a->cccd == CCCD_HID_BOOT_INPUT;
            }
        }
    }
    if (a->custom && custom_notify_enabled) {
        uint16_t max = att_mtu > 3 ? (uint16_t)(att_mtu - 3) : 0;
        uint16_t take = copy_len < max ? copy_len : max;
        uint8_t note[ATT_MAX_PDU];
        note[0] = 0x1b;
        note[1] = (uint8_t)(handle & 0xff);
        note[2] = (uint8_t)(handle >> 8);
        ble_memcpy(&note[3], data, take);
        att_emit(replies, reply_lens, out_count, max_replies, note, (uint16_t)(3 + take));
    }
}

static int att_handle(const uint8_t *req, uint16_t req_len,
                      uint8_t replies[][ATT_MAX_PDU], uint16_t *reply_lens,
                      int max_replies, struct att_event *ev) {
    int out_count = 0;
    if (ev) {
        ble_memset(ev, 0, sizeof(*ev));
    }
    if (req_len == 0) {
        return 0;
    }
    uint8_t opcode = req[0];
    uint16_t mtu = att_mtu;
    if (req_len > mtu) {
        att_error(replies, reply_lens, &out_count, max_replies, opcode, 0, 0x04);
        return out_count;
    }

    switch (opcode) {
    case 0x02: { /* Exchange MTU */
        if (req_len < 3) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x02, 0, 0x04);
            break;
        }
        uint16_t client = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        if (client < DEFAULT_MTU) {
            client = DEFAULT_MTU;
        }
        if (client > SERVER_MTU) {
            client = SERVER_MTU;
        }
        att_mtu = client;
        uint8_t resp[3] = {0x03, (uint8_t)(SERVER_MTU & 0xff), (uint8_t)(SERVER_MTU >> 8)};
        att_emit(replies, reply_lens, &out_count, max_replies, resp, 3);
        break;
    }
    case 0x04: { /* Find Information */
        if (req_len < 5) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x04, 0, 0x01);
            break;
        }
        uint16_t start = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t end = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        if (start > end) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x04, start, 0x01);
            break;
        }
        uint8_t resp[ATT_MAX_PDU];
        uint16_t len = 0;
        resp[len++] = 0x05;
        resp[len++] = 0x01;
        for (int i = 0; i < attr_count; i++) {
            if (attrs[i].handle < start || attrs[i].handle > end) {
                continue;
            }
            if (len + 4 > mtu) {
                break;
            }
            resp[len++] = (uint8_t)(attrs[i].handle & 0xff);
            resp[len++] = (uint8_t)(attrs[i].handle >> 8);
            resp[len++] = (uint8_t)(attrs[i].uuid & 0xff);
            resp[len++] = (uint8_t)(attrs[i].uuid >> 8);
        }
        if (len == 2) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x04, start, 0x0a);
        } else {
            att_emit(replies, reply_lens, &out_count, max_replies, resp, len);
        }
        break;
    }
    case 0x06: { /* Find By Type Value */
        if (req_len < 7) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x06, 0, 0x01);
            break;
        }
        uint16_t start = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t end = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        uint16_t type = (uint16_t)(req[5] | ((uint16_t)req[6] << 8));
        const uint8_t *value = &req[7];
        uint16_t value_len = (uint16_t)(req_len - 7);
        uint8_t resp[ATT_MAX_PDU];
        uint16_t len = 1;
        resp[0] = 0x07;
        for (int i = 0; i < attr_count; i++) {
            if (attrs[i].handle < start || attrs[i].handle > end) {
                continue;
            }
            if (attrs[i].uuid != type || attrs[i].value_len != value_len ||
                ble_memcmp(attrs[i].value, value, value_len) != 0) {
                continue;
            }
            if (len + 4 > mtu) {
                break;
            }
            uint16_t group_end = attrs[i].uuid == UUID_PRIMARY_SERVICE ? att_group_end(i)
                                                                       : attrs[i].handle;
            resp[len++] = (uint8_t)(attrs[i].handle & 0xff);
            resp[len++] = (uint8_t)(attrs[i].handle >> 8);
            resp[len++] = (uint8_t)(group_end & 0xff);
            resp[len++] = (uint8_t)(group_end >> 8);
        }
        if (len == 1) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x06, start, 0x0a);
        } else {
            att_emit(replies, reply_lens, &out_count, max_replies, resp, len);
        }
        break;
    }
    case 0x08: { /* Read By Type */
        if (req_len < 7) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x08, 0, 0x01);
            break;
        }
        uint16_t start = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t end = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        uint16_t type = (uint16_t)(req[5] | ((uint16_t)req[6] << 8));
        if (start > end) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x08, start, 0x01);
            break;
        }
        uint8_t resp[ATT_MAX_PDU];
        uint16_t len = 2;
        uint16_t entry_len = 0;
        for (int i = 0; i < attr_count; i++) {
            if (attrs[i].handle < start || attrs[i].handle > end ||
                attrs[i].uuid != type) {
                continue;
            }
            uint16_t this_len = (uint16_t)(2 + attrs[i].value_len);
            if (entry_len == 0) {
                entry_len = this_len;
                if (2 + entry_len > mtu) {
                    break;
                }
                resp[0] = 0x09;
                resp[1] = (uint8_t)entry_len;
                len = 2;
            } else if (this_len != entry_len) {
                continue;
            }
            if (len + this_len > mtu) {
                break;
            }
            resp[len++] = (uint8_t)(attrs[i].handle & 0xff);
            resp[len++] = (uint8_t)(attrs[i].handle >> 8);
            ble_memcpy(&resp[len], attrs[i].value, attrs[i].value_len);
            len = (uint16_t)(len + attrs[i].value_len);
        }
        if (entry_len == 0) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x08, start, 0x0a);
        } else {
            att_emit(replies, reply_lens, &out_count, max_replies, resp, len);
        }
        break;
    }
    case 0x0a: { /* Read Request */
        if (req_len < 3) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0a, 0, 0x01);
            break;
        }
        uint16_t handle = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        int index = att_find(handle);
        if (index < 0) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0a, handle, 0x01);
            break;
        }
        uint16_t max = mtu > 1 ? (uint16_t)(mtu - 1) : 0;
        uint16_t take = attrs[index].value_len < max ? attrs[index].value_len : max;
        uint8_t resp[ATT_MAX_PDU];
        resp[0] = 0x0b;
        ble_memcpy(&resp[1], attrs[index].value, take);
        att_emit(replies, reply_lens, &out_count, max_replies, resp, (uint16_t)(1 + take));
        break;
    }
    case 0x0c: { /* Read Blob Request */
        if (req_len < 5) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0c, 0, 0x01);
            break;
        }
        uint16_t handle = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t offset = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        int index = att_find(handle);
        if (index < 0) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0c, handle, 0x01);
            break;
        }
        if (offset > attrs[index].value_len) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0c, handle, 0x07);
            break;
        }
        uint16_t max = mtu > 1 ? (uint16_t)(mtu - 1) : 0;
        uint16_t remain = (uint16_t)(attrs[index].value_len - offset);
        uint16_t take = remain < max ? remain : max;
        uint8_t resp[ATT_MAX_PDU];
        resp[0] = 0x0d;
        ble_memcpy(&resp[1], &attrs[index].value[offset], take);
        att_emit(replies, reply_lens, &out_count, max_replies, resp, (uint16_t)(1 + take));
        break;
    }
    case 0x0e: { /* Read Multiple */
        if (req_len < 5 || ((req_len - 1) % 2) != 0) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x0e, 0, 0x01);
            break;
        }
        uint8_t resp[ATT_MAX_PDU];
        uint16_t len = 1;
        resp[0] = 0x0f;
        for (uint16_t pos = 1; pos + 1 < req_len; pos += 2) {
            uint16_t handle = (uint16_t)(req[pos] | ((uint16_t)req[pos + 1] << 8));
            int index = att_find(handle);
            if (index < 0) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x0e, handle, 0x01);
                len = 0;
                break;
            }
            if (len + attrs[index].value_len > mtu) {
                break;
            }
            ble_memcpy(&resp[len], attrs[index].value, attrs[index].value_len);
            len = (uint16_t)(len + attrs[index].value_len);
        }
        if (len != 0) {
            att_emit(replies, reply_lens, &out_count, max_replies, resp, len);
        }
        break;
    }
    case 0x10: { /* Read By Group Type */
        if (req_len < 7) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x10, 0, 0x01);
            break;
        }
        uint16_t start = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t end = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        uint16_t group_type = (uint16_t)(req[5] | ((uint16_t)req[6] << 8));
        if (start > end) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x10, start, 0x01);
            break;
        }
        if (group_type != UUID_PRIMARY_SERVICE) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x10, start, 0x10);
            break;
        }
        uint8_t resp[ATT_MAX_PDU];
        uint16_t len = 2;
        int added = 0;
        for (int i = 0; i < attr_count; i++) {
            if (attrs[i].handle < start || attrs[i].handle > end ||
                attrs[i].uuid != group_type) {
                continue;
            }
            if (len + 6 > mtu) {
                break;
            }
            if (!added) {
                resp[0] = 0x11;
                resp[1] = 6;
            }
            uint16_t group_end = att_group_end(i);
            resp[len++] = (uint8_t)(attrs[i].handle & 0xff);
            resp[len++] = (uint8_t)(attrs[i].handle >> 8);
            resp[len++] = (uint8_t)(group_end & 0xff);
            resp[len++] = (uint8_t)(group_end >> 8);
            resp[len++] = attrs[i].value[0];
            resp[len++] = attrs[i].value[1];
            added = 1;
        }
        if (!added) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x10, start, 0x0a);
        } else {
            att_emit(replies, reply_lens, &out_count, max_replies, resp, len);
        }
        break;
    }
    case 0x12:   /* Write Request */
    case 0x52: { /* Write Command */
        int respond = opcode == 0x12;
        if (req_len < 3) {
            if (respond) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x12, 0, 0x01);
            }
            break;
        }
        uint16_t handle = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        const uint8_t *data = &req[3];
        uint16_t data_len = (uint16_t)(req_len - 3);
        int index = att_find(handle);
        if (index < 0) {
            if (respond) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x12, handle, 0x01);
            }
            break;
        }
        if (!attrs[index].writable) {
            if (respond) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x12, handle, 0x03);
            }
            break;
        }
        if (data_len > ATTR_VALUE_MAX) {
            if (respond) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x12, handle, 0x0d);
            }
            break;
        }
        if (respond) {
            uint8_t ack[1] = {0x13};
            att_emit(replies, reply_lens, &out_count, max_replies, ack, 1);
        }
        att_apply_value(handle, data, data_len, ev, replies, reply_lens, &out_count,
                        max_replies);
        break;
    }
    case 0x16: { /* Prepare Write Request */
        if (req_len < 5) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x16, 0, 0x01);
            break;
        }
        uint16_t handle = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
        uint16_t offset = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
        const uint8_t *data = &req[5];
        uint16_t data_len = (uint16_t)(req_len - 5);
        if ((uint32_t)5 + data_len > ATT_MAX_PDU) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x16, handle, 0x0d);
            break;
        }
        int index = att_find(handle);
        if (index < 0) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x16, handle, 0x01);
            break;
        }
        if (!attrs[index].writable) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x16, handle, 0x03);
            break;
        }
        if (prepare_active) {
            if (offset != prepare_len || prepare_handle != handle ||
                (uint32_t)offset + data_len > ATTR_VALUE_MAX) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x16, handle, 0x09);
                break;
            }
        } else {
            if (offset != 0 || data_len > ATTR_VALUE_MAX) {
                att_error(replies, reply_lens, &out_count, max_replies, 0x16, handle, 0x09);
                break;
            }
            prepare_handle = handle;
        }
        ble_memcpy(&prepare_data[offset], data, data_len);
        prepare_len = (uint16_t)(offset + data_len);
        prepare_active = 1;
        uint8_t resp[ATT_MAX_PDU];
        resp[0] = 0x17;
        resp[1] = (uint8_t)(handle & 0xff);
        resp[2] = (uint8_t)(handle >> 8);
        resp[3] = (uint8_t)(offset & 0xff);
        resp[4] = (uint8_t)(offset >> 8);
        ble_memcpy(&resp[5], data, data_len);
        att_emit(replies, reply_lens, &out_count, max_replies, resp, (uint16_t)(5 + data_len));
        break;
    }
    case 0x18: { /* Execute Write Request */
        if (req_len < 2) {
            att_error(replies, reply_lens, &out_count, max_replies, 0x18, 0, 0x01);
            break;
        }
        int execute = req[1] == 0x01;
        uint8_t resp[1] = {0x19};
        att_emit(replies, reply_lens, &out_count, max_replies, resp, 1);
        if (execute && prepare_active) {
            int index = att_find(prepare_handle);
            if (index >= 0 && attrs[index].writable) {
                att_apply_value(prepare_handle, prepare_data, prepare_len, ev, replies,
                                reply_lens, &out_count, max_replies);
            }
        }
        prepare_active = 0;
        prepare_len = 0;
        break;
    }
    default:
        att_error(replies, reply_lens, &out_count, max_replies, opcode, 0, 0x06);
        break;
    }
    return out_count;
}

/* ---------- Legacy SMP crypto (Bluetooth little-endian AES) ---------- */

static const uint8_t aes_sbox[256] = {
    0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
    0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0, 0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
    0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
    0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
    0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0, 0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
    0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
    0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
    0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5, 0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
    0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
    0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88, 0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
    0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c, 0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
    0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
    0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
    0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e, 0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
    0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
    0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68, 0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
};

static uint8_t aes_xtime(uint8_t value) {
    return (uint8_t)((value << 1) ^ ((value & 0x80) ? 0x1b : 0x00));
}

static void aes_key_expand(const uint8_t key[16], uint8_t round_keys[176]) {
    ble_memcpy(round_keys, key, 16);
    uint8_t rcon = 1;
    for (int i = 16; i < 176; i += 4) {
        uint8_t t0 = round_keys[i - 4];
        uint8_t t1 = round_keys[i - 3];
        uint8_t t2 = round_keys[i - 2];
        uint8_t t3 = round_keys[i - 1];
        if ((i % 16) == 0) {
            uint8_t tmp = t0;
            t0 = (uint8_t)(aes_sbox[t1] ^ rcon);
            t1 = aes_sbox[t2];
            t2 = aes_sbox[t3];
            t3 = aes_sbox[tmp];
            rcon = aes_xtime(rcon);
        }
        round_keys[i] = (uint8_t)(round_keys[i - 16] ^ t0);
        round_keys[i + 1] = (uint8_t)(round_keys[i - 15] ^ t1);
        round_keys[i + 2] = (uint8_t)(round_keys[i - 14] ^ t2);
        round_keys[i + 3] = (uint8_t)(round_keys[i - 13] ^ t3);
    }
}

static void aes_add_round_key(uint8_t state[16], const uint8_t *key) {
    for (int i = 0; i < 16; i++) {
        state[i] ^= key[i];
    }
}

static void aes_sub_bytes(uint8_t state[16]) {
    for (int i = 0; i < 16; i++) {
        state[i] = aes_sbox[state[i]];
    }
}

static void aes_shift_rows(uint8_t state[16]) {
    uint8_t t;
    t = state[1];
    state[1] = state[5];
    state[5] = state[9];
    state[9] = state[13];
    state[13] = t;

    t = state[2];
    state[2] = state[10];
    state[10] = t;
    t = state[6];
    state[6] = state[14];
    state[14] = t;

    t = state[15];
    state[15] = state[11];
    state[11] = state[7];
    state[7] = state[3];
    state[3] = t;
}

static void aes_mix_columns(uint8_t state[16]) {
    for (int c = 0; c < 4; c++) {
        uint8_t *col = &state[4 * c];
        uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
        uint8_t t = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
        col[0] = (uint8_t)(a0 ^ t ^ aes_xtime((uint8_t)(a0 ^ a1)));
        col[1] = (uint8_t)(a1 ^ t ^ aes_xtime((uint8_t)(a1 ^ a2)));
        col[2] = (uint8_t)(a2 ^ t ^ aes_xtime((uint8_t)(a2 ^ a3)));
        col[3] = (uint8_t)(a3 ^ t ^ aes_xtime((uint8_t)(a3 ^ a0)));
    }
}

static void aes128_encrypt_block(const uint8_t input[16], const uint8_t key[16],
                                 uint8_t output[16]) {
    uint8_t round_keys[176];
    uint8_t state[16];
    aes_key_expand(key, round_keys);
    ble_memcpy(state, input, 16);
    aes_add_round_key(state, round_keys);
    for (int round = 1; round < 10; round++) {
        aes_sub_bytes(state);
        aes_shift_rows(state);
        aes_mix_columns(state);
        aes_add_round_key(state, &round_keys[round * 16]);
    }
    aes_sub_bytes(state);
    aes_shift_rows(state);
    aes_add_round_key(state, &round_keys[160]);
    ble_memcpy(output, state, 16);
}

/* Bluetooth security function e(k, plaintext) with LS-byte-first arrays. */
static void smp_e(const uint8_t key[16], const uint8_t plaintext[16], uint8_t output[16]) {
    uint8_t key_be[16], input_be[16], output_be[16];
    for (int i = 0; i < 16; i++) {
        key_be[i] = key[15 - i];
        input_be[i] = plaintext[15 - i];
    }
    aes128_encrypt_block(input_be, key_be, output_be);
    for (int i = 0; i < 16; i++) {
        output[i] = output_be[15 - i];
    }
}

static void smp_c1(const uint8_t k[16], const uint8_t r[16], const uint8_t preq[7],
                   const uint8_t pres[7], uint8_t iat, const uint8_t ia[6],
                   uint8_t rat, const uint8_t ra[6], uint8_t out[16]) {
    uint8_t p1[16], p2[16], tmp[16];
    p1[0] = iat;
    p1[1] = rat;
    ble_memcpy(&p1[2], preq, 7);
    ble_memcpy(&p1[9], pres, 7);
    ble_memcpy(p2, ra, 6);
    ble_memcpy(&p2[6], ia, 6);
    ble_memset(&p2[12], 0, 4);
    for (int i = 0; i < 16; i++) {
        tmp[i] = (uint8_t)(r[i] ^ p1[i]);
    }
    smp_e(k, tmp, tmp);
    for (int i = 0; i < 16; i++) {
        tmp[i] ^= p2[i];
    }
    smp_e(k, tmp, out);
}

static void smp_s1(const uint8_t k[16], const uint8_t r1[16], const uint8_t r2[16],
                   uint8_t out[16]) {
    uint8_t tmp[16];
    ble_memcpy(tmp, r2, 8);
    ble_memcpy(&tmp[8], r1, 8);
    smp_e(k, tmp, out);
}

/* Legacy Just Works bonding keys.  This prototype derives deterministic keys
 * from the public device address so a bond survives a board reboot without
 * writable key storage; the keys are therefore predictable and suitable only
 * for bring-up.  Production firmware needs protected persistent storage. */
struct smp_bond_keys {
    uint8_t ltk[16];
    uint8_t rand[8];
    uint16_t ediv;
    uint8_t irk[16];
};

struct smp_key_pdu {
    uint8_t len;
    uint8_t data[17];
};

static uint64_t smp_fixed_next(uint64_t *state) {
    uint64_t x = *state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    return x * 0x2545f4914f6cdd1dULL;
}

static void smp_fixed_fill(uint8_t *out, uint32_t len, uint64_t *state) {
    uint32_t off = 0;
    while (off < len) {
        uint64_t value = smp_fixed_next(state);
        for (int i = 0; i < 8 && off < len; i++, off++) {
            out[off] = (uint8_t)(value >> (i * 8));
        }
    }
}

static void smp_derive_fixed_bond_keys(const uint8_t own_addr[6],
                                       struct smp_bond_keys *keys) {
    uint64_t state = 0x6a09e667f3bcc909ULL;
    for (int i = 0; i < 6; i++) {
        state ^= own_addr[i];
        state = state * 0x9e3779b97f4a7c15ULL + 0xd1b54a32d192ed03ULL;
    }
    smp_fixed_fill(keys->ltk, 16, &state);
    smp_fixed_fill(keys->rand, 8, &state);
    uint8_t ediv_bytes[2];
    smp_fixed_fill(ediv_bytes, 2, &state);
    keys->ediv = (uint16_t)(ediv_bytes[0] | ((uint16_t)ediv_bytes[1] << 8));
    if (keys->ediv == 0) {
        keys->ediv = 0x4d48;
    }
    int rand_zero = 1;
    for (int i = 0; i < 8; i++) {
        if (keys->rand[i] != 0) {
            rand_zero = 0;
        }
    }
    if (rand_zero) {
        keys->rand[0] = 0xa5;
    }
    smp_fixed_fill(keys->irk, 16, &state);
    int irk_zero = 1;
    for (int i = 0; i < 16; i++) {
        if (keys->irk[i] != 0) {
            irk_zero = 0;
        }
    }
    if (irk_zero) {
        keys->irk[0] = 0x5a;
    }
}

static uint8_t smp_pairing_responder_key_dist(uint8_t req_auth, uint8_t req_rkey) {
    if ((req_auth & 0x01) == 0) {
        return 0;
    }
    /* EncKey (LTK/EDIV/Rand) and, when requested, IdKey (IRK + identity address). */
    return (uint8_t)(req_rkey & 0x03);
}

static void smp_build_pairing_response(const uint8_t req[7], uint8_t rsp[7]) {
    uint8_t bond = (req[3] & 0x01) != 0;
    uint8_t max_key = req[4] < 0x10 ? req[4] : 0x10;
    rsp[0] = 0x02;
    rsp[1] = 0x03; /* NoInputNoOutput */
    rsp[2] = 0x00; /* OOB not present */
    rsp[3] = bond ? 0x01 : 0x00; /* Just Works, legacy, bonding */
    rsp[4] = max_key;
    rsp[5] = 0x00; /* no initiator keys requested from the central */
    rsp[6] = smp_pairing_responder_key_dist(req[3], req[6]);
}

static int smp_build_bond_key_pdus(const struct smp_bond_keys *keys,
                                   const uint8_t own_addr[6], uint8_t key_dist,
                                   struct smp_key_pdu out[4]) {
    int count = 0;
    if ((key_dist & 0x01) != 0) {
        out[count].len = 17;
        out[count].data[0] = 0x06; /* Encryption Information */
        ble_memcpy(&out[count].data[1], keys->ltk, 16);
        count++;
        out[count].len = 11;
        out[count].data[0] = 0x07; /* Master Identification */
        out[count].data[1] = (uint8_t)(keys->ediv & 0xff);
        out[count].data[2] = (uint8_t)(keys->ediv >> 8);
        ble_memcpy(&out[count].data[3], keys->rand, 8);
        count++;
    }
    if ((key_dist & 0x02) != 0) {
        out[count].len = 17;
        out[count].data[0] = 0x08; /* Identity Information */
        ble_memcpy(&out[count].data[1], keys->irk, 16);
        count++;
        out[count].len = 8;
        out[count].data[0] = 0x09; /* Identity Address Information */
        out[count].data[1] = 0x00; /* public address */
        ble_memcpy(&out[count].data[2], own_addr, 6);
        count++;
    }
    return count;
}

static int smp_bond_key_matches(const struct smp_bond_keys *keys,
                                const uint8_t rand_value[8], uint16_t ediv) {
    if (ediv != keys->ediv) {
        return 0;
    }
    for (int i = 0; i < 8; i++) {
        if (rand_value[i] != keys->rand[i]) {
            return 0;
        }
    }
    return 1;
}

/* ---------- ACL flow control state (shared with connection lifecycle) ---------- */

#define ACL_DEFAULT_MTU 27
#define ACL_DEFAULT_CREDITS 4

static uint16_t g_conn = 0xffff;
static uint16_t g_acl_mtu = ACL_DEFAULT_MTU;
static uint16_t g_acl_credit_limit = ACL_DEFAULT_CREDITS;
static uint16_t g_acl_credits = ACL_DEFAULT_CREDITS;
static uint16_t l2cap_len;

static void acl_configure_buffer(uint16_t mtu, uint16_t packets) {
    g_acl_mtu = mtu != 0 ? mtu : ACL_DEFAULT_MTU;
    g_acl_credit_limit = packets != 0 ? packets : ACL_DEFAULT_CREDITS;
    g_acl_credits = g_acl_credit_limit;
}

static void acl_reset_connection(uint16_t handle) {
    g_conn = handle;
    l2cap_len = 0;
    g_acl_credits = g_acl_credit_limit;
}

static void acl_complete_packets(uint16_t handle, uint16_t count) {
    if (handle == g_conn) {
        g_acl_credits = (uint16_t)(g_acl_credits + count);
    }
}

/* ---------- OS-dependent application (skipped for host unit tests) ---------- */
#ifndef BLE_HOST_TEST

static uint8_t l2cap_buf[512];

#define SYS_openat 56
#define SYS_close 57
#define SYS_read 63
#define SYS_write 64
#define SYS_clock_nanosleep_time64 407
#define AT_FDCWD (-100)
#define O_RDWR 2
#define O_NONBLOCK 0x800
#define CLOCK_MONOTONIC 1

static void ble_memmove(uint8_t *dst, const uint8_t *src, uint32_t len) {
    if (dst < src) {
        for (uint32_t i = 0; i < len; i++) {
            dst[i] = src[i];
        }
    } else {
        for (uint32_t i = len; i > 0; i--) {
            dst[i - 1] = src[i - 1];
        }
    }
}

/* Provide compiler-generated memory helpers without libc. */
void *memcpy(void *dst, const void *src, size_t len) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < len; i++) {
        d[i] = s[i];
    }
    return dst;
}

void *memset(void *dst, int value, size_t len) {
    uint8_t *d = (uint8_t *)dst;
    for (size_t i = 0; i < len; i++) {
        d[i] = (uint8_t)value;
    }
    return dst;
}

void *memmove(void *dst, const void *src, size_t len) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d < s) {
        for (size_t i = 0; i < len; i++) {
            d[i] = s[i];
        }
    } else {
        for (size_t i = len; i > 0; i--) {
            d[i - 1] = s[i - 1];
        }
    }
    return dst;
}

static long sys4(long nr, long a0, long a1, long a2, long a3) {
    register long r0 asm("a0") = a0;
    register long r1 asm("a1") = a1;
    register long r2 asm("a2") = a2;
    register long r3 asm("a3") = a3;
    register long r7 asm("a7") = nr;
    __asm__ volatile("ecall"
                     : "+r"(r0)
                     : "r"(r1), "r"(r2), "r"(r3), "r"(r7)
                     : "memory");
    return r0;
}

static long sys3(long nr, long a0, long a1, long a2) {
    return sys4(nr, a0, a1, a2, 0);
}

static void sleep_ms(uint32_t ms) {
    uint32_t ts[4];
    uint64_t sec = ms / 1000;
    uint64_t nsec = (uint64_t)(ms % 1000) * 1000000ULL;
    ts[0] = (uint32_t)sec;
    ts[1] = (uint32_t)(sec >> 32);
    ts[2] = (uint32_t)nsec;
    ts[3] = (uint32_t)(nsec >> 32);
    sys4(SYS_clock_nanosleep_time64, CLOCK_MONOTONIC, 0, (long)ts, 0);
}

static char log_buf[256];
static uint32_t log_len;

static void log_reset(void) {
    log_len = 0;
}

static void log_char(char c) {
    if (log_len + 1 < sizeof(log_buf)) {
        log_buf[log_len++] = c;
    }
}

static void log_str(const char *s) {
    while (*s) {
        log_char(*s++);
    }
}

static void log_hex(uint32_t value, int digits) {
    static const char hex[] = "0123456789abcdef";
    for (int i = digits - 1; i >= 0; i--) {
        log_char(hex[(value >> (i * 4)) & 0xf]);
    }
}

static void log_u32(uint32_t value) {
    char digits[10];
    int n = 0;
    if (value == 0) {
        log_char('0');
        return;
    }
    while (value > 0 && n < 10) {
        digits[n++] = (char)('0' + value % 10);
        value /= 10;
    }
    while (n > 0) {
        log_char(digits[--n]);
    }
}

static void log_flush(void) {
    log_char('\n');
    long off = 0;
    while (off < (long)log_len) {
        long r = sys3(SYS_write, 1, (long)&log_buf[off], (long)(log_len - (uint32_t)off));
        if (r == -11 || r == -4) {
            continue;
        }
        if (r <= 0) {
            break;
        }
        off += r;
    }
    log_len = 0;
}

static int write_all(int fd, const uint8_t *data, uint16_t len) {
    uint16_t off = 0;
    while (off < len) {
        long r = sys3(SYS_write, fd, (long)&data[off], (long)(len - off));
        if (r == -11 || r == -4) {
            sleep_ms(1);
            continue;
        }
        if (r <= 0) {
            return 0;
        }
        off = (uint16_t)(off + r);
    }
    return 1;
}

static int hci_build_cmd(uint8_t *buf, uint16_t opcode, const uint8_t *params, uint8_t plen) {
    buf[0] = 0x01;
    buf[1] = (uint8_t)(opcode & 0xff);
    buf[2] = (uint8_t)(opcode >> 8);
    buf[3] = plen;
    if (plen > 0) {
        ble_memcpy(&buf[4], params, plen);
    }
    return 4 + plen;
}

static int hci_send_cmd(int fd, uint16_t opcode, const uint8_t *params, uint8_t plen) {
    uint8_t buf[300];
    int len = hci_build_cmd(buf, opcode, params, plen);
    return write_all(fd, buf, (uint16_t)len);
}

static int read_packet(int fd, uint8_t *buf, uint16_t cap) {
    long r = sys3(SYS_read, fd, (long)buf, (long)cap);
    if (r > 0) {
        return (int)r;
    }
    if (r == 0) {
        return -4;
    }
    return (int)r;
}

static int wait_command_complete(int fd, uint16_t opcode, uint8_t *params_out,
                                 uint16_t *params_len, uint8_t *status_out) {
    uint8_t pkt[512];
    for (int wait_ms = 0; wait_ms < 2000; wait_ms++) {
        int n = read_packet(fd, pkt, sizeof(pkt));
        if (n == -11 || n == -4) {
            sleep_ms(1);
            continue;
        }
        if (n <= 0) {
            sleep_ms(1);
            continue;
        }
        if (pkt[0] == 0x04 && n >= 3) {
            uint8_t code = pkt[1];
            if (code == 0x0e && pkt[2] >= 4 && n >= 3 + pkt[2]) {
                uint16_t op = (uint16_t)(pkt[4] | ((uint16_t)pkt[5] << 8));
                if (op == opcode) {
                    *status_out = pkt[6];
                    uint16_t plen = (uint16_t)(pkt[2] - 4);
                    if (plen > 200) {
                        plen = 200;
                    }
                    ble_memcpy(params_out, &pkt[7], plen);
                    *params_len = plen;
                    return 1;
                }
            } else if (code == 0x0f && pkt[2] >= 4 && n >= 3 + pkt[2]) {
                uint16_t op = (uint16_t)(pkt[5] | ((uint16_t)pkt[6] << 8));
                if (op == opcode) {
                    *status_out = pkt[3];
                    *params_len = 0;
                    return 1;
                }
            }
        }
    }
    return 0;
}

#define PENDING_ACL_MAX 16
#define PENDING_ACL_SIZE 300
static uint8_t pending_acl[PENDING_ACL_MAX][PENDING_ACL_SIZE];
static uint16_t pending_acl_len[PENDING_ACL_MAX];
static int pending_head;
static int pending_count;

static void pending_push(const uint8_t *data, uint16_t len) {
    if (pending_count >= PENDING_ACL_MAX || len > PENDING_ACL_SIZE) {
        log_reset();
        log_str("BLE_ACL_DROPPED len=");
        log_u32(len);
        log_flush();
        return;
    }
    int slot = (pending_head + pending_count) % PENDING_ACL_MAX;
    ble_memcpy(pending_acl[slot], data, len);
    pending_acl_len[slot] = len;
    pending_count++;
}

static void flush_acl(int fd) {
    while (pending_count > 0 && g_acl_credits > 0 && g_conn != 0xffff) {
        int slot = pending_head;
        if (!write_all(fd, pending_acl[slot], pending_acl_len[slot])) {
            log_reset();
            log_str("BLE_ACL_WRITE_FAIL len=");
            log_u32(pending_acl_len[slot]);
            log_flush();
            return;
        }
        pending_head = (pending_head + 1) % PENDING_ACL_MAX;
        pending_count--;
        g_acl_credits--;
    }
}

static void queue_l2cap(int fd, uint16_t cid, const uint8_t *pdu, uint16_t pdu_len) {
    if (g_conn == 0xffff) {
        return;
    }
    uint8_t frame[300];
    uint16_t frame_len = (uint16_t)(4 + pdu_len);
    if (frame_len > sizeof(frame)) {
        return;
    }
    frame[0] = (uint8_t)(pdu_len & 0xff);
    frame[1] = (uint8_t)(pdu_len >> 8);
    frame[2] = (uint8_t)(cid & 0xff);
    frame[3] = (uint8_t)(cid >> 8);
    ble_memcpy(&frame[4], pdu, pdu_len);

    uint16_t chunk_size = g_acl_mtu > 4 ? g_acl_mtu : 27;
    uint16_t off = 0;
    int first = 1;
    while (off < frame_len) {
        uint16_t chunk = (uint16_t)(frame_len - off);
        if (chunk > chunk_size) {
            chunk = chunk_size;
        }
        uint8_t packet[300];
        uint16_t pb = first ? 0x00 : 0x01;
        uint16_t header = (uint16_t)((g_conn & 0x0fff) | (pb << 12));
        packet[0] = 0x02;
        packet[1] = (uint8_t)(header & 0xff);
        packet[2] = (uint8_t)(header >> 8);
        packet[3] = (uint8_t)(chunk & 0xff);
        packet[4] = (uint8_t)(chunk >> 8);
        ble_memcpy(&packet[5], &frame[off], chunk);
        pending_push(packet, (uint16_t)(5 + chunk));
        off = (uint16_t)(off + chunk);
        first = 0;
    }
    log_reset();
    log_str("BLE_ACL_TX cid=0x");
    log_hex(cid, 4);
    log_str(" len=");
    log_u32(frame_len);
    log_str(" credits=");
    log_u32(g_acl_credits);
    log_flush();
    flush_acl(fd);
}

#define HID_TEST_KEY_USAGE_A 0x04
#define HID_TEST_KEY_DELAY_MS 500
#define HID_TEST_KEY_RELEASE_MS 30

static int g_hid_test_key_state; /* 0 idle, 1 waiting press, 2 waiting release */
static int g_hid_test_key_done;
static uint32_t g_hid_test_key_wait_ms;
static uint16_t g_hid_test_key_handle;

static void hid_queue_input_report(int fd, uint16_t value_handle, const uint8_t report[8]) {
    uint8_t pdu[11];
    pdu[0] = 0x1b; /* ATT Handle Value Notification */
    pdu[1] = (uint8_t)(value_handle & 0xff);
    pdu[2] = (uint8_t)(value_handle >> 8);
    ble_memcpy(&pdu[3], report, 8);
    queue_l2cap(fd, ATT_CID, pdu, 11);
}

static void hid_test_key_reset_connection(void) {
    g_hid_test_key_state = 0;
    g_hid_test_key_done = 0;
    g_hid_test_key_wait_ms = 0;
    g_hid_test_key_handle = 0;
}

static void hid_test_key_schedule(uint16_t cccd_handle) {
    if (g_conn == 0xffff || g_hid_test_key_done || g_hid_test_key_state != 0) {
        return;
    }
    g_hid_test_key_handle = cccd_handle == HANDLE_HID_BOOT_INPUT_CCCD
                                ? HANDLE_HID_BOOT_INPUT_VALUE
                                : HANDLE_HID_INPUT_REPORT_VALUE;
    g_hid_test_key_state = 1;
    g_hid_test_key_wait_ms = HID_TEST_KEY_DELAY_MS;
    log_reset();
    log_str("BLE_HID_TEST_KEY scheduled handle=0x");
    log_hex(g_hid_test_key_handle, 4);
    log_str(" delay_ms=");
    log_u32(HID_TEST_KEY_DELAY_MS);
    log_flush();
}

static void hid_test_key_tick(int fd, uint32_t elapsed_ms) {
    if (g_hid_test_key_state == 0 || g_conn == 0xffff) {
        return;
    }
    if (g_hid_test_key_wait_ms > elapsed_ms) {
        g_hid_test_key_wait_ms -= elapsed_ms;
        return;
    }
    g_hid_test_key_wait_ms = 0;
    if (g_hid_test_key_state == 1) {
        uint8_t press[8] = {0, 0, HID_TEST_KEY_USAGE_A, 0, 0, 0, 0, 0};
        hid_queue_input_report(fd, g_hid_test_key_handle, press);
        log_reset();
        log_str("BLE_HID_TEST_KEY phase=press handle=0x");
        log_hex(g_hid_test_key_handle, 4);
        log_str(" usage=0x");
        log_hex(HID_TEST_KEY_USAGE_A, 2);
        log_flush();
        g_hid_test_key_state = 2;
        g_hid_test_key_wait_ms = HID_TEST_KEY_RELEASE_MS;
    } else {
        uint8_t release[8] = {0};
        hid_queue_input_report(fd, g_hid_test_key_handle, release);
        log_reset();
        log_str("BLE_HID_TEST_KEY phase=release handle=0x");
        log_hex(g_hid_test_key_handle, 4);
        log_flush();
        g_hid_test_key_state = 0;
        g_hid_test_key_done = 1;
    }
}

static void send_advertising_enable(int fd) {
    uint8_t enable = 1;
    hci_send_cmd(fd, 0x200a, &enable, 1);
}

static void send_conn_param_reply(int fd, uint16_t handle, uint16_t interval_min,
                                  uint16_t interval_max, uint16_t latency,
                                  uint16_t timeout) {
    uint8_t params[14];
    params[0] = (uint8_t)(handle & 0xff);
    params[1] = (uint8_t)(handle >> 8);
    params[2] = (uint8_t)(interval_min & 0xff);
    params[3] = (uint8_t)(interval_min >> 8);
    params[4] = (uint8_t)(interval_max & 0xff);
    params[5] = (uint8_t)(interval_max >> 8);
    params[6] = (uint8_t)(latency & 0xff);
    params[7] = (uint8_t)(latency >> 8);
    params[8] = (uint8_t)(timeout & 0xff);
    params[9] = (uint8_t)(timeout >> 8);
    params[10] = 0;
    params[11] = 0;
    params[12] = 0;
    params[13] = 0;
    hci_send_cmd(fd, 0x2020, params, 14);
}

static void send_conn_param_negative(int fd, uint16_t handle, uint8_t reason) {
    uint8_t params[3];
    params[0] = (uint8_t)(handle & 0xff);
    params[1] = (uint8_t)(handle >> 8);
    params[2] = reason;
    hci_send_cmd(fd, 0x2021, params, 3);
}

/* ---------- Legacy Just Works SMP responder ---------- */

enum smp_state {
    SMP_IDLE = 0,
    SMP_WAIT_CONFIRM,
    SMP_WAIT_RANDOM,
    SMP_WAIT_ENCRYPT,
};

static uint8_t g_own_addr[6];
static uint8_t g_peer_addr[6];
static uint8_t g_peer_addr_type;
static uint8_t g_smp_state;
static uint8_t g_smp_preq[7];
static uint8_t g_smp_pres[7];
static uint8_t g_smp_rand_local[16];
static uint8_t g_smp_rand_remote[16];
static uint8_t g_smp_confirm_remote[16];
static uint8_t g_smp_stk[16];
static uint8_t g_smp_tk[16];
static int g_smp_bond;
static int g_smp_local_key_dist;
static int g_smp_remote_key_dist;
static int g_smp_enc_pairing;
static int g_smp_has_ltk;
static struct smp_bond_keys g_smp_bond_keys;
static uint64_t g_prng_state = 0x9e3779b97f4a7c15ULL;

static uint64_t prng_next(void) {
    uint64_t x = g_prng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    g_prng_state = x;
    return x * 0x2545f4914f6cdd1dULL;
}

static void fill_random(uint8_t *out, uint32_t len) {
    uint32_t off = 0;
    while (off < len) {
        uint64_t value = prng_next();
        for (int i = 0; i < 8 && off < len; i++, off++) {
            out[off] = (uint8_t)(value >> (i * 8));
        }
    }
}

static void prng_seed(void) {
    uint64_t seed = 0x243f6a8885a308d3ULL;
    int fd = (int)sys4(SYS_openat, AT_FDCWD, (long)"/dev/urandom", 0, 0);
    if (fd >= 0) {
        uint8_t bytes[16];
        long r = sys3(SYS_read, fd, (long)bytes, 16);
        sys3(SYS_close, fd, 0, 0);
        if (r == 16) {
            for (int i = 0; i < 8; i++) {
                seed ^= (uint64_t)bytes[i] << (i * 8);
                seed = (seed << 7) | (seed >> 57);
                seed ^= (uint64_t)bytes[i + 8];
            }
        }
    }
    for (int i = 0; i < 6; i++) {
        seed = (seed * 131) ^ g_own_addr[i];
    }
    seed ^= (uint64_t)(uintptr_t)&seed;
    if (seed == 0) {
        seed = 0x9e3779b97f4a7c15ULL;
    }
    g_prng_state = seed;
}

static void smp_log_event(const char *text, uint32_t value, int digits) {
    log_reset();
    log_str(text);
    if (digits > 0) {
        log_hex(value, digits);
    }
    log_flush();
}

static void smp_reset_session(void) {
    g_smp_state = SMP_IDLE;
    g_smp_bond = 0;
    g_smp_local_key_dist = 0;
    g_smp_remote_key_dist = 0;
    g_smp_enc_pairing = 0;
    ble_memset(g_smp_preq, 0, sizeof(g_smp_preq));
    ble_memset(g_smp_pres, 0, sizeof(g_smp_pres));
    ble_memset(g_smp_rand_local, 0, sizeof(g_smp_rand_local));
    ble_memset(g_smp_rand_remote, 0, sizeof(g_smp_rand_remote));
    ble_memset(g_smp_confirm_remote, 0, sizeof(g_smp_confirm_remote));
    ble_memset(g_smp_stk, 0, sizeof(g_smp_stk));
}

static void smp_send_pdu(int fd, const uint8_t *pdu, uint16_t len) {
    queue_l2cap(fd, SMP_CID, pdu, len);
}

static void smp_send_failed(int fd, uint8_t reason) {
    uint8_t pdu[2] = {0x05, reason};
    smp_send_pdu(fd, pdu, 2);
    smp_log_event("BLE_SMP_FAILED reason=0x", reason, 2);
}

static void smp_send_ltk_reply(int fd, uint16_t handle, const uint8_t ltk[16]) {
    uint8_t params[18];
    params[0] = (uint8_t)(handle & 0xff);
    params[1] = (uint8_t)(handle >> 8);
    ble_memcpy(&params[2], ltk, 16);
    hci_send_cmd(fd, 0x201a, params, 18);
}

static void smp_send_ltk_negative(int fd, uint16_t handle) {
    uint8_t params[2];
    params[0] = (uint8_t)(handle & 0xff);
    params[1] = (uint8_t)(handle >> 8);
    hci_send_cmd(fd, 0x201b, params, 2);
}

static void smp_handle(int fd, const uint8_t *pdu, uint16_t len) {
    if (len == 0) {
        return;
    }
    uint8_t code = pdu[0];
    switch (code) {
    case 0x01: { /* Pairing Request */
        if (len < 7) {
            smp_send_failed(fd, 0x0a);
            return;
        }
        ble_memcpy(g_smp_preq, pdu, 7);
        uint8_t req_io = pdu[1];
        uint8_t req_oob = pdu[2];
        uint8_t req_auth = pdu[3];
        uint8_t req_max = pdu[4];
        uint8_t req_ikey = pdu[5];
        uint8_t req_rkey = pdu[6];
        if (req_max < 7 || req_max > 16) {
            smp_send_failed(fd, 0x06);
            return;
        }
        int bond = (req_auth & 0x01) != 0;
        g_smp_bond = bond;
        smp_build_pairing_response(pdu, g_smp_pres);
        g_smp_local_key_dist = g_smp_pres[5];
        g_smp_remote_key_dist = g_smp_pres[6];

        ble_memset(g_smp_tk, 0, sizeof(g_smp_tk));
        ble_memset(g_smp_confirm_remote, 0, sizeof(g_smp_confirm_remote));
        fill_random(g_smp_rand_local, 16);
        g_smp_state = SMP_WAIT_CONFIRM;

        log_reset();
        log_str("BLE_SMP_PAIRING_REQ io=0x");
        log_hex(req_io, 2);
        log_str(" oob=0x");
        log_hex(req_oob, 2);
        log_str(" auth=0x");
        log_hex(req_auth, 2);
        log_str(" max=0x");
        log_hex(req_max, 2);
        log_str(" ikey=0x");
        log_hex(req_ikey, 2);
        log_str(" rkey=0x");
        log_hex(req_rkey, 2);
        log_flush();
        log_reset();
        log_str("BLE_SMP_PAIRING_RSP auth=0x");
        log_hex(g_smp_pres[3], 2);
        log_str(" max=0x");
        log_hex(g_smp_pres[4], 2);
        log_str(" ikey=0x");
        log_hex(g_smp_pres[5], 2);
        log_str(" rkey=0x");
        log_hex(g_smp_pres[6], 2);
        log_flush();
        smp_send_pdu(fd, g_smp_pres, 7);
        break;
    }
    case 0x03: { /* Pairing Confirm */
        if (len != 17 || g_smp_state != SMP_WAIT_CONFIRM) {
            smp_send_failed(fd, 0x08);
            return;
        }
        ble_memcpy(g_smp_confirm_remote, &pdu[1], 16);
        uint8_t confirm_local[16];
        smp_c1(g_smp_tk, g_smp_rand_local, g_smp_preq, g_smp_pres,
               (uint8_t)(g_peer_addr_type & 1), g_peer_addr, 0, g_own_addr,
               confirm_local);
        uint8_t response[17];
        response[0] = 0x03;
        ble_memcpy(&response[1], confirm_local, 16);
        g_smp_state = SMP_WAIT_RANDOM;
        smp_log_event("BLE_SMP_CONFIRM_SENT", 0, 0);
        smp_send_pdu(fd, response, 17);
        break;
    }
    case 0x04: { /* Pairing Random */
        if (len != 17 || g_smp_state != SMP_WAIT_RANDOM) {
            smp_send_failed(fd, 0x08);
            return;
        }
        ble_memcpy(g_smp_rand_remote, &pdu[1], 16);
        uint8_t expected[16];
        smp_c1(g_smp_tk, g_smp_rand_remote, g_smp_preq, g_smp_pres,
               (uint8_t)(g_peer_addr_type & 1), g_peer_addr, 0, g_own_addr,
               expected);
        if (ble_memcmp(expected, g_smp_confirm_remote, 16) != 0) {
            smp_send_failed(fd, 0x04);
            smp_reset_session();
            return;
        }
        smp_s1(g_smp_tk, g_smp_rand_local, g_smp_rand_remote, g_smp_stk);
        uint8_t response[17];
        response[0] = 0x04;
        ble_memcpy(&response[1], g_smp_rand_local, 16);
        g_smp_state = SMP_WAIT_ENCRYPT;
        g_smp_enc_pairing = 1;
        smp_log_event("BLE_SMP_RANDOM_SENT", 0, 0);
        smp_send_pdu(fd, response, 17);
        break;
    }
    case 0x05: { /* Pairing Failed */
        uint8_t reason = len >= 2 ? pdu[1] : 0;
        smp_log_event("BLE_SMP_PAIRING_FAILED reason=0x", reason, 2);
        smp_reset_session();
        break;
    }
    case 0x0b: { /* Security Request (central-initiated security request) */
        uint8_t auth = len >= 2 ? pdu[1] : 0;
        smp_log_event("BLE_SMP_SECURITY_REQ auth=0x", auth, 2);
        break;
    }
    case 0x06:
    case 0x07:
    case 0x08:
    case 0x09:
    case 0x0a: {
        /* Key distribution PDUs from the peer: accept silently. */
        smp_log_event("BLE_SMP_PEER_KEY op=0x", code, 2);
        break;
    }
    default:
        smp_log_event("BLE_SMP_UNSUPPORTED op=0x", code, 2);
        if (g_smp_state != SMP_IDLE) {
            smp_send_failed(fd, 0x07);
            smp_reset_session();
        }
        break;
    }
}

static void smp_init_bond_keys(void) {
    smp_derive_fixed_bond_keys(g_own_addr, &g_smp_bond_keys);
    g_smp_has_ltk = 1;
}

static void smp_distribute_bond_keys(int fd) {
    if (!g_smp_bond || g_smp_remote_key_dist == 0) {
        return;
    }
    struct smp_key_pdu pdus[4];
    int count = smp_build_bond_key_pdus(&g_smp_bond_keys, g_own_addr,
                                        (uint8_t)g_smp_remote_key_dist, pdus);
    for (int i = 0; i < count; i++) {
        smp_send_pdu(fd, pdus[i].data, pdus[i].len);
    }
    g_smp_has_ltk = 1;

    log_reset();
    log_str("BLE_SMP_KEYS_SENT ediv=0x");
    log_hex(g_smp_bond_keys.ediv, 4);
    log_str(" rand=");
    for (int i = 0; i < 8; i++) {
        log_hex(g_smp_bond_keys.rand[i], 2);
    }
    log_str((g_smp_remote_key_dist & 0x02) ? " idkey=1" : " idkey=0");
    log_flush();
}

static int ble_init(int fd) {
    uint8_t params[32];
    uint8_t reply[256];
    uint16_t rlen = 0;
    uint8_t status = 0;

    if (!hci_send_cmd(fd, 0x0c03, 0, 0) ||
        !wait_command_complete(fd, 0x0c03, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_RESET_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }

    /* Standard HCI event mask: bit N enables event code N + 1.
     * Disconnection Complete (0x05, bit 4), Encryption Change (0x08, bit 7),
     * Command Complete/Status (0x0e/0x0f, bits 13-14), Hardware Error (0x10,
     * bit 15), Number Of Completed Packets (0x13, bit 18), Data Buffer
     * Overflow (0x1a, bit 25), Encryption Key Refresh Complete (0x30, bit 47)
     * and LE Meta Event (0x3e, bit 61).  LE Connection Complete, Enhanced
     * Connection Complete and LE LTK Request are subevents of LE Meta, so
     * bit 61 is required in addition to the LE event mask. */
    uint8_t std_mask[8] = {0x90, 0xE0, 0x04, 0x02, 0x00, 0x80, 0x00, 0x20};
    if (!hci_send_cmd(fd, 0x0c01, std_mask, 8) ||
        !wait_command_complete(fd, 0x0c01, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_STD_EVENT_MASK_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }

    if (hci_send_cmd(fd, 0x1001, 0, 0) &&
        wait_command_complete(fd, 0x1001, reply, &rlen, &status) && status == 0 && rlen >= 8) {
        log_reset();
        log_str("BLE_HCI_LOCAL_VERSION hci=0x");
        log_hex(reply[0], 2);
        log_str(" manufacturer=0x");
        log_hex((uint32_t)(reply[4] | ((uint16_t)reply[5] << 8)), 4);
        log_flush();
    }

    if (hci_send_cmd(fd, 0x1009, 0, 0) &&
        wait_command_complete(fd, 0x1009, reply, &rlen, &status) && status == 0 && rlen >= 6) {
        ble_memcpy(g_own_addr, reply, 6);
        log_reset();
        log_str("BLE_HCI_BD_ADDR=");
        for (int i = 5; i >= 0; i--) {
            log_hex(reply[i], 2);
            if (i > 0) {
                log_char(':');
            }
        }
        log_flush();
    }
    smp_init_bond_keys();
    prng_seed();

    /* LE Set Event Mask: connection complete, connection update, remote
     * features, LTK request, enhanced connection complete. */
    uint8_t mask[8] = {0xff, 0x03, 0, 0, 0, 0, 0, 0};
    if (!hci_send_cmd(fd, 0x2001, mask, 8) ||
        !wait_command_complete(fd, 0x2001, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_EVENT_MASK_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }

    if (hci_send_cmd(fd, 0x2002, 0, 0) &&
        wait_command_complete(fd, 0x2002, reply, &rlen, &status) && status == 0 && rlen >= 3) {
        acl_configure_buffer((uint16_t)(reply[0] | ((uint16_t)reply[1] << 8)), reply[2]);
        log_reset();
        log_str("BLE_HCI_LE_BUFFER mtu=");
        log_u32(g_acl_mtu);
        log_str(" packets=");
        log_u32(g_acl_credits);
        log_flush();
    }

    /* LE Set Advertising Parameters: ADV_IND, public address, all channels. */
    ble_memset(params, 0, 15);
    params[0] = 0xa0;
    params[1] = 0x00;
    params[2] = 0xa0;
    params[3] = 0x00;
    params[4] = 0x00; /* ADV_IND */
    params[5] = 0x00; /* public address */
    params[13] = 0x07; /* advertising channel map: 37, 38, 39 */
    if (!hci_send_cmd(fd, 0x2006, params, 15) ||
        !wait_command_complete(fd, 0x2006, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_ADV_PARAMS_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }

    /* LE Set Advertising Data: flags, HID + custom service UUIDs, keyboard
     * appearance, and name. */
    ble_memset(params, 0, 32);
    uint8_t ad[31];
    uint16_t ad_len = 0;
    ad[ad_len++] = 0x02;
    ad[ad_len++] = 0x01;
    ad[ad_len++] = 0x06;
    ad[ad_len++] = 0x05;
    ad[ad_len++] = 0x03; /* complete list of 16-bit service UUIDs */
    ad[ad_len++] = (uint8_t)(SERVICE_HID & 0xff);
    ad[ad_len++] = (uint8_t)(SERVICE_HID >> 8);
    ad[ad_len++] = (uint8_t)(SERVICE_CUSTOM & 0xff);
    ad[ad_len++] = (uint8_t)(SERVICE_CUSTOM >> 8);
    ad[ad_len++] = 0x03;
    ad[ad_len++] = 0x19; /* appearance */
    ad[ad_len++] = (uint8_t)(APPEARANCE_HID_KEYBOARD & 0xff);
    ad[ad_len++] = (uint8_t)(APPEARANCE_HID_KEYBOARD >> 8);
    const char *name = "StarryS31";
    uint32_t name_len = ble_strlen(name);
    ad[ad_len++] = (uint8_t)(name_len + 1);
    ad[ad_len++] = 0x09;
    for (uint32_t i = 0; i < name_len; i++) {
        ad[ad_len++] = (uint8_t)name[i];
    }
    params[0] = (uint8_t)ad_len;
    ble_memcpy(&params[1], ad, ad_len);
    if (!hci_send_cmd(fd, 0x2008, params, 32) ||
        !wait_command_complete(fd, 0x2008, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_ADV_DATA_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }

    uint8_t enable = 1;
    if (!hci_send_cmd(fd, 0x200a, &enable, 1) ||
        !wait_command_complete(fd, 0x200a, reply, &rlen, &status) || status != 0) {
        log_reset();
        log_str("BLE_INIT_ADV_ENABLE_FAILED status=");
        log_hex(status, 2);
        log_flush();
        return 0;
    }
    return 1;
}

static void handle_l2cap(int fd, uint16_t cid, const uint8_t *pdu, uint16_t len) {
    log_reset();
    log_str("BLE_L2CAP_RX cid=0x");
    log_hex(cid, 4);
    log_str(" len=");
    log_u32(len);
    if (len > 0) {
        log_str(" op=0x");
        log_hex(pdu[0], 2);
    }
    log_flush();
    if (cid == ATT_CID) {
        uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
        uint16_t reply_lens[ATT_MAX_REPLIES];
        struct att_event ev;
        int n = att_handle(pdu, len, replies, reply_lens, ATT_MAX_REPLIES, &ev);
        log_reset();
        log_str("BLE_ATT_RSP count=");
        log_u32((uint32_t)n);
        if (n > 0) {
            log_str(" len=");
            log_u32(reply_lens[0]);
        }
        log_flush();
        if (ev.notify_changed) {
            log_reset();
            log_str("BLE_NOTIFY handle=0x");
            log_hex(ev.notify_handle, 4);
            log_str(" enabled=");
            log_u32((uint32_t)ev.notify_enabled);
            log_flush();
        }
        if (ev.write_seen) {
            log_reset();
            log_str("BLE_ATT_WRITE handle=0x");
            log_hex(ev.write_handle, 4);
            log_str(" len=");
            log_u32(ev.write_len);
            log_str(" data=");
            for (uint16_t i = 0; i < ev.write_len; i++) {
                log_hex(ev.write_data[i], 2);
            }
            log_flush();
        }
        for (int i = 0; i < n; i++) {
            queue_l2cap(fd, ATT_CID, replies[i], reply_lens[i]);
        }
        if (ev.hid_input_notify_changed && ev.notify_enabled) {
            hid_test_key_schedule(ev.notify_handle);
        }
    } else if (cid == SMP_CID) {
        smp_handle(fd, pdu, len);
    } else if (cid == 0x0005 && len >= 4 && (pdu[0] & 1) == 0) {
        uint8_t rej[6] = {0x01, pdu[1], 0x02, 0x00, 0x00, 0x00};
        queue_l2cap(fd, 0x0005, rej, 6);
    }
}

static void handle_acl(int fd, const uint8_t *pkt, int n) {
    if (n < 5) {
        log_reset();
        log_str("BLE_ACL_SHORT n=");
        log_u32((uint32_t)n);
        log_flush();
        return;
    }
    uint16_t header = (uint16_t)(pkt[1] | ((uint16_t)pkt[2] << 8));
    uint16_t handle = (uint16_t)(header & 0x0fff);
    uint8_t pb = (uint8_t)((header >> 12) & 3);
    uint16_t data_len = (uint16_t)(pkt[3] | ((uint16_t)pkt[4] << 8));
    if (n < 5 + data_len) {
        log_reset();
        log_str("BLE_ACL_TRUNC n=");
        log_u32((uint32_t)n);
        log_str(" dl=");
        log_u32(data_len);
        log_flush();
        return;
    }
    if (handle != g_conn) {
        log_reset();
        log_str("BLE_ACL_HANDLE_MISMATCH rx=0x");
        log_hex(handle, 4);
        log_str(" conn=0x");
        log_hex(g_conn, 4);
        log_flush();
        return;
    }
    log_reset();
    log_str("BLE_ACL_RX handle=0x");
    log_hex(handle, 4);
    log_str(" pb=0x");
    log_hex(pb, 1);
    log_str(" dl=");
    log_u32(data_len);
    log_flush();
    if (pb == 0 || pb == 2) {
        l2cap_len = 0;
    }
    if (l2cap_len + data_len > sizeof(l2cap_buf)) {
        l2cap_len = 0;
        return;
    }
    ble_memcpy(&l2cap_buf[l2cap_len], &pkt[5], data_len);
    l2cap_len = (uint16_t)(l2cap_len + data_len);
    while (l2cap_len >= 4) {
        uint16_t l2_len = (uint16_t)(l2cap_buf[0] | ((uint16_t)l2cap_buf[1] << 8));
        uint16_t cid = (uint16_t)(l2cap_buf[2] | ((uint16_t)l2cap_buf[3] << 8));
        if (l2cap_len < 4 + l2_len) {
            break;
        }
        handle_l2cap(fd, cid, &l2cap_buf[4], l2_len);
        uint16_t consumed = (uint16_t)(4 + l2_len);
        l2cap_len = (uint16_t)(l2cap_len - consumed);
        if (l2cap_len > 0) {
            ble_memmove(l2cap_buf, &l2cap_buf[consumed], l2cap_len);
        }
    }
}

static void handle_event(int fd, const uint8_t *pkt, int n) {
    if (n < 3) {
        return;
    }
    uint8_t code = pkt[1];
    uint8_t plen = pkt[2];
    const uint8_t *p = &pkt[3];
    if (n < 3 + plen) {
        return;
    }
    if (code == 0x05 && plen >= 4) { /* Disconnection Complete */
        uint8_t status = p[0];
        uint16_t handle = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
        uint8_t reason = p[3];
        if (status == 0 && handle == g_conn) {
            acl_reset_connection(0xffff);
            att_reset_connection();
            smp_reset_session();
            hid_test_key_reset_connection();
            pending_head = 0;
            pending_count = 0;
            log_reset();
            log_str("BLE_DISCONNECTED handle=0x");
            log_hex(handle, 4);
            log_str(" reason=0x");
            log_hex(reason, 2);
            log_flush();
            send_advertising_enable(fd);
        }
    } else if (code == 0x08 && plen >= 4) { /* Encryption Change */
        uint8_t status = p[0];
        uint16_t handle = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
        uint8_t encryption_enabled = p[3];
        if (handle == g_conn) {
            if (status != 0) {
                log_reset();
                log_str("BLE_ENCRYPT_FAILED status=0x");
                log_hex(status, 2);
                log_flush();
                smp_reset_session();
            } else if (encryption_enabled != 0) {
                log_reset();
                log_str("BLE_ENCRYPTED handle=0x");
                log_hex(handle, 4);
                log_str(" mode=0x");
                log_hex(encryption_enabled, 2);
                log_flush();
                if (g_smp_state == SMP_WAIT_ENCRYPT && g_smp_enc_pairing) {
                    smp_distribute_bond_keys(fd);
                    log_reset();
                    log_str("BLE_PAIRED bonded=");
                    log_u32((uint32_t)g_smp_bond);
                    log_str(" key_dist=0x");
                    log_hex((uint32_t)g_smp_remote_key_dist, 2);
                    log_flush();
                    g_smp_state = SMP_IDLE;
                    g_smp_enc_pairing = 0;
                    g_smp_stk[0] = 0;
                }
            } else {
                smp_log_event("BLE_ENCRYPT_DISABLED", 0, 0);
            }
        }
    } else if (code == 0x0e && plen >= 4) { /* Command Complete */
        uint16_t opcode = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
        uint8_t status = p[3];
        if (opcode == 0x200a) {
            log_reset();
            log_str(status == 0 ? "BLE_ADVERTISING_ENABLED" : "BLE_ADVERTISING_FAILED");
            log_str(" status=0x");
            log_hex(status, 2);
            log_flush();
        } else if (status != 0) {
            log_reset();
            log_str("BLE_HCI_CMD_FAILED opcode=0x");
            log_hex(opcode, 4);
            log_str(" status=0x");
            log_hex(status, 2);
            log_flush();
        }
    } else if (code == 0x0f && plen >= 4) { /* Command Status */
        uint16_t opcode = (uint16_t)(p[2] | ((uint16_t)p[3] << 8));
        uint8_t status = p[0];
        if (status != 0) {
            log_reset();
            log_str("BLE_HCI_CMD_STATUS_FAILED opcode=0x");
            log_hex(opcode, 4);
            log_str(" status=0x");
            log_hex(status, 2);
            log_flush();
        }
    } else if (code == 0x13 && plen >= 1) { /* Number Of Completed Packets */
        uint8_t handles = p[0];
        for (uint8_t i = 0; i < handles && (uint16_t)(1 + (i + 1) * 4) <= plen; i++) {
            uint16_t handle = (uint16_t)(p[1 + i * 4] | ((uint16_t)p[2 + i * 4] << 8));
            uint16_t count = (uint16_t)(p[3 + i * 4] | ((uint16_t)p[4 + i * 4] << 8));
            acl_complete_packets(handle, count);
        }
        flush_acl(fd);
    } else if (code == 0x3e && plen >= 1) { /* LE Meta */
        uint8_t sub = p[0];
        if ((sub == 0x01 || sub == 0x0a) && plen >= 2) {
            uint8_t status = p[1];
            if (status == 0 && plen >= 12) {
                uint16_t handle = (uint16_t)(p[2] | ((uint16_t)p[3] << 8));
                acl_reset_connection(handle);
                att_reset_connection();
                g_peer_addr_type = p[5];
                ble_memcpy(g_peer_addr, &p[6], 6);
                smp_reset_session();
                hid_test_key_reset_connection();
                pending_head = 0;
                pending_count = 0;
                log_reset();
                log_str("BLE_CONNECTED handle=0x");
                log_hex(handle, 4);
                log_str(" peer=");
                for (int i = 5; i >= 0; i--) {
                    log_hex(p[6 + i], 2);
                    if (i > 0) {
                        log_char(':');
                    }
                }
                log_str(" peer_type=0x");
                log_hex(g_peer_addr_type, 2);
                log_flush();
            } else if (status != 0) {
                log_reset();
                log_str("BLE_CONNECT_FAILED status=0x");
                log_hex(status, 2);
                log_flush();
            }
        } else if (sub == 0x06 && plen >= 11) { /* LE Remote Connection Parameter Request */
            uint16_t handle = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
            uint16_t interval_min = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
            uint16_t interval_max = (uint16_t)(p[5] | ((uint16_t)p[6] << 8));
            uint16_t latency = (uint16_t)(p[7] | ((uint16_t)p[8] << 8));
            uint16_t timeout = (uint16_t)(p[9] | ((uint16_t)p[10] << 8));
            log_reset();
            log_str("BLE_CONN_PARAM_REQ handle=0x");
            log_hex(handle, 4);
            log_str(" min=0x");
            log_hex(interval_min, 4);
            log_str(" max=0x");
            log_hex(interval_max, 4);
            log_str(" lat=0x");
            log_hex(latency, 4);
            log_str(" timeout=0x");
            log_hex(timeout, 4);
            log_flush();
            int valid = handle == g_conn && interval_min >= 6 &&
                        interval_max >= interval_min && interval_max <= 0x0c80 &&
                        latency <= 499 && timeout >= 10 && timeout <= 0x0c80 &&
                        (uint32_t)timeout * 4u >
                            (uint32_t)(latency + 1u) * (uint32_t)interval_max;
            if (valid) {
                send_conn_param_reply(fd, handle, interval_min, interval_max, latency,
                                      timeout);
                log_reset();
                log_str("BLE_CONN_PARAM_REPLY handle=0x");
                log_hex(handle, 4);
                log_flush();
            } else {
                uint8_t reason = handle == g_conn ? 0x3b : 0x02;
                send_conn_param_negative(fd, handle, reason);
                log_reset();
                log_str("BLE_CONN_PARAM_REJECT handle=0x");
                log_hex(handle, 4);
                log_str(" reason=0x");
                log_hex(reason, 2);
                log_flush();
            }
        } else if (sub == 0x05 && plen >= 13) { /* LE Long Term Key Request */
            uint16_t handle = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
            const uint8_t *rand_value = &p[3];
            uint16_t ediv = (uint16_t)(p[11] | ((uint16_t)p[12] << 8));
            int rand_zero = 1;
            for (int i = 0; i < 8; i++) {
                if (rand_value[i] != 0) {
                    rand_zero = 0;
                }
            }
            const char *source = "none";
            if (handle == g_conn && rand_zero && ediv == 0 &&
                g_smp_state == SMP_WAIT_ENCRYPT) {
                smp_send_ltk_reply(fd, handle, g_smp_stk);
                source = "stk";
            } else if (handle == g_conn && g_smp_has_ltk &&
                       smp_bond_key_matches(&g_smp_bond_keys, rand_value, ediv)) {
                smp_send_ltk_reply(fd, handle, g_smp_bond_keys.ltk);
                source = "bond";
            } else {
                smp_send_ltk_negative(fd, handle);
            }
            log_reset();
            log_str("BLE_SMP_LTK_REPLY source=");
            log_str(source);
            log_str(" ediv=0x");
            log_hex(ediv, 4);
            log_str(" rand=");
            for (int i = 0; i < 8; i++) {
                log_hex(rand_value[i], 2);
            }
            log_flush();
        }
    }
}

static void app_main(void) {
    log_reset();
    log_str("STARRY_RV32_BOARD_INIT_PASSED");
    log_flush();
    int fd = -1;
    while (fd < 0) {
        fd = (int)sys4(SYS_openat, AT_FDCWD, (long)"/dev/hci0", O_RDWR | O_NONBLOCK, 0);
        if (fd < 0) {
            sleep_ms(100);
        }
    }
    log_reset();
    log_str("BLE_HCI_DEVICE_OPENED");
    log_flush();

    att_reset("StarryS31");
    uint8_t pkt[600];
    int read_err_logs = 0;
    for (;;) {
        if (!ble_init(fd)) {
            sleep_ms(1000);
            continue;
        }
        log_reset();
        log_str("BLE_ADVERTISING_STARTED name=StarryS31 services=0x1812,0xa000 appearance=0x03c1 char=0xa001 notify_cccd=0x0012 hid_input_cccd=0x001f");
        log_flush();
        acl_reset_connection(0xffff);
        hid_test_key_reset_connection();
        pending_head = 0;
        pending_count = 0;
        for (;;) {
            int idle = 0;
            int n = read_packet(fd, pkt, sizeof(pkt));
            if (n > 0) {
                if (pkt[0] == 0x04) {
                    handle_event(fd, pkt, n);
                } else if (pkt[0] == 0x02) {
                    handle_acl(fd, pkt, n);
                } else {
                    log_reset();
                    log_str("BLE_HCI_UNKNOWN type=0x");
                    log_hex(pkt[0], 2);
                    log_str(" n=");
                    log_u32((uint32_t)n);
                    log_flush();
                }
            } else if (n != -4 && n != -11) {
                if (read_err_logs < 8) {
                    log_reset();
                    log_str("BLE_HCI_READ_ERR rc=");
                    log_u32((uint32_t)(-n));
                    log_flush();
                    read_err_logs++;
                }
                sleep_ms(1);
            } else {
                sleep_ms(1);
                idle = 1;
            }
            if (idle && g_conn != 0xffff) {
                hid_test_key_tick(fd, 1);
            }
            flush_acl(fd);
        }
    }
}

__attribute__((noreturn)) void _start(void) {
    app_main();
    for (;;) {
    }
}

#endif /* BLE_HOST_TEST */
