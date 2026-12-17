/*
 * Minimal BLE peripheral for StarryOS on ESP32-S31 over /dev/hci0.
 *
 * Pure HCI/ATT protocol code is compiled without OS dependencies for the host
 * test (ble_peripheral_host_test.c).  The freestanding RV32 build uses raw
 * Linux syscalls to open /dev/hci0, configure connectable advertising, and
 * serve a small GATT database with a custom read/write/notify characteristic.
 */

#include <stddef.h>
#include <stdint.h>

#define ATTR_COUNT 18
#define ATTR_VALUE_MAX 128
#define ATT_MAX_PDU 128
#define ATT_MAX_REPLIES 4

#define SERVICE_GENERIC_ACCESS 0x1800
#define SERVICE_GENERIC_ATTRIBUTE 0x1801
#define SERVICE_DEVICE_INFORMATION 0x180a
#define SERVICE_CUSTOM 0xa000

#define UUID_PRIMARY_SERVICE 0x2800
#define UUID_CHARACTERISTIC 0x2803
#define UUID_CCCD 0x2902
#define UUID_DEVICE_NAME 0x2a00
#define UUID_APPEARANCE 0x2a01
#define UUID_SERVICE_CHANGED 0x2a05
#define UUID_MANUFACTURER_NAME 0x2a29
#define UUID_MODEL_NUMBER 0x2a24
#define UUID_CUSTOM_CHAR 0xa001

#define HANDLE_DEVICE_NAME_VALUE 0x0003
#define HANDLE_CUSTOM_VALUE 0x0011
#define HANDLE_CUSTOM_CCCD 0x0012

#define ATT_CID 0x0004
#define SMP_CID 0x0006
#define DEFAULT_MTU 23
#define SERVER_MTU 128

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
    int notify_enabled;
};

static struct attr attrs[ATTR_COUNT];
static int attr_count;
static uint16_t att_mtu;
static int custom_notify_enabled;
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

static void att_reset(const char *device_name) {
    attr_count = 0;
    att_mtu = DEFAULT_MTU;
    custom_notify_enabled = 0;
    prepare_active = 0;
    prepare_len = 0;

    /* Generic Access (0x1800). */
    add_service(0x0001, SERVICE_GENERIC_ACCESS);
    add_char_decl(0x0002, 0x02, HANDLE_DEVICE_NAME_VALUE, UUID_DEVICE_NAME);
    add_attr(HANDLE_DEVICE_NAME_VALUE, UUID_DEVICE_NAME,
             (const uint8_t *)device_name, (uint16_t)ble_strlen(device_name), 0, 0, 0);
    add_char_decl(0x0004, 0x02, 0x0005, UUID_APPEARANCE);
    {
        uint8_t appearance[2] = {0, 0};
        add_attr(0x0005, UUID_APPEARANCE, appearance, 2, 0, 0, 0);
    }

    /* Generic Attribute (0x1801). */
    add_service(0x0006, SERVICE_GENERIC_ATTRIBUTE);
    add_char_decl(0x0007, 0x20, 0x0008, UUID_SERVICE_CHANGED);
    {
        uint8_t changed[4] = {0, 0, 0, 0};
        add_attr(0x0008, UUID_SERVICE_CHANGED, changed, 4, 0, 0, 0);
    }
    {
        uint8_t cccd[2] = {0, 0};
        add_attr(0x0009, UUID_CCCD, cccd, 2, 1, 0, 1);
    }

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
             (const uint8_t *)"StarryS31 BLE", 14, 1, 1, 0);
    {
        uint8_t cccd[2] = {0, 0};
        add_attr(HANDLE_CUSTOM_CCCD, UUID_CCCD, cccd, 2, 1, 0, 1);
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
    if (a->cccd) {
        int enabled = copy_len >= 2 && (data[0] & 1) != 0;
        if (handle == HANDLE_CUSTOM_CCCD) {
            custom_notify_enabled = enabled;
            if (ev) {
                ev->notify_changed = 1;
                ev->notify_enabled = enabled;
            }
        }
    }
    if (a->custom) {
        att_record_write(ev, handle, data, copy_len);
        if (custom_notify_enabled) {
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
                offset + data_len > ATTR_VALUE_MAX) {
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

/* ---------- OS-dependent application (skipped for host unit tests) ---------- */
#ifndef BLE_HOST_TEST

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

static uint16_t g_conn = 0xffff;
static uint16_t g_acl_mtu = 27;
static uint16_t g_acl_credits = 4;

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
        uint16_t pb = first ? 0x02 : 0x01;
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
    flush_acl(fd);
}

static void send_advertising_enable(int fd) {
    uint8_t enable = 1;
    hci_send_cmd(fd, 0x200a, &enable, 1);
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
        g_acl_mtu = (uint16_t)(reply[0] | ((uint16_t)reply[1] << 8));
        if (g_acl_mtu == 0) {
            g_acl_mtu = 27;
        }
        g_acl_credits = reply[2] ? reply[2] : 4;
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

    /* LE Set Advertising Data: flags, custom service UUID 0xA000, name. */
    ble_memset(params, 0, 32);
    uint8_t ad[31];
    uint16_t ad_len = 0;
    ad[ad_len++] = 0x02;
    ad[ad_len++] = 0x01;
    ad[ad_len++] = 0x06;
    ad[ad_len++] = 0x03;
    ad[ad_len++] = 0x03;
    ad[ad_len++] = 0x00;
    ad[ad_len++] = 0xa0;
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
    if (cid == ATT_CID) {
        uint8_t replies[ATT_MAX_REPLIES][ATT_MAX_PDU];
        uint16_t reply_lens[ATT_MAX_REPLIES];
        struct att_event ev;
        int n = att_handle(pdu, len, replies, reply_lens, ATT_MAX_REPLIES, &ev);
        if (ev.notify_changed) {
            log_reset();
            log_str("BLE_NOTIFY enabled=");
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
    } else if (cid == SMP_CID) {
        if (len >= 1 && (pdu[0] == 0x01 || pdu[0] == 0x0b)) {
            uint8_t failed[2] = {0x05, 0x05};
            log_reset();
            log_str("BLE_SMP_REJECTED op=0x");
            log_hex(pdu[0], 2);
            log_flush();
            queue_l2cap(fd, SMP_CID, failed, 2);
        }
    }
}

static void handle_acl(int fd, const uint8_t *pkt, int n) {
    static uint8_t l2cap_buf[512];
    static uint16_t l2cap_len;
    if (n < 5) {
        return;
    }
    uint16_t header = (uint16_t)(pkt[1] | ((uint16_t)pkt[2] << 8));
    uint16_t handle = (uint16_t)(header & 0x0fff);
    uint8_t pb = (uint8_t)((header >> 12) & 3);
    uint16_t data_len = (uint16_t)(pkt[3] | ((uint16_t)pkt[4] << 8));
    if (n < 5 + data_len || handle != g_conn) {
        return;
    }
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
            g_conn = 0xffff;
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
            if (handle == g_conn) {
                g_acl_credits = (uint16_t)(g_acl_credits + count);
            }
        }
        flush_acl(fd);
    } else if (code == 0x3e && plen >= 1) { /* LE Meta */
        uint8_t sub = p[0];
        if ((sub == 0x01 || sub == 0x0a) && plen >= 2) {
            uint8_t status = p[1];
            if (status == 0 && plen >= 12) {
                uint16_t handle = (uint16_t)(p[2] | ((uint16_t)p[3] << 8));
                g_conn = handle;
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
                log_flush();
            } else if (status != 0) {
                log_reset();
                log_str("BLE_CONNECT_FAILED status=0x");
                log_hex(status, 2);
                log_flush();
            }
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
    uint8_t pkt[512];
    for (;;) {
        if (!ble_init(fd)) {
            sleep_ms(1000);
            continue;
        }
        log_reset();
        log_str("BLE_ADVERTISING_STARTED name=StarryS31 service=0xa000 char=0xa001 notify_cccd=0x0012");
        log_flush();
        g_conn = 0xffff;
        pending_head = 0;
        pending_count = 0;
        for (;;) {
            int n = read_packet(fd, pkt, sizeof(pkt));
            if (n > 0) {
                if (pkt[0] == 0x04) {
                    handle_event(fd, pkt, n);
                } else if (pkt[0] == 0x02) {
                    handle_acl(fd, pkt, n);
                }
            } else if (n != -4 && n != -11) {
                sleep_ms(1);
            } else {
                sleep_ms(1);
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
