#include "protocol/xmdr_canfd_proto.h"

/* Byte-wise access avoids alignment, host endian and struct padding assumptions. */
static void put(uint8_t *p, uint64_t v, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) {
        p[i] = (uint8_t)v;
        v >>= 8;
    }
}

static uint64_t get(const uint8_t *p, unsigned n)
{
    uint64_t v = 0;
    while (n) v = (v << 8) | p[--n];
    return v;
}

static int32_t get_signed(const uint8_t *p, unsigned n)
{
    int64_t v = (int64_t)get(p, n);
    if (p[n - 1] & 0x80u) v -= INT64_C(1) << (8 * n);
    return (int32_t)v;
}

static uint16_t crc_byte(uint16_t crc, uint8_t b)
{
    crc ^= (uint16_t)b << 8;
    for (unsigned i = 0; i < 8; ++i) {
        crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

static uint16_t crc(const fd_frame_t *f)
{
    uint16_t v = crc_byte(0xffffu, (uint8_t)f->id);
    v = crc_byte(v, (uint8_t)(f->id >> 8));
    v = crc_byte(v, f->len);
    for (int i = 0; i < f->len - 2; ++i) v = crc_byte(v, f->data[i]);
    return v;
}

static bool seal(fd_frame_t *f)
{
    put(f->data + f->len - 2, crc(f), 2);
    return true;
}

static bool valid(const fd_frame_t *f, unsigned id, unsigned len)
{
    return f && f->id == id && f->len == len && get(f->data + len - 2, 2) == crc(f);
}

static bool axis_ok(unsigned axis)
{
    return axis == 1 || axis == 2;
}

bool fd_pack_sync(fd_frame_t *f, const fd_sync_t *s)
{
    if (!f || !s) return false;
    *f = (fd_frame_t){.id = FD_SYNC_ID, .len = 16};
    f->data[0] = FD_VERSION;
    f->data[1] = s->session;
    put(f->data + 2, s->seq, 2);
    put(f->data + 4, s->master_us, 8);
    put(f->data + 12, s->flags, 2);
    return seal(f);
}

bool fd_unpack_sync(const fd_frame_t *f, fd_sync_t *s)
{
    if (!s || !valid(f, FD_SYNC_ID, 16) || f->data[0] != FD_VERSION) return false;
    s->session = f->data[1];
    s->seq = (uint16_t)get(f->data + 2, 2);
    s->master_us = get(f->data + 4, 8);
    s->flags = (uint16_t)get(f->data + 12, 2);
    return true;
}

static bool command_ok(const fd_command_t *c)
{
    return c && (c->mode == FD_STOP || c->mode == FD_IMPEDANCE)
        && c->mask > 0 && c->mask <= 3 && c->ttl_us != 0;
}

bool fd_pack_command(fd_frame_t *f, const fd_command_t *c)
{
    if (!f || !command_ok(c)) return false;
    *f = (fd_frame_t){.id = FD_COMMAND_ID, .len = 48};
    uint8_t *p = f->data;
    p[0] = FD_VERSION;
    p[1] = c->mode;
    put(p + 2, c->seq, 2);
    put(p + 4, c->apply_us, 4);
    put(p + 8, c->ttl_us, 2);
    p[10] = c->session;
    p[11] = c->mask;
    for (unsigned i = 0; i < 2; ++i) {
        const fd_axis_t *a = &c->axis[i];
        uint8_t *q = p + 12 + 16 * i;
        put(q, (uint32_t)a->q_urad, 4);
        put(q + 4, (uint32_t)a->dq_mrad_s, 4);
        put(q + 8, a->kp_centi, 2);
        put(q + 10, a->kd_milli, 2);
        put(q + 12, (uint16_t)a->ff_mnm, 2);
        put(q + 14, a->flags, 2);
    }
    return seal(f);
}

bool fd_unpack_command(const fd_frame_t *f, fd_command_t *c)
{
    if (!c || !valid(f, FD_COMMAND_ID, 48)) return false;
    const uint8_t *p = f->data;
    if (p[0] != FD_VERSION || p[44] || p[45]) return false;
    fd_command_t tmp = {
        .mode = p[1], .seq = (uint16_t)get(p + 2, 2), .apply_us = (uint32_t)get(p + 4, 4),
        .ttl_us = (uint16_t)get(p + 8, 2), .session = p[10], .mask = p[11]
    };
    if (!command_ok(&tmp)) return false;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t *q = p + 12 + 16 * i;
        tmp.axis[i] = (fd_axis_t){
            get_signed(q, 4), get_signed(q + 4, 4),
            (uint16_t)get(q + 8, 2), (uint16_t)get(q + 10, 2),
            (int16_t)get_signed(q + 12, 2), (uint16_t)get(q + 14, 2)
        };
    }
    *c = tmp;
    return true;
}

bool fd_command_due(const fd_command_t *c, unsigned axis, uint8_t session,
                    uint16_t previous_seq, uint32_t now_us)
{
    if (!command_ok(c) || !axis_ok(axis) || c->session != session) return false;
    uint16_t delta = (uint16_t)(c->seq - previous_seq);
    return (c->mask & (1u << (axis - 1))) && delta && delta < 0x8000u
        && (uint32_t)(now_us - c->apply_us) < c->ttl_us;
}

bool fd_pack_status(fd_frame_t *f, unsigned axis, const fd_status_t *s)
{
    if (!f || !s || !axis_ok(axis)) return false;
    *f = (fd_frame_t){.id = FD_STATUS_BASE + axis, .len = 24};
    uint8_t *p = f->data;
    put(p, s->seq, 2);
    put(p + 2, s->state, 2);
    put(p + 4, s->applied_us, 4);
    put(p + 8, (uint32_t)s->q_urad, 4);
    put(p + 12, (uint32_t)s->dq_mrad_s, 4);
    put(p + 16, (uint16_t)s->iq_ma, 2);
    put(p + 18, s->bus_mv, 2);
    put(p + 20, (uint16_t)s->temp_deci_c, 2);
    return seal(f);
}

bool fd_unpack_status(const fd_frame_t *f, unsigned axis, fd_status_t *s)
{
    if (!s || !axis_ok(axis) || !valid(f, FD_STATUS_BASE + axis, 24)) return false;
    const uint8_t *p = f->data;
    *s = (fd_status_t){
        (uint16_t)get(p, 2), (uint16_t)get(p + 2, 2), (uint32_t)get(p + 4, 4),
        get_signed(p + 8, 4), get_signed(p + 12, 4), (int16_t)get_signed(p + 16, 2),
        (uint16_t)get(p + 18, 2), (int16_t)get_signed(p + 20, 2)
    };
    return true;
}

bool fd_pack_fault(fd_frame_t *f, unsigned axis, const fd_fault_t *e)
{
    if (!f || !e || !axis_ok(axis)) return false;
    *f = (fd_frame_t){.id = FD_FAULT_BASE + axis, .len = 16};
    put(f->data, e->source, 2);
    put(f->data + 2, e->faults, 2);
    put(f->data + 4, e->seq, 2);
    put(f->data + 6, e->local_us, 4);
    put(f->data + 10, e->snapshot, 4);
    return seal(f);
}

bool fd_unpack_fault(const fd_frame_t *f, unsigned axis, fd_fault_t *e)
{
    if (!e || !axis_ok(axis) || !valid(f, FD_FAULT_BASE + axis, 16)) return false;
    const uint8_t *p = f->data;
    *e = (fd_fault_t){
        (uint16_t)get(p, 2), (uint16_t)get(p + 2, 2), (uint16_t)get(p + 4, 2),
        (uint32_t)get(p + 6, 4), (uint32_t)get(p + 10, 4)
    };
    return true;
}
