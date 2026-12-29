#include "xdr_can.h"
#include <float.h>
#include <string.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "XDr CAN requires binary32 float"
#endif
typedef char xdr_float_size_check[sizeof(float)==4 ? 1 : -1];

enum { RELEASE=1, CONFIG=2, MIT=3, CURRENT=4, VELOCITY=5, POSITION=6,
       OPEN_LOOP=7, PARAM=10, DATA=11, STATUS=13 };

/* mode -> wire mode, submode and periodic target code */
static const uint8_t modes[][3] = {
    [XDR_MODE_POSITION]   = {5,0,POSITION},
    [XDR_MODE_VELOCITY]   = {4,0,VELOCITY},
    [XDR_MODE_CURRENT]    = {3,0,CURRENT},
    [XDR_MODE_TORQUE]     = {3,1,CURRENT},
    [XDR_MODE_MIT]        = {6,0,MIT},
    [XDR_MODE_OPEN_ANGLE] = {2,0,OPEN_LOOP},
    [XDR_MODE_OPEN_SPEED] = {2,1,OPEN_LOOP}
};

static uint8_t command_code(xdr_mode_t mode, xdr_action_t action) {
    switch (action) {
    case XDR_ENABLE:
    case XDR_TARGET:
        if (!mode || (unsigned)mode >= sizeof modes/sizeof modes[0]) return 0;
        return action==XDR_ENABLE ? CONFIG : modes[mode][2];
    case XDR_RELEASE: return RELEASE;
    case XDR_QUERY: return STATUS;
    case XDR_READ_PARAM: return PARAM;
    case XDR_READ_DATA: return DATA;
    default: return 0;
    }
}

static void put(uint8_t *p, uint32_t v, unsigned n) {
    for (unsigned i=0; i<n; ++i) p[i]=(uint8_t)(v >> (8*i));
}

static uint32_t float_bits(float v) {
    uint32_t bits;
    memcpy(&bits, &v, sizeof bits);
    return bits;
}

static bool binary32(uint8_t *p, float v) {
    uint32_t bits=float_bits(v);
    if ((bits & 0x7f800000u) == 0x7f800000u) return false;
    put(p,bits,4);
    return true;
}

/* Round to nearest, ties away from zero. Refuse overflow, never wrap. */
static bool fixed(uint8_t *p, float v, unsigned exp, int32_t lo, int32_t hi, unsigned n) {
    if ((float_bits(v)&0x7f800000u)==0x7f800000u) return false;
    float raw=v*(float)(UINT32_C(1)<<exp);
    if (!(raw>=(float)lo && raw<=(float)hi)) return false;
    int32_t whole=(int32_t)raw;
    float frac=raw-(float)whole;
    whole+=(frac>=.5f)-(frac<=-.5f);
    put(p,(uint32_t)whole,n);
    return true;
}


static bool encode(xdr_can_frame_t *f, const xdr_command_t *c, uint8_t code) {
    uint8_t *p=f->data;
    switch (code) {
    case RELEASE:
    case STATUS: return true;
    case PARAM:
    case DATA:
        f->len=1;
        p[0]=c->index;
        return true;
    case CONFIG:
        f->len=2;
        memcpy(p,modes[c->mode],2);
        if (c->mode!=XDR_MODE_MIT) return true;
        /* Highest common gain precision up to Q16 that fits both u24s. */
        f->len=8;
        for (int exp=16;exp>=0;--exp) {
            if (fixed(p+2,c->kp,exp,0,16777215,3) &&
                fixed(p+5,c->kd,exp,0,16777215,3)) {
                p[1]=(uint8_t)exp;
                return true;
            }
        }
        return false;
    case POSITION: f->len=4; return binary32(p,c->position_rad);
    case VELOCITY: f->len=4; return binary32(p,c->velocity_rad_s);
    case CURRENT:
        f->len=4;
        return binary32(p,c->mode==XDR_MODE_CURRENT ? c->current_a : c->torque_nm);
    case OPEN_LOOP:
        if (!(c->duty_percent>=0 && c->duty_percent<=100)) return false;
        f->len=6;
        put(p,(uint32_t)(c->duty_percent*256.f+.5f),2);
        return binary32(p+2,c->mode==XDR_MODE_OPEN_ANGLE ? c->position_rad : c->velocity_rad_s);
    case MIT:
        f->len=8;
        p[3]=0x8a; /* speed Q6, torque Q8, signed negative exponents */
        return fixed(p,c->position_rad,18,-8388608,8388607,3) &&
               fixed(p+4,c->velocity_rad_s,6,-32768,32767,2) &&
               fixed(p+6,c->torque_nm,8,-32768,32767,2);
    default: return false;
    }
}

bool xdr_can_pack(xdr_can_frame_t *out,const xdr_command_t *cmd,xdr_action_t action) {
    if (!out || !cmd || cmd->node>15) return false;
    uint8_t code=command_code(cmd->mode,action);
    xdr_can_frame_t f={0};
    f.id=(uint16_t)((code<<5)|cmd->node);
    if (!encode(&f,cmd,code)) return false;
    *out=f;
    return true;
}

static int32_t signed_le(const uint8_t *p, unsigned n) {
    int32_t v=p[0] | ((int32_t)p[1]<<8);
    if (n==3) v|=(int32_t)p[2]<<16;
    int32_t sign=1L<<(8*n-1);
    return (v^sign)-sign;
}


bool xdr_can_unpack(xdr_feedback_t *out,const xdr_can_frame_t *f) {
    if (!out || !f || f->id>0x7ff || !(f->id&16) || f->len>8) return false;
    xdr_feedback_t r={0};
    r.node=f->id&15;
    r.code=(uint8_t)(f->id>>5);
    if (r.code==PARAM || r.code==DATA) {
        /* A single observation byte may itself equal 0x91 or 0x9e. */
        unsigned off=r.code==PARAM;
        if (off && f->len==1 && f->data[0]==0x9e) r.kind=XDR_NACK;
        else {
            if (f->len<=off || f->len>off+4) return false;
            r.kind=XDR_VALUE;
            if (off) r.index=f->data[0];
            r.size=(uint8_t)(f->len-off);
            memcpy(r.value,f->data+off,r.size);
        }
    } else if (r.code==STATUS || (r.code>=RELEASE && r.code<=OPEN_LOOP)) {
        if (f->len==1 && (f->data[0]==0x91 || f->data[0]==0x9e)) {
            r.kind=f->data[0]==0x91 ? XDR_ACK : XDR_NACK;
        } else {
            if (f->len!=8 || r.code<MIT) return false;
            r.kind=XDR_STATUS;
            int32_t p=signed_le(f->data,3), v=signed_le(f->data+3,2), i=signed_le(f->data+5,2);
            r.position_valid=p!=-8388608;
            r.velocity_valid=v!=-32768;
            r.iq_valid=i!=-32768;
            r.position_rad=r.position_valid ? p*.001f : 0.f;
            r.velocity_rad_s=r.velocity_valid ? v*.1f : 0.f;
            r.iq_a=r.iq_valid ? i*.002f : 0.f;
            r.fault=f->data[7];
        }
    } else return false;
    *out=r;
    return true;
}

bool xdr_can_matches(const xdr_feedback_t *r,const xdr_command_t *c,xdr_action_t action) {
    if (!r || !c || r->node!=c->node || !r->code ||
        r->code!=command_code(c->mode,action)) return false;
    return action!=XDR_READ_PARAM || r->kind!=XDR_VALUE || r->index==c->index;
}
