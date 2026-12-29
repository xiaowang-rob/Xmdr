/* Compile with the repository's firmware protocol headers. */
#include "xdr_can.h"
#include "can_id.h"
#include "payload.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    xdr_can_frame_t f;
    xdr_feedback_t r;
    xdr_command_t c={.node=1,.mode=XDR_MODE_POSITION,.position_rad=-1.25f,
                     .velocity_rad_s=-2,.current_a=1,.torque_nm=-.5f,
                     .kp=300,.kd=.25f,.duty_percent=25};
    uint8_t n;
    float p,v,q;
    for(unsigned i=0;i<16;i++) {
        c.node=i;
        assert(xdr_can_pack(&f,&c,XDR_ENABLE) && f.id==(0x40|i) && f.len==2);
        assert(f.data[0]==MOTOR_POSITION_MODE && f.data[1]==0);
        assert(xdr_can_pack(&f,&c,XDR_TARGET));
        assert(f.id==((can_code(CMD_PID_POS_CTRL)<<CAN_CODE_SHIFT)|i) && f.len==4);
        DEPACK_PID_POS_CTRL_REQUEST(n,f.data,p);
        assert(n==4 && p==-1.25f && !xdr_can_unpack(&r,&f));
        f.id|=CAN_REPLY_BIT;
        f.len=8;
        payload_can_status(f.data,-1.25f,-2.5f,-.4f,13);
        assert(xdr_can_unpack(&r,&f) && r.kind==XDR_STATUS && r.fault==13);
        assert(xdr_can_matches(&r,&c,XDR_TARGET) && !xdr_can_matches(&r,&c,XDR_QUERY));
        c.node^=1;
        assert(!xdr_can_matches(&r,&c,XDR_TARGET));
        assert(r.position_valid && r.position_rad==-1.25f && r.velocity_rad_s==-2.5f);
        assert(fabsf(r.iq_a+.4f)<1e-5f);
        payload_can_status(f.data,NAN,NAN,NAN,0);
        assert(xdr_can_unpack(&r,&f) && !r.position_valid && !r.velocity_valid && !r.iq_valid);
        f.len=7;
        assert(!xdr_can_unpack(&r,&f));
    }
    c.node=1;
    const uint8_t cfg[][2]={{0,0},{5,0},{4,0},{3,0},{3,1},{6,0},{2,0},{2,1}};
    const unsigned ids[]={0,0xc1,0xa1,0x81,0x81,0x61,0xe1,0xe1};
    for(unsigned mode=1;mode<=7;mode++) {
        c.mode=(xdr_mode_t)mode;
        assert(xdr_can_pack(&f,&c,XDR_ENABLE) && f.data[0]==cfg[mode][0]);
        if(mode==XDR_MODE_MIT) {
            DEPACK_CTRL_CONFIG_MIT_REQUEST(f.data,p,q);
            assert(f.len==8 && p==300 && q==.25f);
        } else assert(f.len==2 && f.data[1]==cfg[mode][1]);
        assert(xdr_can_pack(&f,&c,XDR_TARGET) && f.id==ids[mode]);
        if(mode==XDR_MODE_MIT) {
            DEPACK_MIT_CTRL_REQUEST(n,f.data,p,v,q);
            assert(n==8 && p==c.position_rad && v==-2 && q==-.5f);
        } else if(mode>=XDR_MODE_OPEN_ANGLE) {
            DEPACK_OPENLOOP_CTRL_REQUEST(n,f.data,p,v);
            assert(n==6 && p==.25f && v==(mode==XDR_MODE_OPEN_ANGLE?-1.25f:-2));
        } else {
            const float values[]={0,-1.25f,-2,1,-.5f};
            assert(payload_f32(f.data)==values[mode]);
        }
    }
    assert(xdr_can_pack(&f,&c,XDR_RELEASE) && f.id==0x21 && !f.len);
    assert(xdr_can_pack(&f,&c,XDR_QUERY) && f.id==0x1a1 && !f.len);
    c.index=73;
    assert(xdr_can_pack(&f,&c,XDR_READ_PARAM) && f.id==0x141 && f.data[0]==73);
    f=(xdr_can_frame_t){0x151,2,{73,2}};
    assert(xdr_can_unpack(&r,&f) && xdr_can_matches(&r,&c,XDR_READ_PARAM));
    c.index=19;
    assert(!xdr_can_matches(&r,&c,XDR_READ_PARAM));
    assert(xdr_can_pack(&f,&c,XDR_READ_DATA) && f.id==0x161 && f.data[0]==19);
    f=(xdr_can_frame_t){0x171,1,{0x91}};
    assert(xdr_can_unpack(&r,&f) && r.kind==XDR_VALUE && r.value[0]==0x91);
    f.id=0x51;
    assert(xdr_can_unpack(&r,&f) && r.kind==XDR_ACK);
    f.data[0]=0x9e;
    assert(xdr_can_unpack(&r,&f) && r.kind==XDR_NACK);
    c.mode=XDR_MODE_MIT;
    c.kp=-1;
    assert(!xdr_can_pack(&f,&c,XDR_ENABLE));
    c.position_rad=32;
    assert(!xdr_can_pack(&f,&c,XDR_TARGET));
    c.mode=XDR_MODE_POSITION;
    c.position_rad=NAN;
    assert(!xdr_can_pack(&f,&c,XDR_TARGET));
    c.node=16;
    assert(!xdr_can_pack(&f,&c,XDR_RELEASE));
    puts("XDr CAN interoperability passed");
}
