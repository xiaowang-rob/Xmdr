/* Mock the transport, compile the same demo logic as on the MCU. */
#include "xdr_h7_example.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static xdr_h7_demo_t d;
static xdr_can_frame_t sent,rx;
static bool ready;
static unsigned count;
bool xdr_h7_send(xdr_h7_bus_t *h,const xdr_can_frame_t *f) {
    (void)h; sent=*f; count++; return true;
}
int xdr_h7_receive(xdr_h7_bus_t *h,xdr_can_frame_t *f) {
    (void)h;
    if (!ready) return 0;
    *f=rx; ready=false; return 1;
}
bool xdr_h7_init(xdr_h7_bus_t *h,FDCAN_HandleTypeDef *c,uint8_t n){
    (void)h;(void)c;return n<16;
}
static void reply(unsigned id,uint8_t n,int a,int b,uint32_t t){
    rx=(xdr_can_frame_t){.id=id,.len=n,.data={a,b}};
    ready=true;
    xdr_demo_tick(&d,t,false,false,NULL);
}
static float value(void) {
    float v;
    memcpy(&v,sent.data,4);
    return v;
}
int main(void){
    xdr_command_t c={.node=1,.mode=XDR_MODE_POSITION,.position_rad=10};
    assert(xdr_demo_init(&d,NULL,1,1));
    xdr_demo_tick(&d,0,true,false,&c);
    assert(sent.id==0x141);
    reply(0x151,2,73,2,1);
    assert(sent.id==0x1a1);
    reply(0x1b1,8,0xe8,3,2);
    assert(sent.id==0x41);
    reply(0x51,1,0x91,0,3);
    xdr_demo_tick(&d,13,false,false,NULL);
    assert(sent.id==0xc1 && value()==1);
    reply(0xd1,8,0xe8,3,14);
    c.mode=XDR_MODE_CURRENT;
    c.current_a=.25f;
    xdr_demo_tick(&d,23,false,false,&c);
    assert(sent.id==0x41 && sent.data[0]==3 && !sent.data[1]);
    unsigned before=count;
    reply(0xd1,8,0,0,24);
    assert(count==before && !d.confirmed);
    reply(0x51,1,0x91,0,25);
    assert(sent.id==0x81 && value()==.25f);
    reply(0x91,8,0,0,26);
    c.mode=XDR_MODE_TORQUE;
    c.torque_nm=-.5f;
    xdr_demo_tick(&d,35,false,false,&c);
    assert(sent.id==0x41 && sent.data[1]==1);
    reply(0x51,1,0x91,0,36);
    assert(sent.id==0x81 && value()==-.5f);
    reply(0x91,8,0,0,37);
    c.mode=XDR_MODE_MIT;
    c.position_rad=1;
    c.kp=2;
    xdr_demo_tick(&d,45,false,false,&c);
    assert(sent.id==0x41 && sent.len==8);
    reply(0x51,1,0x91,0,46);
    assert(sent.id==0x61);
    reply(0x71,8,0,0,47);
    c.kp=3;
    xdr_demo_tick(&d,55,false,false,&c);
    assert(sent.id==0x41);
    xdr_h7_demo_t pending=d;
    reply(0x51,1,0x9e,0,56);
    assert(sent.id==0x21 && d.state==H7_STOPPING);
    reply(0x31,1,0x91,0,57);
    assert(d.released && d.state==H7_TRIP);
    d=pending;
    xdr_demo_tick(&d,105,false,false,NULL);
    assert(d.state==H7_STOPPING && sent.id==0x21);
    puts("CAN mode switching simulation passed");
}
