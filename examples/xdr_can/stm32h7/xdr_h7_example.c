#include "xdr_h7_example.h"
#include <math.h>
#include <string.h>

#ifndef XDR_H7_MOCK
/* HAL DLC representations vary by driver release. */
static const uint32_t dlc[]={
    FDCAN_DLC_BYTES_0,FDCAN_DLC_BYTES_1,FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3,FDCAN_DLC_BYTES_4,FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6,FDCAN_DLC_BYTES_7,FDCAN_DLC_BYTES_8
};

bool xdr_h7_send(xdr_h7_bus_t *h,const xdr_can_frame_t *f) {
    if (!f || !h || !h->can || f->id>0x7ff || f->len>8) return false;
    FDCAN_TxHeaderTypeDef tx={0};
    uint8_t bytes[8]={0};
    if (h->pending && HAL_FDCAN_IsTxBufferMessagePending(h->can,h->pending)) {
        if (f->len==0 && (f->id>>5)==1)
            (void)HAL_FDCAN_AbortTxRequest(h->can,h->pending);
        return false;
    }
    memcpy(bytes,f->data,f->len);
    tx.DataLength=dlc[f->len];
    tx.Identifier=f->id;
    tx.IdType=FDCAN_STANDARD_ID;
    tx.TxFrameType=FDCAN_DATA_FRAME;
    tx.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch=FDCAN_BRS_OFF;
    tx.FDFormat=FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(h->can,&tx,bytes)!=HAL_OK) return false;
    h->pending=HAL_FDCAN_GetLatestTxFifoQRequestBuffer(h->can);
    return true;
}

bool xdr_h7_init(xdr_h7_bus_t *h,FDCAN_HandleTypeDef *can,uint8_t node) {
    if (!h || !can || can->Init.AutoRetransmission!=DISABLE ||
        can->Init.FrameFormat!=FDCAN_FRAME_CLASSIC || can->Init.Mode!=FDCAN_MODE_NORMAL ||
        !can->Init.StdFiltersNbr || !can->Init.RxFifo0ElmtsNbr ||
        !can->Init.TxFifoQueueElmtsNbr ||
        node>15) return false;
    h->can=can;
    h->pending=0;
    FDCAN_FilterTypeDef f={0};
    f.IdType=FDCAN_STANDARD_ID;
    f.FilterType=FDCAN_FILTER_MASK;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1=0x10u|node;
    f.FilterID2=0x1fu;
    return HAL_FDCAN_ConfigFilter(can,&f)==HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(can,FDCAN_REJECT,FDCAN_REJECT,
               FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)==HAL_OK &&
           HAL_FDCAN_Start(can)==HAL_OK;
}

int xdr_h7_receive(xdr_h7_bus_t *h,xdr_can_frame_t *f) {
    FDCAN_ProtocolStatusTypeDef status;
    if (!h || !h->can || !f || HAL_FDCAN_GetProtocolStatus(h->can,&status)!=HAL_OK ||
        status.BusOff) return -1;
    if (!HAL_FDCAN_GetRxFifoFillLevel(h->can,FDCAN_RX_FIFO0)) return 0;
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[64];
    if (HAL_FDCAN_GetRxMessage(h->can,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK) return -1;
    if (rx.IdType!=FDCAN_STANDARD_ID || rx.RxFrameType!=FDCAN_DATA_FRAME ||
        rx.FDFormat!=FDCAN_CLASSIC_CAN) return 0;
    for (uint8_t n=0;n<=8;n++) {
        if (rx.DataLength!=dlc[n]) continue;
        f->id=(uint16_t)rx.Identifier;
        f->len=n;
        memcpy(f->data,data,n);
        return 1;
    }
    return 0;
}

#endif

/* Application policy below. No HAL or timing policy in xdr_can.c. */
bool xdr_demo_init(xdr_h7_demo_t *d,FDCAN_HandleTypeDef *can,uint8_t node,float limit) {
    if (!d || !isfinite(limit) || limit<=0) return false;
    *d=(xdr_h7_demo_t){.cmd={.node=node},.max_delta_rad=limit};
    return xdr_h7_init(&d->bus,can,node);
}


static bool send_action(xdr_h7_demo_t *d,xdr_action_t op) {
    xdr_can_frame_t f;
    return xdr_can_pack(&f,&d->cmd,op) && xdr_h7_send(&d->bus,&f);
}

static void release(xdr_h7_demo_t *d,uint32_t now,bool error) {
    if (d->state==H7_OFF || d->state==H7_TRIP || d->state==H7_STOPPING) return;
    d->failed=error;
    d->confirmed=false;
    if (d->state==H7_CHECK || d->state==H7_PROBE) {
        d->state=error ? H7_TRIP : H7_OFF;
        return;
    }
    d->state=H7_STOPPING;
    d->feedback_ms=now;
    d->sent_ms=now-10u;
}

static bool position_mode(xdr_mode_t mode) {
    return mode==XDR_MODE_POSITION || mode==XDR_MODE_MIT;
}

static void handle(xdr_h7_demo_t *d,const xdr_can_frame_t *rx,uint32_t now) {
    xdr_feedback_t r;
    if (!xdr_can_unpack(&r,rx) || r.node!=d->cmd.node) return;
    if (d->state==H7_CHECK && xdr_can_matches(&r,&d->cmd,XDR_READ_PARAM)) {
        if (r.kind!=XDR_VALUE || r.size!=1 || r.value[0]!=2) {
            release(d,now,true);
            return;
        }
        d->state=H7_PROBE;
        d->feedback_ms=now;
        if (!send_action(d,XDR_QUERY)) release(d,now,true);
    } else if (d->state==H7_PROBE && xdr_can_matches(&r,&d->cmd,XDR_QUERY)) {
        d->feedback=r;
        if (r.kind!=XDR_STATUS || r.fault || !r.position_valid || !r.velocity_valid ||
            fabsf(r.velocity_rad_s)>.5f) {
            release(d,now,true);
            return;
        }
        d->origin_rad=r.position_rad;
        if (position_mode(d->cmd.mode)) d->cmd.position_rad=d->origin_rad;
        xdr_can_frame_t check;
        if (!xdr_can_pack(&check,&d->cmd,XDR_TARGET)) {
            release(d,now,true);
            return;
        }
        d->feedback_ms=now;
        d->state=H7_ARM;
        if (!send_action(d,XDR_ENABLE)) release(d,now,true);
    } else if (d->state==H7_SWITCH && xdr_can_matches(&r,&d->cmd,XDR_ENABLE)) {
        if (r.kind!=XDR_ACK) {
            // A rejected switch can leave the previous loop running.
            release(d,now,true);
            return;
        }
        d->state=H7_RUN;
        d->feedback_ms=now;
        d->sent_ms=now-10u;
    } else if (d->state==H7_ARM && xdr_can_matches(&r,&d->cmd,XDR_ENABLE)) {
        if (r.kind!=XDR_ACK) { d->failed=true; d->state=H7_TRIP; return; }
        d->state=H7_RUN;
        d->sent_ms=d->target_ms=d->feedback_ms=now;
    } else if (d->state==H7_RUN && d->target_sent && xdr_can_matches(&r,&d->cmd,XDR_TARGET)) {
        d->feedback=r;
        if (r.kind!=XDR_STATUS || r.fault || !r.position_valid || !r.velocity_valid ||
            !r.iq_valid) {
            release(d,now,true);
            return;
        }
        d->confirmed=true;
        d->feedback_ms=now;
    } else if (d->state==H7_STOPPING && xdr_can_matches(&r,&d->cmd,XDR_RELEASE)
               && r.kind==XDR_ACK) {
        d->released=true;
        d->state=d->failed ? H7_TRIP : H7_OFF;
    }
}

void xdr_demo_tick(xdr_h7_demo_t *d,uint32_t now,bool start_edge,bool stop,
                   const xdr_command_t *fresh) {
    bool was_off=d->state==H7_OFF;
    if (stop) release(d,now,false);
    if ((d->state==H7_CHECK || d->state==H7_PROBE || d->state==H7_ARM || d->state==H7_SWITCH || d->state==H7_RUN) &&
        (now-d->feedback_ms>=50 || (d->state==H7_RUN && now-d->target_ms>=100)))
        release(d,now,true);
    for (unsigned k=0;k<16;k++) {
        xdr_can_frame_t f;
        int r=xdr_h7_receive(&d->bus,&f);
        if (r<0) { release(d,now,true); start_edge=false; break; }
        if (!r) break;
        handle(d,&f,now);
    }
    if (was_off && start_edge && !stop && d->state==H7_OFF) {
        xdr_can_frame_t check;
        if (!fresh || fresh->node!=d->cmd.node || !xdr_can_pack(&check,fresh,XDR_ENABLE)) {
            d->failed=true;
            d->state=H7_TRIP;
            return;
        }
        /* Arm with a neutral command. Do not reuse any motion setpoint. */
        d->cmd=(xdr_command_t){.node=fresh->node,.mode=fresh->mode,
                               .kp=fresh->kp,.kd=fresh->kd,.index=0x49};
        d->released=d->confirmed=d->failed=d->target_sent=false;
        d->state=H7_CHECK;
        d->feedback_ms=now;
        if (!send_action(d,XDR_READ_PARAM)) release(d,now,true);
    }
    if (fresh && d->state>=H7_CHECK && d->state<=H7_RUN) {
        const bool changed=fresh->mode!=d->cmd.mode ||
            (fresh->mode==XDR_MODE_MIT && (fresh->kp!=d->cmd.kp || fresh->kd!=d->cmd.kd));
        const bool switching=d->state==H7_RUN && d->confirmed && changed;
        if (fresh->node!=d->cmd.node || (changed && !switching)) {
            release(d,now,true);
        } else if ((d->state==H7_RUN && d->confirmed) || d->state==H7_SWITCH) {
            xdr_can_frame_t check;
            if ((position_mode(fresh->mode) &&
                 (fabsf(fresh->position_rad-d->origin_rad)>d->max_delta_rad ||
                  fabsf(fresh->position_rad)>8388.607f)) ||
                !xdr_can_pack(&check,fresh,XDR_TARGET) ||
                (switching && (fresh->mode>=XDR_MODE_OPEN_ANGLE ||
                               d->cmd.mode>=XDR_MODE_OPEN_ANGLE ||
                               !xdr_can_pack(&check,fresh,XDR_ENABLE)))) {
                release(d,now,true);
            } else {
                d->cmd=*fresh;
                d->target_ms=now;
                if (switching) {
                    d->state=H7_SWITCH;
                    d->feedback_ms=now;
                    d->confirmed=d->target_sent=false;
                    if (!send_action(d,XDR_ENABLE)) release(d,now,true);
                }
            }
        }
    }
    if (d->state==H7_RUN && now-d->sent_ms>=10) {
        d->sent_ms=now;
        if (!send_action(d,XDR_TARGET)) release(d,now,true);
        else d->target_sent=true;
    }
    if (d->state==H7_STOPPING) {
        if (now-d->feedback_ms>=50) { d->failed=true; d->state=H7_TRIP; }
        else if (now-d->sent_ms>=10) {
            d->sent_ms=now;
            (void)send_action(d,XDR_RELEASE);
        }
    }
}
