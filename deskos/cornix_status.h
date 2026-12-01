#ifndef DESKOS_CORNIX_STATUS_H
#define DESKOS_CORNIX_STATUS_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

enum { CX_FRAME_SIZE=14, CX_UNKNOWN=255, CX_TIMEOUT_MS=1500,
       CX_HOST_CONNECTED=1, CX_PROFILE_OPEN=2, CX_CAPS=4, CX_SCROLL=8 };
struct cx_snapshot { uint16_t seq; uint8_t layer, profile, flags, lh, rh, central; };
struct cx_rx { uint8_t buf[CX_FRAME_SIZE]; size_t used;
    bool valid; uint32_t last_ms; struct cx_snapshot latest; };
static inline uint16_t cx_crc(const uint8_t *p,size_t n){
    uint16_t crc=0xffff;
    while(n--){crc^=(uint16_t)*p++<<8;for(unsigned i=0;i<8;i++)
        crc=(uint16_t)((crc&0x8000u)?((uint32_t)crc<<1)^0x1021u:((uint32_t)crc<<1));}
    return crc;
}
static inline bool cx_battery(uint8_t b){return b<=100||b==CX_UNKNOWN;}
static inline bool cx_fields(const struct cx_snapshot *s){
    return (s->layer<32||s->layer==CX_UNKNOWN)&&(s->profile<5||s->profile==CX_UNKNOWN)
      && !(s->flags&0xf0) && (s->flags&3)!=3
      && (s->profile!=CX_UNKNOWN || !(s->flags&3))
      && cx_battery(s->lh)&&cx_battery(s->rh)&&cx_battery(s->central);
}
static inline bool cx_encode(uint8_t out[CX_FRAME_SIZE],const struct cx_snapshot *s){
    if(!out||!s||!cx_fields(s))return false;
    out[0]=0xa5;out[1]=0x5a;out[2]=1;out[3]=8;
    out[4]=(uint8_t)s->seq;out[5]=(uint8_t)(s->seq>>8);
    out[6]=s->layer;out[7]=s->profile;out[8]=s->flags;
    out[9]=s->lh;out[10]=s->rh;out[11]=s->central;
    uint16_t c=cx_crc(out+2,10);out[12]=(uint8_t)c;out[13]=(uint8_t)(c>>8);
    return true;
}
static inline void cx_reset(struct cx_rx *r){memset(r,0,sizeof(*r));}
static inline bool cx_fresh(struct cx_rx *r,uint32_t now){
    if(r->valid&&(uint32_t)(now-r->last_ms)>=CX_TIMEOUT_MS)r->valid=false;
    return r->valid;
}
static inline bool cx_decode(const uint8_t *p,struct cx_snapshot *s){
    if(p[0]!=0xa5||p[1]!=0x5a||p[2]!=1||p[3]!=8||
       cx_crc(p+2,10)!=(uint16_t)(p[12]|((uint16_t)p[13]<<8)))return false;
    *s=(struct cx_snapshot){.seq=(uint16_t)(p[4]|((uint16_t)p[5]<<8)),
      .layer=p[6],.profile=p[7],.flags=p[8],.lh=p[9],.rh=p[10],.central=p[11]};
    return cx_fields(s);
}
/* Bounded sliding buffer, no heap. A corrupt/truncated frame cannot grow it.
 * Keep possible overlapping sync suffix after invalid input. */
static inline bool cx_feed(struct cx_rx *r,uint8_t b,uint32_t now){
    (void)cx_fresh(r,now);
    if(r->used==0){if(b==0xa5)r->buf[r->used++]=b;return false;}
    if(r->used==1&&b!=0x5a){r->used=(b==0xa5)?1:0;return false;}
    r->buf[r->used++]=b;
    if(r->used<CX_FRAME_SIZE)return false;
    struct cx_snapshot s;
    if(cx_decode(r->buf,&s)){
        r->used=0;
        uint16_t d=(uint16_t)(s.seq-r->latest.seq);
        if(r->valid&&(d==0||d>=0x8000u))return false;
        r->latest=s;r->last_ms=now;r->valid=true;return true;
    }
    size_t i=1;
    while(i+1<CX_FRAME_SIZE && !(r->buf[i]==0xa5&&r->buf[i+1]==0x5a))i++;
    if(i+1<CX_FRAME_SIZE){r->used=CX_FRAME_SIZE-i;memmove(r->buf,r->buf+i,r->used);}
    else {r->used=(r->buf[CX_FRAME_SIZE-1]==0xa5)?1:0;if(r->used)r->buf[0]=0xa5;}
    return false;
}
#endif
