#pragma once
#include "PosWaitDebug.h"
#include <string.h>

namespace PosWaitDebugTransport {
template<class State>
inline bool accept(const PosWaitDebug::Fragment& p,uint32_t now,State& r){
    using namespace PosWaitDebug;
    if(p.magic!=MAGIC||p.part>=PARTS||uint32_t(p.age8Ms)*8>=TRANSFER_MS)return false;
    if(r.posWaitDebugValid&&uint32_t(now-r.posWaitDebugLocalMs)<FRESH_MS){
        const int16_t delta=int16_t(p.snapshotId-uint16_t(r.posWaitDebug.sequence));
        if(delta<=0)return delta==0; // a repeat never refreshes freshness
    }
    auto& b=r.posWaitDebugPending;
    if(!b.active||uint32_t(now-b.startMs)>=TRANSFER_MS||p.snapshotId!=b.id){
        if(b.active&&uint32_t(now-b.startMs)<TRANSFER_MS&&int16_t(p.snapshotId-b.id)<0)return false;
        if(b.active&&b.mask)++r.posWaitDebugIncomplete;
        b=typename State::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    const unsigned offset=unsigned(p.part)*PART_BYTES;const uint8_t bit=uint8_t(1U<<p.part);
    if(b.mask&bit){
        if(memcmp(b.bytes+offset,p.payload,PART_BYTES)==0)return true;
        b.active=false;++r.posWaitDebugIncomplete;return false;
    }
    memcpy(b.bytes+offset,p.payload,PART_BYTES);b.mask|=bit;
    if(b.mask!=uint8_t((1U<<PARTS)-1U))return true;
    Snapshot d;memcpy(&d,b.bytes,sizeof(d));b.active=false;
    if(uint32_t(now-b.captureMs)>=TRANSFER_MS||uint16_t(d.sequence)!=p.snapshotId||!d.session||
       d.phase>5||d.waitPhase>5||d.eventStatus>TooLate||(d.inputDropMask&~2047U))return false;
    r.posWaitDebug=d;r.posWaitDebugValid=true;r.posWaitDebugLocalMs=b.captureMs;return true;
}
}
