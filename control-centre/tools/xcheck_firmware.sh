#!/bin/sh
# Re-derives the test vectors in backend/tests from the boat firmware's own C++.
# Run from control-centre/ with the firmware beside it (../firmware).
set -e
FW=${FW:-../firmware}
T=$(mktemp -d)
cat > "$T/x.cpp" <<'CPP'
#include "core/protocol.h"
#include "core/route.h"
#include <stdio.h>
#include <string.h>
using namespace ms60;
int main(){
  uint8_t key[16]; for(int i=0;i<16;i++) key[i]=0x30+i;
  Frame f; f.net=1; f.src=7; f.dst=0; f.seq=1234; f.ttl=4; f.hops=2; f.type=MsgType::Status;
  MsgStatus s{}; s.utc=1765000000; s.lat_e7=242900000; s.lon_e7=533000000; s.heading_d10=1234; s.speed_cms=40; s.mode=2;
  s.faults=0x1001; s.soc_pct=77; s.depth_cm=60; s.route_version=3; s.wp_index=5;
  memcpy(f.payload,&s,sizeof s); f.len=sizeof s;
  uint8_t out[128]; size_t n=encodeFrame(f,key,out,sizeof out);
  printf("FW_STATUS_FRAME = "); for(size_t i=0;i<n;i++) printf("%02x",out[i]); printf("\n");
  Route r; r.hdr.version=9; r.hdr.sector=2; r.hdr.count=3; r.hdr.loop=1; r.hdr.park_count=1;
  for(int i=0;i<3;i++) r.wp[i]={242900000+i*1000, 533000000-i*777, uint8_t(i*10), uint8_t(i), uint16_t(i*30)};
  r.park[0]={242800000,532900000,0,4,0}; r.seal(); printf("FW_ROUTE_CRC = 0x%08X\n", r.hdr.crc);
}
CPP
g++ -std=c++17 -I"$FW/src" "$T/x.cpp" "$FW/src/core/protocol.cpp" "$FW/src/core/aes128.cpp" "$FW/src/core/route.cpp" -o "$T/x"
"$T/x"
