#include "protocol.h"

#include <string.h>

#include "aes128.h"

namespace ms60 {
namespace {

void ctrCrypt(const uint8_t key[16], const uint8_t* hdr, const uint8_t* in, uint8_t* out, size_t n) {
    // Nonce: net | src | seq | type, then a block counter. Unique per frame as
    // long as the origin sequence never repeats (it is persisted, see Mesh).
    uint8_t nonce[16] = {0};
    nonce[0] = hdr[1];
    memcpy(&nonce[1], &hdr[2], 2);
    memcpy(&nonce[3], &hdr[6], 2);
    nonce[5] = hdr[9];
    Aes128(key).ctr(nonce, in, out, n);
}

bool cmac4(const uint8_t key[16], const uint8_t* data, size_t n, uint8_t tag[4]) {
    uint8_t full[16];
    Aes128(key).cmac(data, n, full);
    memcpy(tag, full, 4);
    return true;
}

}  // namespace

size_t encodeFrame(const Frame& f, const uint8_t key[16], uint8_t* out, size_t max) {
    size_t n = FRAME_HDR + f.len + FRAME_MIC;
    if (f.len > MAX_PAYLOAD || n > max) return 0;
    out[0] = 0xA0 | (cfg::PROTOCOL_VERSION & 0x0F);
    out[1] = f.net;
    memcpy(&out[2], &f.src, 2);
    memcpy(&out[4], &f.dst, 2);
    memcpy(&out[6], &f.seq, 2);
    out[8] = 0;  // zero while computing the tag
    out[9] = uint8_t(f.type);
    ctrCrypt(key, out, f.payload, &out[FRAME_HDR], f.len);
    if (!cmac4(key, out, FRAME_HDR + f.len, &out[FRAME_HDR + f.len])) return 0;
    out[8] = uint8_t((f.ttl & 0x0F) << 4 | (f.hops & 0x0F));
    return n;
}

bool decodeFrame(const uint8_t* in, size_t len, const uint8_t key[16], Frame* f) {
    if (len < FRAME_HDR + FRAME_MIC || len > cfg::MAX_FRAME) return false;
    if ((in[0] & 0xF0) != 0xA0 || (in[0] & 0x0F) != cfg::PROTOCOL_VERSION) return false;
    uint8_t buf[cfg::MAX_FRAME];
    memcpy(buf, in, len);
    uint8_t ttlhops = buf[8];
    buf[8] = 0;
    size_t plen = len - FRAME_HDR - FRAME_MIC;
    uint8_t tag[4];
    if (!cmac4(key, buf, FRAME_HDR + plen, tag)) return false;
    uint8_t diff = 0;
    for (int i = 0; i < 4; i++) diff |= tag[i] ^ buf[FRAME_HDR + plen + i];
    if (diff) return false;
    f->net = buf[1];
    memcpy(&f->src, &buf[2], 2);
    memcpy(&f->dst, &buf[4], 2);
    memcpy(&f->seq, &buf[6], 2);
    f->ttl = ttlhops >> 4;
    f->hops = ttlhops & 0x0F;
    f->type = MsgType(buf[9]);
    f->len = uint8_t(plen);
    ctrCrypt(key, buf, &buf[FRAME_HDR], f->payload, plen);
    return true;
}

void setFrameTtl(uint8_t* frame, uint8_t ttl, uint8_t hops) {
    frame[8] = uint8_t((ttl & 0x0F) << 4 | (hops & 0x0F));
}

}  // namespace ms60
