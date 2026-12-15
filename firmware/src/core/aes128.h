// Self-contained AES-128 (encrypt direction only), CTR mode and AES-CMAC
// (RFC 4493). Kept in the core so the radio protocol does not depend on
// which mbedTLS / PSA crypto version a given Arduino-ESP32 release ships.
// Verified against FIPS-197 and RFC 4493 test vectors in test/test_main.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ms60 {

class Aes128 {
public:
    explicit Aes128(const uint8_t key[16]);
    void encryptBlock(const uint8_t in[16], uint8_t out[16]) const;
    // CTR: counter block = nonce (16 bytes); the last 4 bytes count up (big-endian).
    void ctr(const uint8_t nonce[16], const uint8_t* in, uint8_t* out, size_t n) const;
    void cmac(const uint8_t* msg, size_t n, uint8_t tag[16]) const;

private:
    uint8_t rk_[176];
};

}  // namespace ms60
