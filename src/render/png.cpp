// PNG writer using uncompressed deflate blocks: large files, no dependencies.
#include "render/png.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <vector>

using Bytes = std::vector<uint8_t>;
static void be32(Bytes& b, uint32_t v) { for (int s = 24; s >= 0; s -= 8) b.push_back(uint8_t(v >> s)); }

static void chunk(FILE* f, const char* type, const Bytes& data) {
    static uint32_t table[256];
    if (!table[1]) for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        table[i] = c;
    }
    Bytes out;
    be32(out, (uint32_t)data.size());
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), data.begin(), data.end());
    uint32_t crc = ~0u;
    for (size_t i = 4; i < out.size(); ++i) crc = table[(crc ^ out[i]) & 255] ^ (crc >> 8);
    be32(out, ~crc);
    fwrite(out.data(), 1, out.size(), f);
}

bool write_png(const char* path, int w, int h, const unsigned char* rgb) {
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    const uint8_t sig[] = {137, 80, 78, 71, 13, 10, 26, 10};
    fwrite(sig, 1, 8, f);
    Bytes hdr;
    be32(hdr, w); be32(hdr, h);
    for (int v : {8, 2, 0, 0, 0}) hdr.push_back((uint8_t)v);
    chunk(f, "IHDR", hdr);

    Bytes raw;
    raw.reserve((size_t)h * (w * 3 + 1));
    for (int y = 0; y < h; ++y) {
        raw.push_back(0);
        raw.insert(raw.end(), rgb + (size_t)y * w * 3, rgb + (size_t)(y + 1) * w * 3);
    }
    Bytes z = {0x78, 0x01};
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    for (size_t i = 0; i < raw.size(); i += 65535) {
        size_t n = std::min<size_t>(65535, raw.size() - i);
        z.push_back(i + n == raw.size());
        z.push_back(n & 255); z.push_back(uint8_t(n >> 8));
        z.push_back(~n & 255); z.push_back(uint8_t(~n >> 8));
        z.insert(z.end(), raw.begin() + i, raw.begin() + i + n);
    }
    be32(z, b << 16 | a);
    chunk(f, "IDAT", z);
    chunk(f, "IEND", {});
    return fclose(f) == 0;
}
