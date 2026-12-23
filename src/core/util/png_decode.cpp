#include "core/util/png_decode.h"
#include "core/util/utf8_path.h"
#include <array>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>

namespace rnr::util {
namespace {

constexpr uint32_t kMaxSide = 8192;

// DEFLATE (RFC 1951). Every read is checked: a damaged file ends the decoding, it never reads or writes out of bounds.
class Inflater {
public:
    Inflater(const uint8_t* d, size_t n, size_t max_out) : d_(d), n_(n), max_out_(max_out) {}

    bool run(std::vector<uint8_t>& out) {
        for (;;) {
            const int last = bits(1);
            const int type = bits(2);
            if (fail_) return false;
            bool ok = false;
            if (type == 0) ok = stored(out);
            else if (type == 1) ok = fixed(out);
            else if (type == 2) ok = dynamic(out);
            if (!ok || fail_) return false;
            if (last) return true;
        }
    }

private:
    struct Huffman {
        std::array<uint16_t, 16>  count{};  // Codes of each length
        std::array<uint16_t, 288> symbol{}; // Symbols in code order

        bool build(const uint8_t* lengths, int n) {
            count.fill(0);
            for (int i = 0; i < n; ++i) ++count[lengths[i]];
            int left = 1; // Free codes: more codes than fit means a damaged file
            for (int len = 1; len < 16; ++len) {
                left = left * 2 - count[static_cast<size_t>(len)];
                if (left < 0) return false;
            }
            std::array<uint16_t, 16> at{};
            for (size_t len = 1; len < 15; ++len) at[len + 1] = static_cast<uint16_t>(at[len] + count[len]);
            for (int i = 0; i < n; ++i) {
                if (lengths[i]) symbol[at[lengths[i]]++] = static_cast<uint16_t>(i);
            }
            return true;
        }
    };

    int bits(int need) {
        while (bit_count_ < need) {
            if (pos_ >= n_) { fail_ = true; return 0; }
            bit_buf_ |= static_cast<uint32_t>(d_[pos_++]) << bit_count_;
            bit_count_ += 8;
        }
        const int v = static_cast<int>(bit_buf_ & ((1u << need) - 1u));
        bit_buf_ >>= need;
        bit_count_ -= need;
        return v;
    }

    int symbol(const Huffman& h) {
        int code = 0, first = 0, index = 0;
        for (size_t len = 1; len < 16; ++len) {
            code |= bits(1);
            if (fail_) return -1;
            const int count = h.count[len];
            if (code - count < first) return h.symbol[static_cast<size_t>(index + (code - first))];
            index += count;
            first = (first + count) * 2;
            code *= 2;
        }
        return -1;
    }

    bool stored(std::vector<uint8_t>& out) {
        bit_buf_ = 0; // The rest of the current byte is not used
        bit_count_ = 0;
        if (n_ - pos_ < 4) return false;
        const size_t len = d_[pos_] | (static_cast<size_t>(d_[pos_ + 1]) << 8);
        const size_t inv = d_[pos_ + 2] | (static_cast<size_t>(d_[pos_ + 3]) << 8);
        pos_ += 4;
        if (len != (~inv & 0xFFFFu) || n_ - pos_ < len || out.size() + len > max_out_) return false;
        out.insert(out.end(), d_ + pos_, d_ + pos_ + len);
        pos_ += len;
        return true;
    }

    bool fixed(std::vector<uint8_t>& out) {
        std::array<uint8_t, 288> l{};
        for (size_t i = 0; i < 288; ++i) l[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
        std::array<uint8_t, 30> d{};
        d.fill(5);
        Huffman lit, dist;
        return lit.build(l.data(), 288) && dist.build(d.data(), 30) && codes(out, lit, dist);
    }

    bool dynamic(std::vector<uint8_t>& out) {
        static constexpr uint8_t kOrder[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
        const int nlen = bits(5) + 257, ndist = bits(5) + 1, ncode = bits(4) + 4;
        if (fail_ || nlen > 286 || ndist > 30) return false;
        std::array<uint8_t, 320> lengths{};
        for (int i = 0; i < ncode; ++i) lengths[kOrder[i]] = static_cast<uint8_t>(bits(3));
        Huffman lit, dist;
        if (fail_ || !lit.build(lengths.data(), 19)) return false;
        lengths.fill(0);
        int i = 0;
        while (i < nlen + ndist) {
            const int s = symbol(lit);
            if (s < 0) return false;
            if (s < 16) {
                lengths[static_cast<size_t>(i++)] = static_cast<uint8_t>(s);
                continue;
            }
            uint8_t value = 0;
            int repeat = 0;
            if (s == 16) {
                if (i == 0) return false;
                value = lengths[static_cast<size_t>(i - 1)];
                repeat = 3 + bits(2);
            } else {
                repeat = s == 17 ? 3 + bits(3) : 11 + bits(7);
            }
            if (fail_ || i + repeat > nlen + ndist) return false;
            while (repeat-- > 0) lengths[static_cast<size_t>(i++)] = value;
        }
        return lit.build(lengths.data(), nlen) && dist.build(lengths.data() + nlen, ndist) && codes(out, lit, dist);
    }

    bool codes(std::vector<uint8_t>& out, const Huffman& lit, const Huffman& dist) {
        static constexpr uint16_t kLen[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59,
                                              67, 83, 99, 115, 131, 163, 195, 227, 258};
        static constexpr uint8_t kLenBits[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3,
                                                 4, 4, 4, 4, 5, 5, 5, 5, 0};
        static constexpr uint16_t kDist[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513,
                                               769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
        static constexpr uint8_t kDistBits[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8,
                                                  9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
        for (;;) {
            int s = symbol(lit);
            if (s < 0) return false;
            if (s == 256) return true;
            if (s < 256) {
                if (out.size() >= max_out_) return false;
                out.push_back(static_cast<uint8_t>(s));
                continue;
            }
            s -= 257;
            if (s >= 29) return false;
            const size_t len = static_cast<size_t>(kLen[s] + bits(kLenBits[s]));
            const int ds = symbol(dist);
            if (ds < 0 || ds >= 30) return false;
            const size_t back = static_cast<size_t>(kDist[ds] + bits(kDistBits[ds]));
            if (fail_ || back > out.size() || out.size() + len > max_out_) return false;
            for (size_t k = 0; k < len; ++k) out.push_back(out[out.size() - back]);
        }
    }

    const uint8_t* d_;
    size_t   n_;
    size_t   max_out_;
    size_t   pos_ = 0;
    uint32_t bit_buf_ = 0;
    int      bit_count_ = 0;
    bool     fail_ = false;
};

uint32_t be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

uint8_t paeth(int a, int b, int c) {
    const int p = a + b - c;
    const int pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    return static_cast<uint8_t>(pa <= pb && pa <= pc ? a : pb <= pc ? b : c);
}

} // namespace

bool decodePng(const uint8_t* data, size_t size, RgbaImage& out) {
    static constexpr uint8_t kSignature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (!data || size < 8 || std::memcmp(data, kSignature, 8) != 0) return false;

    uint32_t w = 0, h = 0;
    int color = -1;
    std::vector<uint8_t> idat;
    std::array<uint8_t, 256 * 4> palette{};
    for (size_t i = 0; i < 256; ++i) palette[i * 4 + 3] = 255;

    size_t pos = 8;
    bool end = false;
    while (!end && size - pos >= 12) {
        const size_t len = be32(data + pos);
        const uint8_t* type = data + pos + 4;
        const uint8_t* body = data + pos + 8;
        if (len > size - pos - 12) return false;
        const auto is = [&](const char* t) { return std::memcmp(type, t, 4) == 0; };
        if (is("IHDR")) {
            if (len != 13) return false;
            w = be32(body);
            h = be32(body + 4);
            color = body[9];
            if (body[8] != 8 || body[12] != 0) return false; // Only 8 bits per channel, not interlaced
        } else if (is("PLTE")) {
            for (size_t i = 0; i < len / 3 && i < 256; ++i) std::memcpy(&palette[i * 4], body + i * 3, 3);
        } else if (is("tRNS") && color == 3) {
            for (size_t i = 0; i < len && i < 256; ++i) palette[i * 4 + 3] = body[i];
        } else if (is("IDAT")) {
            idat.insert(idat.end(), body, body + len);
        } else if (is("IEND")) {
            end = true;
        }
        pos += 12 + len;
    }
    const size_t channels = color == 0 || color == 3 ? 1 : color == 4 ? 2 : color == 2 ? 3 : color == 6 ? 4 : 0;
    if (!end || channels == 0 || w == 0 || h == 0 || w > kMaxSide || h > kMaxSide || idat.size() < 6) return false;

    const size_t stride = w * channels;
    const size_t raw_size = (stride + 1) * h;
    std::vector<uint8_t> raw;
    raw.reserve(raw_size);
    if (!Inflater(idat.data() + 2, idat.size() - 2, raw_size).run(raw) || raw.size() != raw_size) return false;

    RgbaImage img;
    img.width  = static_cast<int>(w);
    img.height = static_cast<int>(h);
    img.pixels.resize(static_cast<size_t>(w) * h * 4);
    const std::vector<uint8_t> no_row(stride, 0);
    const uint8_t* above = no_row.data();
    for (size_t y = 0; y < h; ++y) {
        uint8_t* line = raw.data() + y * (stride + 1);
        const uint8_t filter = line[0];
        uint8_t* row = line + 1;
        if (filter > 4) return false;
        for (size_t x = 0; x < stride; ++x) {
            const int a = x >= channels ? row[x - channels] : 0;
            const int b = above[x];
            const int c = x >= channels ? above[x - channels] : 0;
            const int add = filter == 1 ? a : filter == 2 ? b : filter == 3 ? (a + b) / 2 : filter == 4 ? paeth(a, b, c) : 0;
            row[x] = static_cast<uint8_t>(row[x] + add);
        }
        uint8_t* dst = img.pixels.data() + y * w * 4;
        for (size_t x = 0; x < w; ++x, dst += 4) {
            const uint8_t* s = row + x * channels;
            if (color == 3) {
                std::memcpy(dst, &palette[static_cast<size_t>(*s) * 4], 4);
            } else {
                dst[0] = s[0];
                dst[1] = channels >= 3 ? s[1] : s[0];
                dst[2] = channels >= 3 ? s[2] : s[0];
                dst[3] = channels == 4 ? s[3] : channels == 2 ? s[1] : 255;
            }
        }
        above = row;
    }
    out = std::move(img);
    return true;
}

bool loadPngFile(const std::string& path, RgbaImage& out) {
    std::ifstream ifs(pathFromUtf8(path), std::ios::binary);
    if (!ifs) return false;
    const std::vector<char> bytes((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return decodePng(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size(), out);
}

} // namespace rnr::util
