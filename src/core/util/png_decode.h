#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rnr::util {

struct RgbaImage {
    int width  = 0;
    int height = 0;
    std::vector<uint8_t> pixels; // RGBA, top row first
};

// Decodes the PNG files the app ships (screenshots of the user manual): 8 bits per channel, gray / RGB / palette with
// or without alpha, not interlaced. Returns false for anything else and for damaged files.
bool decodePng(const uint8_t* data, size_t size, RgbaImage& out);
bool loadPngFile(const std::string& path, RgbaImage& out);

} // namespace rnr::util
