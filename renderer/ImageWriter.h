#pragma once
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace rt {
// 零第三方依赖：将 RGB 像素数组（行从上到下，每像素 3 字节）保存为 24 位 BMP 图片
inline bool writeBMP(const std::string& path, int width, int height,
                     const std::vector<std::uint8_t>& rgb) {
    if (width <= 0 || height <= 0) return false;
    if (rgb.size() != static_cast<std::size_t>(width) * height * 3) return false;

    const std::uint32_t rowStride = static_cast<std::uint32_t>(width * 3);
    const std::uint32_t padding = (4 - (rowStride % 4)) % 4;
    const std::uint32_t paddedRow = rowStride + padding;
    const std::uint32_t dataSize = paddedRow * static_cast<std::uint32_t>(height);
    const std::uint32_t fileSize = 54 + dataSize;

    std::ofstream out(path, std::ios::binary);
    if (!out) return false;

    auto writeU16 = [&](std::uint16_t v) {
        out.put(static_cast<char>(v & 0xFF));
        out.put(static_cast<char>((v >> 8) & 0xFF));
    };
    auto writeU32 = [&](std::uint32_t v) {
        out.put(static_cast<char>(v & 0xFF));
        out.put(static_cast<char>((v >> 8) & 0xFF));
        out.put(static_cast<char>((v >> 16) & 0xFF));
        out.put(static_cast<char>((v >> 24) & 0xFF));
    };

    // BITMAPFILEHEADER (14 bytes)
    out.put('B');
    out.put('M');
    writeU32(fileSize);
    writeU16(0);
    writeU16(0);
    writeU32(54);

    // BITMAPINFOHEADER (40 bytes)
    writeU32(40);
    writeU32(static_cast<std::uint32_t>(width));
    writeU32(static_cast<std::uint32_t>(height));
    writeU16(1);  // planes
    writeU16(24); // 24-bit BGR
    writeU32(0);  // 无压缩
    writeU32(dataSize);
    writeU32(2835); // 72 DPI
    writeU32(2835);
    writeU32(0);
    writeU32(0);

    // BMP 默认从底行向上存储，且通道顺序为 B, G, R
    const char zeros[3] = {0, 0, 0};
    for (int y = height - 1; y >= 0; --y) {
        const std::size_t rowOffset = static_cast<std::size_t>(y) * width * 3;
        for (int x = 0; x < width; ++x) {
            const std::size_t i = rowOffset + static_cast<std::size_t>(x) * 3;
            out.put(static_cast<char>(rgb[i + 2])); // B
            out.put(static_cast<char>(rgb[i + 1])); // G
            out.put(static_cast<char>(rgb[i + 0])); // R
        }
        if (padding > 0) out.write(zeros, padding);
    }

    return static_cast<bool>(out);
}
} // namespace rt
