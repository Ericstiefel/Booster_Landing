#include "render/image.h"
#include <windows.h>
#include <wincodec.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>

static std::string path_of(const std::string& name) { return std::string(ASSET_DIR) + "/" + name; }
[[noreturn]] static void fail(const std::string& name) {
    std::fprintf(stderr, "Error: could not read %s\n", path_of(name).c_str());
    std::exit(1);
}

Image load_jpg(const std::string& name) {
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    IWICImagingFactory* factory = nullptr;
    IWICBitmapDecoder* decoder = nullptr;
    IWICBitmapFrameDecode* frame = nullptr;
    IWICFormatConverter* conv = nullptr;
    const std::string p = path_of(name);
    std::wstring wide(p.size() + 1, 0);
    MultiByteToWideChar(CP_ACP, 0, p.c_str(), -1, &wide[0], (int)wide.size());
    Image im;
    UINT w = 0, h = 0;
    bool ok = SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory))) &&
              SUCCEEDED(factory->CreateDecoderFromFilename(wide.c_str(), nullptr, GENERIC_READ, WICDecodeMetadataCacheOnDemand, &decoder)) &&
              SUCCEEDED(decoder->GetFrame(0, &frame)) && SUCCEEDED(factory->CreateFormatConverter(&conv)) &&
              SUCCEEDED(conv->Initialize(frame, GUID_WICPixelFormat24bppRGB, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom)) &&
              SUCCEEDED(conv->GetSize(&w, &h));
    if (ok) {
        im.w = (int)w; im.h = (int)h;
        im.rgb.resize((size_t)w * h * 3);
        ok = SUCCEEDED(conv->CopyPixels(nullptr, w * 3, (UINT)im.rgb.size(), im.rgb.data()));
    }
    for (IUnknown* u : {(IUnknown*)conv, (IUnknown*)frame, (IUnknown*)decoder, (IUnknown*)factory}) if (u) u->Release();
    if (!ok) fail(name);
    return im;
}

HdrImage load_hdr(const std::string& name) {
    FILE* f = std::fopen(path_of(name).c_str(), "rb");
    if (!f) fail(name);
    HdrImage im;
    char line[256];
    while (std::fgets(line, sizeof line, f)) if (std::sscanf(line, "-Y %d +X %d", &im.h, &im.w) == 2) break;
    if (im.w < 8 || im.h < 1 || im.w > 32767 || im.h > 32767) fail(name);
    im.rgb.resize((size_t)im.w * im.h * 3);
    std::vector<unsigned char> row((size_t)im.w * 4);
    for (int y = 0; y < im.h; ++y) {  // each row is run-length coded, one channel at a time
        if (std::fgetc(f) != 2 || std::fgetc(f) != 2 || std::fgetc(f) < 0 || std::fgetc(f) < 0) fail(name);
        for (int c = 0; c < 4; ++c)
            for (int x = 0; x < im.w;) {
                int n = std::fgetc(f);
                if (n <= 0) fail(name);
                bool run = n > 128;
                if (run) n -= 128;
                if (x + n > im.w) fail(name);
                int v = run ? std::fgetc(f) : 0;
                while (n--) row[(size_t)x++ * 4 + c] = (unsigned char)(run ? v : std::fgetc(f));
            }
        for (int x = 0; x < im.w; ++x) {
            float s = std::ldexp(1.0f, row[x * 4 + 3] - 136);
            for (int c = 0; c < 3; ++c) im.rgb[((size_t)y * im.w + x) * 3 + c] = row[x * 4 + c] * s;
        }
    }
    std::fclose(f);
    return im;
}
