#pragma once
// Writes 8-bit RGB pixels (top row first). Returns false if the file can't be written.
bool write_png(const char* path, int w, int h, const unsigned char* rgb);
