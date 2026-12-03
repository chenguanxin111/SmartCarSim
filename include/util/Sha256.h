#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace util {

struct PlatformVerifyResult {
    std::string status = "UNCHECKED";  // "VERIFIED" | "MODIFIED" | "UNCHECKED"
    std::string short_hash = "00000000";
    std::string full_hash;
    std::vector<std::string> modified_files;
};

std::string sha256Bytes(const uint8_t* data, size_t len);
std::string sha256String(const std::string& text);
std::string sha256FileNormalized(const std::filesystem::path& path, bool* ok = nullptr);

std::string resolveManifestPath(const std::string& explicit_path = "");
PlatformVerifyResult verifyPlatformIntegrity(const std::string& manifest_path = "");

}  // namespace util
