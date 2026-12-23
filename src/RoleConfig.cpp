#include "RoleConfig.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_partition.h"
#endif

namespace {

constexpr uint8_t  MAGIC[4]       = {'G', 'B', 'C', 'F'};
constexpr uint16_t FORMAT_VERSION = 1;
constexpr size_t   HEADER_SIZE    = 8;
constexpr size_t   CRC_SIZE       = 4;
[[maybe_unused]] constexpr size_t MAX_IMAGE = 4096; // the partition's size

uint32_t crc32(const uint8_t* data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

uint16_t le16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t le32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// Copies [value, value+length) into a fixed buffer, NUL-terminated. Over-long
// values are rejected rather than truncated (a truncated password would fail
// confusingly much later).
template <size_t N>
bool assign(char (&dest)[N], const char* value, size_t length)
{
    if (length >= N) return false;
    memcpy(dest, value, length);
    dest[length] = '\0';
    return true;
}

bool parseInt(const char* value, size_t length, long minValue, long maxValue, long& out)
{
    char buffer[12];
    if (length == 0 || length >= sizeof(buffer)) return false;
    memcpy(buffer, value, length);
    buffer[length] = '\0';
    char* end = nullptr;
    long parsed = strtol(buffer, &end, 10);
    if (*end != '\0' || parsed < minValue || parsed > maxValue) return false;
    out = parsed;
    return true;
}

bool keyIs(const char* key, size_t length, const char* name)
{
    return strlen(name) == length && memcmp(key, name, length) == 0;
}

} // namespace

bool RoleConfig::parse(const uint8_t* image, size_t length, RoleConfig& out)
{
    if (length < HEADER_SIZE + CRC_SIZE || memcmp(image, MAGIC, sizeof(MAGIC)) != 0) return false;
    if (le16(image + 4) != FORMAT_VERSION) return false;
    const size_t payloadLength = le16(image + 6);
    if (HEADER_SIZE + payloadLength + CRC_SIZE > length) return false;
    const uint8_t* payload = image + HEADER_SIZE;
    if (crc32(payload, payloadLength) != le32(payload + payloadLength)) return false;

    RoleConfig config;
    bool roleSeen = false;
    size_t pos = 0;
    while (pos < payloadLength) {
        const char* line = reinterpret_cast<const char*>(payload + pos);
        const void* newline = memchr(line, '\n', payloadLength - pos);
        const size_t lineLength = newline ? static_cast<const char*>(newline) - line : payloadLength - pos;
        pos += lineLength + 1;

        const void* equals = memchr(line, '=', lineLength);
        if (!equals) continue;
        const char* key = line;
        const size_t keyLength = static_cast<const char*>(equals) - line;
        const char* value = key + keyLength + 1;
        const size_t valueLength = lineLength - keyLength - 1;

        bool ok = true;
        long number = 0;
        if (keyIs(key, keyLength, "role")) {
            if (valueLength == 4 && memcmp(value, "base", 4) == 0) config.role = BridgeRole::Base;
            else if (valueLength == 5 && memcmp(value, "rover", 5) == 0) config.role = BridgeRole::Rover;
            else ok = false;
            roleSeen = ok;
        } else if (keyIs(key, keyLength, "wifi_ssid")) {
            ok = assign(config.wifiSsid, value, valueLength);
        } else if (keyIs(key, keyLength, "wifi_password")) {
            ok = assign(config.wifiPassword, value, valueLength);
        } else if (keyIs(key, keyLength, "caster_host")) {
            ok = assign(config.casterHost, value, valueLength);
        } else if (keyIs(key, keyLength, "caster_port")) {
            ok = parseInt(value, valueLength, 1, 65535, number);
            if (ok) config.casterPort = static_cast<uint16_t>(number);
        } else if (keyIs(key, keyLength, "mountpoint")) {
            ok = assign(config.mountpoint, value, valueLength);
        } else if (keyIs(key, keyLength, "source_password")) {
            ok = assign(config.sourcePassword, value, valueLength);
        } else if (keyIs(key, keyLength, "gnss_baud")) {
            ok = parseInt(value, valueLength, 9600, 921600, number);
            if (ok) config.gnssBaud = static_cast<int>(number);
        }
        if (!ok) {
            printf("[Config] Invalid value for '%.*s'\r\n", static_cast<int>(keyLength), key);
            return false;
        }
    }
    if (!roleSeen) return false;

    config.fromPartition = true;
    out = config;
    return true;
}

RoleConfig RoleConfig::load()
{
    RoleConfig config;
#ifdef ESP_PLATFORM
    const esp_partition_t* partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x40), "bridgecfg");
    if (!partition) {
        printf("[Config] No bridgecfg partition; running as ROVER with defaults\r\n");
        return config;
    }
    static uint8_t image[MAX_IMAGE];
    const size_t length = partition->size < sizeof(image) ? partition->size : sizeof(image);
    if (esp_partition_read(partition, 0, image, length) != ESP_OK) {
        printf("[Config] bridgecfg unreadable; running as ROVER with defaults\r\n");
        return config;
    }
    if (image[0] == 0xFF && image[1] == 0xFF) {
        printf("[Config] bridgecfg is blank; running as ROVER with defaults\r\n");
        return config;
    }
    if (!parse(image, length, config)) {
        printf("[Config] bridgecfg is invalid (bad magic/CRC/value); running as ROVER with defaults\r\n");
        return RoleConfig();
    }
    printf("[Config] Role %s (from bridgecfg)\r\n", config.roleName());
#endif
    return config;
}
