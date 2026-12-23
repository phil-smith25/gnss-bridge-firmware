// Host test for RoleConfig::parse, against images produced by
// tools/flash_bridge.py (so the two sides of the format can't drift apart).
//   python3 host_tests/make_role_config_fixtures.py /tmp/gbcf
//   c++ -std=c++17 -I include src/RoleConfig.cpp host_tests/test_role_config.cpp -o /tmp/trc && /tmp/trc /tmp/gbcf
#include "RoleConfig.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)

static std::vector<uint8_t> readFile(const std::string& path)
{
    std::vector<uint8_t> data;
    if (FILE* f = std::fopen(path.c_str(), "rb")) {
        uint8_t buf[4096];
        size_t n;
        while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) data.insert(data.end(), buf, buf + n);
        std::fclose(f);
    }
    // The real partition is 4 KB with erased (0xFF) bytes after the image.
    data.resize(4096, 0xFF);
    return data;
}

int main(int argc, char** argv)
{
    const std::string dir = argc > 1 ? argv[1] : "/tmp/gbcf";
    RoleConfig c;

    auto base = readFile(dir + "/base.bin");
    CHECK(RoleConfig::parse(base.data(), base.size(), c));
    CHECK(c.role == BridgeRole::Base && c.fromPartition);
    CHECK(std::strcmp(c.wifiSsid, "My Wi-Fi") == 0);
    CHECK(std::strcmp(c.wifiPassword, "p=ss word!") == 0); // '=' inside a value
    CHECK(std::strcmp(c.casterHost, "rtk2go.com") == 0);
    CHECK(c.casterPort == 2101);
    CHECK(std::strcmp(c.mountpoint, "MY_BASE_MOUNT") == 0);
    CHECK(std::strcmp(c.sourcePassword, "secret") == 0);
    CHECK(c.gnssBaud == 115200);

    RoleConfig r;
    auto rover = readFile(dir + "/rover.bin");
    CHECK(RoleConfig::parse(rover.data(), rover.size(), r));
    CHECK(r.role == BridgeRole::Rover && r.fromPartition);

    // Corruption anywhere in the payload or CRC is rejected.
    for (size_t i = 0; i < 8 + 40; ++i) {
        auto bad = base;
        bad[i] ^= 0x01;
        RoleConfig x;
        CHECK(!RoleConfig::parse(bad.data(), bad.size(), x));
        CHECK(x.role == BridgeRole::Rover); // untouched on failure
    }
    std::vector<uint8_t> blank(4096, 0xFF);
    CHECK(!RoleConfig::parse(blank.data(), blank.size(), c = RoleConfig()));

    auto tooLong = readFile(dir + "/too_long.bin");
    RoleConfig t;
    CHECK(!RoleConfig::parse(tooLong.data(), tooLong.size(), t));

    std::printf(failures ? "%d FAILURE(S)\n" : "all RoleConfig tests passed\n", failures);
    return failures ? 1 : 0;
}
