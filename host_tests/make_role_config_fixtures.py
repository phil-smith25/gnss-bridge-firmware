"""Writes bridgecfg images via tools/flash_bridge.py for host_tests/test_role_config.cpp."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import flash_bridge as fb  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/gbcf"
os.makedirs(out, exist_ok=True)
base = {"wifi_ssid": "My Wi-Fi", "wifi_password": "p=ss word!", "caster_host": "rtk2go.com",
        "caster_port": "2101", "mountpoint": "/MY_BASE_MOUNT", "source_password": "secret",
        "gnss_baud": "115200"}
assert fb.validate_base_settings(base) is None and base["mountpoint"] == "MY_BASE_MOUNT"
assert fb.validate_base_settings(dict(base, wifi_ssid="x" * 33)) is not None
assert fb.validate_base_settings(dict(base, gnss_baud="fast")) is not None
assert fb.config_partition_offset() == "0x310000"
with open(os.path.join(out, "base.bin"), "wb") as f:
    f.write(fb.build_config_image("base", base))
with open(os.path.join(out, "rover.bin"), "wb") as f:
    f.write(fb.build_config_image("rover"))
with open(os.path.join(out, "too_long.bin"), "wb") as f:  # bypasses validation on purpose
    f.write(fb.build_config_image("base", dict(base, wifi_ssid="x" * 40)))
print("fixtures written to", out)
