"""读 UE 资源包头的版本号，用来判断两份 cooked 资源是否同一版本。

UE 的 .uasset / .umap 开头是 FPackageFileSummary，前几个字段就是版本信息：

    uint32  Tag                 固定 0x9E2A83C1
    int32   LegacyFileVersion   旧版格式号（-4 / -6 / -7 / -8 …）
    int32   LegacyUE3Version
    int32   FileVersionUE4      ← UE4 主版本号，不匹配会拒绝加载
    int32   FileVersionLicensee ← 各发行方自定义的增量号，同样会校验

用法：
    python scripts/inspect_package_version.py <文件1> [文件2 ...]
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

TAG = 0x9E2A83C1


def read_summary(path: Path) -> dict | None:
    data = path.read_bytes()[:256]
    if len(data) < 32:
        return None

    tag = struct.unpack_from("<I", data, 0)[0]
    if tag != TAG:
        return {"error": f"不是 UE 包（magic=0x{tag:08X}）"}

    offset = 4
    legacy = struct.unpack_from("<i", data, offset)[0]
    offset += 4

    info: dict = {"legacy_file_version": legacy}

    if legacy != -4:
        info["legacy_ue3_version"] = struct.unpack_from("<i", data, offset)[0]
        offset += 4
        info["file_version_ue4"] = struct.unpack_from("<i", data, offset)[0]
        offset += 4
        info["file_version_licensee"] = struct.unpack_from("<i", data, offset)[0]
        offset += 4

        # LegacyFileVersion <= -8 时后面跟自定义版本列表
        if legacy <= -8:
            count = struct.unpack_from("<i", data, offset)[0]
            info["custom_version_count"] = count
            if 0 <= count < 40 and offset + 4 + count * 20 <= len(data):
                offset += 4
                custom = []
                for _ in range(count):
                    guid = data[offset:offset + 16].hex()[:8]
                    ver = struct.unpack_from("<i", data, offset + 16)[0]
                    custom.append((guid, ver))
                    offset += 20
                info["custom_versions"] = custom
    return info


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2

    for arg in sys.argv[1:]:
        path = Path(arg)
        print(f"\n=== {path.name} ===")
        print(f"    路径: {path}")
        if not path.is_file():
            print("    !! 文件不存在")
            continue
        info = read_summary(path)
        if info is None:
            print("    !! 文件太小")
            continue
        if "error" in info:
            print(f"    {info['error']}")
            continue
        print(f"    LegacyFileVersion   = {info['legacy_file_version']}")
        print(f"    LegacyUE3Version    = {info.get('legacy_ue3_version', 'n/a')}")
        print(f"    FileVersionUE4      = {info.get('file_version_ue4', 'n/a')}  ← UE4 主版本号")
        print(f"    FileVersionLicensee = {info.get('file_version_licensee', 'n/a')}")
        if "custom_version_count" in info:
            print(f"    自定义版本条目      = {info['custom_version_count']}")
            for guid, ver in info.get("custom_versions", [])[:6]:
                print(f"        {guid} = {ver}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
