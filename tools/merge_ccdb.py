#!/usr/bin/env python3
"""合并 .pio/ccdbs/*.json 为根目录 compile_commands.json (clangd 使用)。

用法: python3 tools/merge_ccdb.py
前置: 先按各环境执行 `pio run -e <env> -t compiledb` 并将产物存为 .pio/ccdbs/<env>.json。
      环境列表与 platformio.ini 中 ESP32 环境保持一致, 切换环境后需先删除旧环境的 json。

补偿 PIO `-t compiledb` 的已知缺陷:
  include/ 下的纯头文件子库 (如 include/SemanticEnums, 无 .cpp) 不会被注入 -I:
  源码以短名 include (如 `#include "SemanticEnums.h"`), 需要子目录级 -I 才能解析,
  但 ccdb 缺失, 导致 clangd 报 'SemanticEnums.h' file not found.
  此处对缺失条目统一补齐。
另一缺陷: 头文件本身无编译条目, clangd 为直接打开的头文件任选环境条目作
解析上下文, 选中不含 WiFi 的环境时, net_boot.h 误报 'WiFi.h' file not found,
故按 HEADER_ENTRY_HOSTS 以宿主源文件条目克隆出头文件专属条目。
"""

import glob
import json
import os
import re

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLCHAIN_ROOT = os.path.expanduser("~/.platformio/packages/toolchain-xtensa-esp32s3")
TOOLCHAIN = os.path.join(TOOLCHAIN_ROOT, "bin")


def toolchain_system_includes() -> list[str]:
    """返回 xtensa g++ 默认搜索的 C/C++ 头文件目录, 供 clangd 解析系统头。"""
    target_inc = os.path.join(TOOLCHAIN_ROOT, "xtensa-esp32s3-elf", "include")
    gcc_inc_roots = sorted(
        glob.glob(os.path.join(TOOLCHAIN_ROOT, "lib", "gcc", "xtensa-esp32s3-elf", "*", "include"))
    )
    includes = [
        os.path.join(target_inc, "c++", "8.4.0"),
        os.path.join(target_inc, "c++", "8.4.0", "xtensa-esp32s3-elf"),
        os.path.join(target_inc, "c++", "8.4.0", "backward"),
    ]
    if gcc_inc_roots:
        includes.append(os.path.join(os.path.dirname(gcc_inc_roots[-1]), "include-fixed"))
    includes.extend(
        [
            os.path.join(TOOLCHAIN_ROOT, "xtensa-esp32s3-elf", "sys-include"),
            target_inc,
        ]
    )
    return [p for p in includes if os.path.isdir(p)]


def project_envs() -> list[str]:
    """从 platformio.ini 读取全部 [env:...] 名称, 排除主机测试环境 native。"""
    with open(os.path.join(REPO, "platformio.ini"), encoding="utf-8") as fh:
        envs = re.findall(r"^\[env:([^\]]+)\]", fh.read(), flags=re.MULTILINE)
    return [env for env in envs if env != "native"]
# include/ 下纯头文件子库: 源码以短名引用, PIO 只注入 -I include 顶层而不带子目录,
# 故 compiledb 漏注入; 路径相对仓库根, 随条目的 directory 解析
HEADER_ONLY_LIBS = ("include/SemanticEnums", "include/RobotConfig", "include/NetBoot")
# 头文件条目宿主: 键为缺条目的头文件, 值为提供解析上下文的源文件
# (其编译条目含该头文件所需全部 include 路径)
HEADER_ENTRY_HOSTS = {
    "include/NetBoot/net_boot.h": "src/fishbot_ctrl/main.cpp",
    "include/RobotConfig/config.h": "src/fishbot_ctrl/main.cpp",
    "include/RobotConfig/config.example.h": "src/fishbot_ctrl/main.cpp",
    "include/SemanticEnums/SemanticEnums.h": "src/fishbot_ctrl/main.cpp",
}


def main() -> None:
    system_includes = toolchain_system_includes()
    ccdbs = [
        os.path.join(REPO, ".pio/ccdbs", f"{env}.json")
        for env in project_envs()
        if os.path.isfile(os.path.join(REPO, ".pio/ccdbs", f"{env}.json"))
    ]
    missing_envs = [env for env in project_envs() if not os.path.isfile(os.path.join(REPO, ".pio/ccdbs", f"{env}.json"))]
    if missing_envs:
        print("missing ccdb for envs:", ", ".join(missing_envs))
    seen: set[str] = set()
    out: list[dict] = []
    for f in ccdbs:
        with open(f, encoding="utf-8") as fh:
            entries = json.load(fh)
        for e in entries:
            cmd = e["command"]
            # 相对编译器名补绝对路径前缀; 不用 sed 全局替换 (名字也存在于绝对路径内)
            if cmd.startswith("xtensa-esp32s3-elf-"):
                e["command"] = f"{TOOLCHAIN}/{cmd}"
            # clangd 不使用 g++ 的隐式工具链头文件搜索路径, 显式补齐 C/C++ 系统头目录
            for inc in system_includes:
                if f"-isystem {inc}" not in e["command"]:
                    e["command"] += f" -isystem {inc}"
            # 兜底: header-only 库缺失的 -I, 避免 clangd 误报
            for inc in HEADER_ONLY_LIBS:
                if f"-I{inc}" not in e["command"] and f"-I {inc}" not in e["command"]:
                    e["command"] += f" -I{inc}"
            # 公共 framework 源文件在各环境重复, 按 file 去重
            if e["file"] not in seen:
                seen.add(e["file"])
                out.append(e)
    for header, host in HEADER_ENTRY_HOSTS.items():
        if header in seen:
            continue
        host_entry = next((e for e in out if e["file"] == host), None)
        if host_entry is None:
            continue
        clone = dict(host_entry)
        clone["file"] = header
        out.append(clone)
        seen.add(header)
    with open(os.path.join(REPO, "compile_commands.json"), "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=2)
    print(f"merged {len(out)} entries from {len(ccdbs)} envs")


if __name__ == "__main__":
    main()
