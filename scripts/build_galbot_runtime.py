#!/usr/bin/env python3
"""用 CPython 3.8 在开发机离线构建无源码的银河遥控发布包。"""

import argparse
import gzip
import hashlib
import io
import os
from pathlib import Path
import py_compile
import re
import sys
import tarfile
import tempfile

PROJECT_ROOT = Path(__file__).resolve().parents[1]
MODULES = (
    "run",
    "continuous_control",
    "rolling_control",
    "galbot_base_runtime",
    "galbot_standalone_input",
    "galbot_joy_device_guard",
    "galbot_base_bridge",
    "galbot_teleop_protocol",
    "galbot_torso_control",
    "galbot_joint_trajectory",
    "galbot_arm_control",
    "galbot_arm_kinematics",
    "galbot_head_control",
)
UNIT_FILES = {
    "systemd/galbot-joy.service": "galbot-joy-runtime.service",
    "systemd/galbot-joy.default": "galbot-joy-runtime.default",
}


def compile_members(source_root):
    """仅编译明确允许的模块，保留可直接导入的平铺命名。"""
    members = {}
    with tempfile.TemporaryDirectory(prefix="galbot-pyc-") as folder:
        for module in MODULES:
            source = source_root / "src" / (module + ".py")
            target = Path(folder) / (module + ".pyc")
            py_compile.compile(
                str(source), cfile=str(target), dfile="<galbot-joy:" + module + ">",
                doraise=True, optimize=0,
                invalidation_mode=py_compile.PycInvalidationMode.UNCHECKED_HASH,
            )
            members["lib/" + target.name] = target.read_bytes()
    return members


def release_members(source_root, version):
    """组装固定归档成员，为每个负载文件生成 SHA256。"""
    members = compile_members(source_root)
    for name, template in UNIT_FILES.items():
        source = PROJECT_ROOT / "systemd" / template
        members[name] = source.read_bytes().replace(b"\r\n", b"\n")
    members["VERSION"] = (version + "\n").encode("ascii")
    checksums = [
        f"{hashlib.sha256(members[name]).hexdigest()}  {name}"
        for name in sorted(members)
    ]
    members["SHA256SUMS"] = ("\n".join(checksums) + "\n").encode("ascii")
    return members


def write_release(output, members):
    """固定各层归档元数据，完整生成后在同一文件系统替换输出文件。"""
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".galbot-runtime-", dir=str(output.parent)) as folder:
        candidate = Path(folder) / "runtime.tar.gz"
        with candidate.open("wb") as raw:
            with gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as compressed:
                with tarfile.open(fileobj=compressed, mode="w", format=tarfile.USTAR_FORMAT) as tar:
                    for name, contents in sorted(members.items()):
                        entry = tarfile.TarInfo(name)
                        entry.size = len(contents)
                        entry.mode = 0o644
                        tar.addfile(entry, io.BytesIO(contents))
        os.replace(str(candidate), str(output))


def main():
    """校验构建解释器与版本标记，编译并输出可以核对的包摘要。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=PROJECT_ROOT,
                        help="包含 src/ 的产品根目录，默认当前脚本所在仓库")
    parser.add_argument("--version", required=True, help="版本标记，例如完整 Git 提交哈希")
    parser.add_argument("--output", "-o", type=Path, required=True, help="输出 .tar.gz 路径")
    args = parser.parse_args()
    if sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 8):
        parser.error("运行时字节码必须使用 CPython 3.8 构建")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._+-]{0,63}", args.version):
        parser.error("版本标记必须为 1 至 64 个 ASCII 字母、数字或约定符号")
    if not args.output.name.endswith(".tar.gz"):
        parser.error("输出文件名必须以 .tar.gz 结尾")

    try:
        members = release_members(args.source_root, args.version)
        write_release(args.output, members)
        digest = hashlib.sha256(args.output.read_bytes()).hexdigest()
    except (OSError, py_compile.PyCompileError) as error:
        parser.exit(1, f"打包失败。 {error}\n")
    print(f"{digest}  {args.output}")


if __name__ == "__main__":
    main()
