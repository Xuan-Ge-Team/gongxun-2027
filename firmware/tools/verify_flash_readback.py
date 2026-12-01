#!/usr/bin/env python3
"""无线DAP独立读回：halt、不reset/烧写/resume，16KB分块后逐字节核对bin。"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

CHUNK_SIZE = 16384
FLASH_BASE = 0x08000000
COMPLETE = "GC1_READBACK_COMPLETE"


def tcl_path(path):
    value = Path(path).resolve().as_posix()
    for char in ('\\', '$', '[', ']', '"'):
        value = value.replace(char, '\\' + char)
    return '"' + value + '"'


def make_script(folder, size):
    lines = ["gdb_port disabled", "tcl_port disabled", "telnet_port disabled",
             "adapter speed 1000", "init", "halt", "sleep 100"]
    for index, offset in enumerate(range(0, size, CHUNK_SIZE)):
        count = min(CHUNK_SIZE, size - offset)
        dest = tcl_path(folder / f"chunk_{index:03d}.bin")
        lines.extend([
            "set ok 0",
            "for {set attempt 1} {$attempt <= 6} {incr attempt} {",
            f"    file delete -force {dest}",
            f"    set rc [catch {{dump_image {dest} {FLASH_BASE + offset:#x} {count}}} reason]",
            f"    if {{$rc == 0 && [file exists {dest}] && [file size {dest}] == {count}}} {{",
            "        set ok 1", "        break", "    }",
            f'    puts "GC1_READ_RETRY chunk={index} attempt=$attempt reason=$reason"',
            "    catch {halt}", "    sleep 100", "}",
            f'if {{!$ok}} {{error "GC1_READ_FAILED chunk={index}"}}',
        ])
    lines.extend([f'puts "{COMPLETE}"', "shutdown"])
    return "\n".join(lines) + "\n"


def check_dump(folder, expected, returncode, output):
    """不以OpenOCD成功文字代替完整、连续、等长的实读字节。"""
    if returncode != 0 or COMPLETE not in output.splitlines():
        raise ValueError("OpenOCD未完整结束分块读回；不得恢复运行")
    chunks = []
    for index, offset in enumerate(range(0, len(expected), CHUNK_SIZE)):
        data = (folder / f"chunk_{index:03d}.bin").read_bytes()
        count = min(CHUNK_SIZE, len(expected) - offset)
        if len(data) != count:
            raise ValueError(f"chunk {index}长度{len(data)}，应为{count}")
        chunks.append(data)
    actual = b"".join(chunks)
    (folder / "readback.bin").write_bytes(actual)
    if actual != expected:
        offset = next(i for i, (a, b) in enumerate(zip(actual, expected)) if a != b)
        differences = sum(a != b for a, b in zip(actual, expected))
        raise ValueError(f"镜像不符：{differences}字节，首处{FLASH_BASE + offset:#010x}，"
                         f"读回{actual[offset]:02x}/bin{expected[offset]:02x}；不得恢复运行")
    return hashlib.sha256(actual).hexdigest()


def verify(image, config, output_dir, openocd="openocd", timeout=240):
    image, config = Path(image).resolve(), Path(config).resolve()
    expected = image.read_bytes()
    if not expected or len(expected) > 512 * 1024:
        raise ValueError("GC_1 bin长度必须在1..524288B内")
    if not config.is_file():
        raise ValueError(f"不存在配置：{config}")
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    # 每次独立目录，不可能沿用上次或前一次失败留下的读回文件。
    folder = Path(tempfile.mkdtemp(prefix="readback_", dir=output_dir))
    script = folder / "readback.tcl"
    script.write_text(make_script(folder, len(expected)), encoding="utf-8")
    receipt = {"image": str(image), "size": len(expected),
               "expected_sha256": hashlib.sha256(expected).hexdigest(),
               "config": str(config), "verified": False,
               "reset_requested": False, "resume_requested": False}
    try:
        result = subprocess.run([openocd, "-f", str(config), "-f", str(script)],
                                cwd=config.parent, capture_output=True, text=True,
                                encoding="utf-8", errors="replace", timeout=timeout)
        output = result.stdout + "\n" + result.stderr
        (folder / "openocd.log").write_text(output, encoding="utf-8")
        receipt["readback_sha256"] = check_dump(folder, expected, result.returncode, output)
        receipt["verified"] = True
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        receipt["error"] = str(exc)
        if isinstance(exc, subprocess.TimeoutExpired):
            partial = "".join(part.decode("utf-8", errors="replace")
                              if isinstance(part, bytes) else part or ""
                              for part in (exc.stdout, exc.stderr))
            (folder / "openocd.log").write_text(partial, encoding="utf-8")
    (folder / "receipt.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2)
                                        + "\n", encoding="utf-8")
    return folder, receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path, required=True, help="已固定身份的GC_1.bin")
    parser.add_argument("--config", type=Path, required=True, help="当前OpenOCD配置")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--openocd", default="openocd")
    args = parser.parse_args()
    try:
        folder, receipt = verify(args.image, args.config, args.output_dir, args.openocd)
    except (OSError, ValueError) as exc:
        print(f"READBACK FAIL: {exc}")
        return 2
    print(f"证据目录：{folder}")
    if not receipt["verified"]:
        print(f"READBACK FAIL: {receipt['error']}")
        return 2
    print(f"READBACK PASS {receipt['size']}B sha256={receipt['readback_sha256']}")
    print("仅确认镜像字节一致；CPU 保持 halt，未 reset/resume，需另行复位运行。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
