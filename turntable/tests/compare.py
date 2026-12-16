"""对比 verify_equiv.exe（真实 C 源码）与 model_ref.py（独立重写参考模型）事件流。
用法：python compare.py <gear> <dir> <ticks> [switches...]
返回 0 表示事件流逐行完全一致。"""
import subprocess
import sys
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def run(cmd):
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode != 0:
        print("FAILED:", cmd, p.returncode, p.stderr[:500])
        sys.exit(2)
    return p.stdout.splitlines()


def norm_exe(lines):
    # exe 的 S 行第一项是开关数，参考模型同格式；排序：事件按时间顺序。exe 已按发生顺序输出。
    # exe 中 DIR/F/R 都是即时事件，模型同序；仅需去掉与模型 S 行的轻微差异（无）。
    return lines


def main():
    args = sys.argv[1:]
    exe = run([os.path.join(HERE, "verify_equiv.exe")] + args)
    ref = run([sys.executable, os.path.join(HERE, "model_ref.py")] + args)
    # 模型输出格式：表头/开关/END 在前，事件在后；exe 的 S/SW 在前、END 在最后。统一重排。
    exe_events = [l for l in exe if l and l.split()[0] in ("DIR", "R", "F")]
    ref_events = [l for l in ref if l and l.split()[0] in ("DIR", "R", "F")]
    exe_end = [l for l in exe if l.startswith("END")][0]
    ref_end = [l for l in ref if l.startswith("END")][0]
    ok = True
    if exe_end != ref_end:
        print("END mismatch:", exe_end, "vs", ref_end)
        ok = False
    if exe_events != ref_events:
        ok = False
        n = min(len(exe_events), len(ref_events))
        first = next((i for i in range(n) if exe_events[i] != ref_events[i]), n)
        print(f"EVENT mismatch at {first}: exe={exe_events[first:first+3]} ref={ref_events[first:first+3]}")
    print(("OK " if ok else "MISMATCH ") + " ".join(args) + " | " + exe_end)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
