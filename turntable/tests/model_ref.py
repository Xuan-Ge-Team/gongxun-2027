"""独立参考模型：按原机反汇编伪代码逐 tick 重写，不复用 C 源码。
用法：python model_ref.py <gear> <dir> <ticks> [tick:gear:dir ...]
输出与 verify_equiv.exe 同格式事件流（DIR/R/F/END），供逐行 diff。"""
import sys

PHASE_RAMP_START = 9000
PHASE_RAMP_END = 4500
MOD = 1200000
DWELL = 160000

# (segment_count, steps, A, B) —— 直接来自原固件 Flash 参数表原始字节
RAW = {
    1: (3, [4267, 4266, 4267], [133333, 133333, 133334], [47758, 47747, 47758]),
    2: (3, [4267, 4266, 4267], [120000, 120000, 120000], [53277, 53264, 53277]),
    3: (3, [4267, 4266, 4267], [106667, 106666, 106667], [60174, 60160, 60174]),
    4: (3, [4267, 4266, 4267], [93333, 93334, 93333], [69043, 69025, 69043]),
    5: (3, [4267, 4266, 4267], [80000, 80000, 80000], [80868, 80848, 80868]),
    6: (6, [2133, 2133, 2134, 2133, 2133, 2134], [40000]*6, [80849, 80849, 80888, 80849, 80849, 80888]),
}


def curve(x, total):
    if x >= total:
        return 256
    r = (x << 8) // total
    return (r * r * (0x300 - 2 * r)) >> 16


def seg_delay(A, El, B):
    t5 = A // 5
    if El < t5:
        return PHASE_RAMP_START + (((B - PHASE_RAMP_START) * curve(El, t5)) >> 8)
    if El >= A:
        return PHASE_RAMP_END
    # 原厂 0x0800238E..0x0800239A：cmp (A-A/4), El; bhi 返回 B → El >= A-A/4 即减速
    if El >= A - (A // 4):
        return PHASE_RAMP_END + (((B - PHASE_RAMP_END) * curve(A - 1 - El, A // 4)) >> 8)
    return B


class Motor:
    def __init__(self, gear, direction):
        self.req_gear = gear & 0xFF
        self.req_dir = 1 if direction else 0
        self.last_gear = 0
        self.last_dir = 0
        self.seg = 0
        self.pulse = 0
        self.steps_left = 0
        self.A = 0
        self.El = 0
        self.B = 0
        self.acc = 0
        self.dwell = 0
        self.pa6 = 0
        self.pa7 = 0

    def load_next(self, tick, out):
        g = self.req_gear
        d = self.req_dir
        if g == 0 or g > 6:
            self.last_gear = 0
            self.steps_left = 0
            if self.pulse != 0:
                self.pulse = 0
                if self.pa6:
                    self.pa6 = 0
                    out.append(("F", tick))
            return
        cnt, steps, As, Bs = RAW[g]
        if self.last_gear == g and self.last_dir == d:
            self.seg += 1
            if self.seg >= cnt:
                self.seg = 0
        else:
            self.seg = 0
        self.last_gear = g
        self.last_dir = d
        if self.pa7 != d:
            self.pa7 = d
            out.append(("DIR", d, tick))
        self.steps_left = steps[self.seg]
        self.A = As[self.seg]
        self.B = Bs[self.seg]
        self.El = 0
        self.acc = 0

    def tick(self, tick, out):
        if self.pulse != 0:
            self.pulse -= 1
            if self.pulse == 0 and self.pa6:
                self.pa6 = 0
                out.append(("F", tick))
        if self.dwell != 0:
            self.dwell -= 1
            if self.dwell == 0:
                self.load_next(tick, out)
            return
        if self.last_gear == 0:
            self.load_next(tick, out)
            return
        if self.steps_left != 0:
            self.acc += seg_delay(self.A, self.El, self.B)
            if self.acc >= MOD and self.pulse == 0:
                self.acc -= MOD
                self.pa6 = 1
                out.append(("R", tick))
                self.pulse = 1
                self.steps_left -= 1
        self.El += 1
        if self.steps_left == 0 and self.El >= self.A:
            self.acc = 0
            self.dwell = DWELL


def main():
    gear, direction, n = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
    sw = []
    for a in sys.argv[4:]:
        t, g, d = a.split(":")
        sw.append((int(t), int(g), int(d)))
    m = Motor(gear, direction)
    out = []
    lines = []
    for tick in range(n):
        for (at, g, d) in sw:
            if at == tick:
                m.req_gear = g & 0xFF
                m.req_dir = 1 if d else 0
        out = []
        m.tick(tick, out)
        for e in out:
            if e[0] == "DIR":
                lines.append(f"DIR {e[1]} {e[2]}")
            else:
                lines.append(f"{e[0]} {e[1]}")
    sys.stdout.write(f"S {len(sw)} {n}\n")
    for (at, g, d) in sw:
        sys.stdout.write(f"SW {at} {g} {d}\n")
    # 累计脉冲数
    pulses = sum(1 for l in lines if l.startswith("R "))
    sys.stdout.write(f"END {n} {pulses} {m.pa6} {m.pa7}\n")
    sys.stdout.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
