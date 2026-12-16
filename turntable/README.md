# 物料转盘控制板固件（STM32F103C6T6A 逆向重建）

物料转盘控制板的出厂固件只有二进制。本目录把这块板子的控制逻辑反汇编并重建为可编译、可维护的 C 工程，同时保留主机测试和编译产物，便于对照与复现。

## 故障结论

- **现象**：上电后不管转速档位是多少、方向是顺时针还是逆时针，电机都持续震荡。
- **根因**：电机相线接触不良（缺相）。重新插拔相线后，原厂固件运转恢复正常。
- **结论**：原厂固件本身没有故障，也不是电机控制算法的问题。早期静态报告里"输入浮空""脉冲频率过高"等只是待验证假设，见 [docs/REVERSE_REPORT.md](docs/REVERSE_REPORT.md) 顶部说明。
- **重建固件状态**：本工程编出的固件于 2026-12-16 20:43 通过有线 CMSIS-DAP 烧到测试板，随后独立分块读回，与 `release/turntable_fw.bin` 逐字节一致。**尚未在重建固件下做真实电机动作、PA6/PA7/PB0 波形、TIM3 中断实时性、栈高水位等板级验证**，上机前请自行确认。

## 目录

| 路径 | 内容 |
|---|---|
| `firmware/Core/Src/main.c` | 时钟、GPIO、DMA、ADC、USART、TIM3 初始化（顺序与原厂一致；`MX_DMA_Init` 开 DMA1 时钟）；主循环每 10 ms 扫描一次输入 |
| `firmware/Core/Src/motor.c` | 相位累加步进控制、加减速曲线、6 档参数表、TIM3 40 kHz 更新中断回调 |
| `firmware/Core/Src/input.c` | 档位（PB4..PB9 低有效，PB4 优先）与方向（PA11 低=1）扫描消抖 |
| `firmware/Core/Src/stm32f1xx_it.c` | 中断入口（SysTick、TIM3、DMA1 Ch2/3、USART3）转发给 HAL |
| `firmware/Core/Src/stm32f1xx_hal_msp.c` | HAL MSP 回调（时钟、GPIO 复用、DMA、NVIC） |
| `firmware/Drivers/` | ST STM32F1 HAL / CMSIS，只编译 `CMakeLists.txt` 中列出的启用模块 |
| `firmware/STM32F103C6TX_FLASH.ld` | RAM 10 KB @ 0x20000000，Flash 32 KB @ 0x08000000 |
| `firmware/CMakeLists.txt` | 交叉编译配置（`arm-none-eabi-gcc`，C11） |
| `release/` | 编译产物 `turntable_fw.bin`（裸镜像，烧录地址 0x08000000）、`.hex`、带符号 `.elf`、`.map`，以及 `SHA256SUMS.txt` |
| `tests/` | 主机侧等价性测试：编译真实 `motor.c` / `input.c`，与独立参考模型逐事件比对或做断言 |
| `docs/REVERSE_REPORT.md` | 早期静态逆向报告存档（结论以本 README 为准） |

## 硬件与运行参数（与原厂一致）

- **MCU**：STM32F103C6T6A（Cortex-M3，32 KB Flash / 10 KB RAM）；不使用外部晶振，HSI/2 ×16 → SYSCLK 64 MHz，APB1 32 MHz、APB2 64 MHz，Flash 2 等待周期。
- **TIM3**：PSC=3、ARR=399 → 64 MHz / (3+1) / (399+1) = **40 kHz 更新中断（25 µs 节拍）**，是唯一控制节拍源。
- **引脚**：PA6 = STEP（高脉冲 25 µs，默认低）、PA7 = DIR（仅在段装载时更新）、PB0 = 上电拉高约 2 ms 后拉低（疑似驱动器使能/复位脚，名称未知）。
- **输入**：PB4..PB9 六档（低有效，优先级 PB4 > PB5 > … > PB9）；PA11 方向（低=1，高=0）。原厂配置为浮空输入（无内部上下拉），依赖板上外部电路，未改动。
- **控制流程**：上电初始化 → `motor_gpio_input_init()`（PB0 拉高 2 ms 后拉低，启动 TIM3 中断）→ 主循环延时 2 s → 每 10 ms `input_scan()` 消抖 → `motor_set_gear/direction()`。档位与方向在**下一次段装载**时生效，段运行中途不会换向。
- **段循环**：同档同向依次循环该档各段；档位或方向变化则从第 0 段重新开始。每段结束（步数发完且时长到）后停顿 160000 拍 = **4 s**，再进入下一段。档位 0 或 >6 为停机（PA6 拉低）。

### 参数表

`g_seg_param_tables` 每档 64 字节，6 档共 384 字节；重建 ELF 中与原厂镜像的 384 字节逐字节一致（主机侧离线比对）。

| 档 | 段数 | 每段步数 | 每段拍数 A | 段内最高相位 B | 每段时长 | 平均步频（主机模型） |
|---|---|---|---|---|---|---|
| 1 | 3 | 4267 / 4266 / 4267 | 133333 / 133333 / 133334 | 47758 / 47747 / 47758 | 3.333 s | 1280 Hz |
| 2 | 3 | 4267 / 4266 / 4267 | 120000 ×3 | 53277 / 53264 / 53277 | 3.000 s | 1422 Hz |
| 3 | 3 | 4267 / 4266 / 4267 | 106667 / 106666 / 106667 | 60174 / 60160 / 60174 | 2.667 s | 1600 Hz |
| 4 | 3 | 4267 / 4266 / 4267 | 93333 / 93334 / 93333 | 69043 / 69025 / 69043 | 2.333 s | 1829 Hz |
| 5 | 3 | 4267 / 4266 / 4267 | 80000 ×3 | 80868 / 80848 / 80868 | 2.000 s | 2133 Hz |
| 6 | 6 | 2133 / 2133 / 2134 / 2133 / 2133 / 2134 | 40000 ×6 | 80849 / 80849 / 80888 / 80849 / 80849 / 80888 | 1.000 s | 2133 Hz |

- 每拍相位增量：段前 1/5 由 9000 经三次平滑曲线升到 B；中段恒为 B；段末 1/4 由 B 降回 4500。相位累加器满 1200000 发一步（表中是相位增量，不是步频本身）。
- 档 1..5 的数组后 3 项在原厂常量区为 0，填表时省略；档 6 六段全用。

## 保留的原厂行为（请勿误当 bug “修掉”）

1. **浮空输入**：PB4..9 与 PA11 为 `GPIO_NOPULL` 输入；原厂如此，是否补外部上拉要看实际电路。
2. **全高无档位保持上次档位**：所有档位脚均为高时，`input_scan()` 不改候选值，沿用上一次档位（不会自动停机）。
3. **消抖**：候选值与上次候选相同则计数 +1，否则清零；计数 ≥3 确认并清零。因首次候选与初值 0 比较，实际自一次变化起需连续 **4 次（40 ms）**采样才确认。
4. **ADC1/2、USART1/2/3**：只做了初始化，后续没有采样或收发；属原厂遗留初始化，保留以维持等效。
5. 原版残留变量 `g_input_dir_shadow` 写入后无引用，保留不动。
6. `motor.c` 的 `SegParam` 用 `_Static_assert(sizeof(SegParam) == 0x40)` 固定布局，改表结构会编译失败，这是有意为之。

### 与原厂的三处差异

重建初版有三处初始化/边界笔误，已按原厂二进制修正：`MX_DMA_Init` 补开 DMA1 时钟；USART3 TX DMA 方向改为 `DMA_MEMORY_TO_PERIPH`；减速边界由 `El > A - A/4` 改为原厂实际的 `El >= A - A/4`。DMA/USART 只初始化、未启动传输；减速边界差 1 拍（25 µs）。

## 编译

需要 `arm-none-eabi-gcc`、CMake ≥ 3.20，以及 MinGW Makefiles 或 Ninja；把工具链加入 `PATH` 后在仓库根目录执行：

```powershell
cmake -S turntable/firmware -B turntable/firmware/build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug
cmake --build turntable/firmware/build -- -j4
```

产物在 `turntable/firmware/build/`（`turntable_fw.elf/.hex/.bin/.map`）。本工程用 STM32CubeCLT 1.20.0 自带的 GCC 13.3.1 验证：`.text/.rodata/.data` 合计 10648 B（Flash 32.50%），静态 RAM 2144 B（20.94%，不含运行时栈高水位）。源码编译对 Core 无告警，仅有 newlib `_close/_lseek/_read/_write` 的 nosys 链接告警。

`release/` 里是已构建产物，SHA-256 见 `release/SHA256SUMS.txt`；`turntable_fw.hex` 解码后与 `turntable_fw.bin` 逐字节一致（10648 字节）。

## 主机测试

测试不碰硬件，只编译真实的 `motor.c` 和 `input.c`，用桩函数替代 HAL：

```powershell
cd turntable/tests

# 输入扫描断言
gcc -O2 -std=c11 -Wall -Wextra -I stub_inc -I ../firmware/Core/Inc stub_inc/input_test.c ../firmware/Core/Src/input.c -o input_test.exe
.\input_test.exe

# 电机事件流与独立参考模型逐行比对
gcc -O2 -std=c11 -Wall -Wextra -I stub_inc -I ../firmware/Core/Inc verify_equiv.c ../firmware/Core/Src/motor.c -o verify_equiv.exe
python compare.py 1 0 900000
python compare.py 1 0 500000 50000:3:0 100000:3:1 150000:0:0 200000:2:1 400000:7:0 450000:6:1
```

`compare.py` 参数为 `<档位> <方向> <拍数> [拍:档位:方向 ...]`，每拍 25 µs；输出 `OK` 且退出码为 0 表示事件流逐行一致。`python` 可以是任意 Python 3。交付前实测：`input_test` 22 项断言全过；电机侧 16 组场景（6 档 × 双向满循环，加换档、换向、停机、超范围、脉冲竞争）全部 `OK`。这些是主机侧逻辑证据，**不等于**板级时序或真实电机实测。

## 验证状态与未覆盖项

| 项目 | 状态 |
|---|---|
| 原厂固件反汇编 → C 重建、电机状态机/输入/参数表核对 | 实测（静态对照） |
| 三处差异修正 | 实测（新 ELF 反汇编核对对应指令） |
| 参数表 384 B 与原厂逐字节一致 | 实测（离线） |
| 主机测试：22 断言、16 组事件流 | 实测（主机侧） |
| 重建固件烧录后读回校验 | 实测（2026-12-16 20:43，有线 CMSIS-DAP） |
| 重建固件下真实电机旋转、波形、TIM3 实时性、栈高水位 | **未验证**；仅有静态与主机证据 |
| 参数表与实际转速的光学/计时标定 | 未做；表中数值是按原厂二进制还原的事实值 |
| 与原厂固件整体二进制等价 | **不成立也不声称**：工具链、所带 HAL/启动文件不同；只确认了参数表和关键指令核对 |

## 说明

- 本目录只包含重建源码、分析说明与编译产物，不包含原厂固件镜像及反汇编导出物。
- 硬件故障定位（相线接触不良）来自用户现场处理后的现象，未做示波器测量。
- 板卡上的任何烧录、擦除、复位都是高风险动作，须由用户当次明确授权；本目录中的文件不构成烧录指令。
