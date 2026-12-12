# STM32 串口固件升级程序（Bootloader / IAP）

基于 **STM32F103C8T6（64 KB Flash / 20 KB RAM）** 与外部 **W25Q64（8 MB SPI Flash）** 实现的串口固件升级程序。支持传输中断后的断点续传、下载与搬运阶段掉电保护，以及新固件启动失败时的看门狗自动回滚。

---

> 根据面试反馈做过一轮整改：补齐了 RAM→外部 Flash、外部 Flash→内部 Flash 每一段的校验，增加了构建时生成的镜像尾部描述块，给环形缓冲区大小、上位机超时、外部 Flash 容量都写明了依据，并评估了“App 较小时不用外部 Flash”的方案。详见 [docs/02-面试反馈整改说明.md](docs/02-面试反馈整改说明.md)。

## 1. 构建与测试

```powershell
powershell -ExecutionPolicy Bypass -File .\build_and_test.ps1
```

```bash
./build_and_test.sh      # Linux / macOS，装有 arm-none-eabi-gcc 时同时检查 Bootloader 体积
```

脚本依次执行：
1. 协议帧编解码与边界测试（粘包、半包、双 `0xAA`、单 bit 翻转）；
2. 断点续传与重复包幂等测试；
3. 下载阶段 25 次 + 搬运阶段 25 次共 50 次随机断电恢复测试；
4. 看门狗触发回滚及回滚中断电恢复测试；
5. 外部 Flash 写入读回校验（偶发错误回退重传 / 永久坏位终止）；
6. 续传前重新校验已落盘前缀；
7. 错板、链接地址错、截断、向量表非法的镜像全部拒收，内部 Flash 零擦除；
8. 搬运时 SPI 读干扰由源端 CRC 发现并原地重试；
9. 供电低于 PVD 阈值时推迟擦写；
10. 上位机超时重发同一帧时不重复执行；
11. Python 上位机 `host_tool/iap_uploader.py` 端到端断点续传联调；
12. 交叉编译：Keil `armclang + armlink`（Windows 脚本），或 `arm-none-eabi-gcc -Os`（Linux 脚本，当前 `8220 B / 16 KB`）。

升级镜像需先用 `host_tool/make_image.py app.bin -o app.img --ver 0x00020000` 追加尾部描述块，再用 `iap_uploader.py --port COM5 --img app.img` 下发。

---

## 2. 存储分区

### 内部 Flash（STM32F103C8T6，64 KB，1 KB/页）
| 分区 | 地址范围 | 大小 | 说明 |
|---|---|---|---|
| Bootloader | `0x0800_0000 ~ 0x0800_3FFF` | 16 KB | 引导与升级程序，驱动层禁止自擦 |
| Active App | `0x0800_4000 ~ 0x0800_FFFF` | 48 KB | 应用程序区，VTOR 偏移 `0x4000` |

### 外部 SPI Flash（W25Q64，4 KB 扇区 / 256 B 页）
| 分区 | 地址范围 | 大小 | 说明 |
|---|---|---|---|
| Meta-A | `0x0000_0000 ~ 0x0000_0FFF` | 4 KB | 元数据扇区 A |
| Meta-B | `0x0000_1000 ~ 0x0000_1FFF` | 4 KB | 元数据扇区 B（与 A 交替写入，配合 `seq`/CRC32/`commit_magic`） |
| Staging | `0x0001_0000 ~ 0x0001_BFFF` | 48 KB | 新固件暂存区 |
| Backup | `0x0002_0000 ~ 0x0002_BFFF` | 48 KB | 旧固件备份区 |

---

## 3. 目录结构

```text
stm32-iap-bootloader/
├── linker/
│   ├── stm32f103_boot.ld          # GCC Bootloader 链接脚本 (0x08000000, 16K)
│   ├── stm32f103_boot.sct         # Keil armlink Bootloader 分散加载脚本
│   └── stm32f103_app.ld           # GCC App 链接脚本 (0x08004000, 48K)
├── shared/
│   ├── flash_layout.h             # 内部与外部 Flash 分区地址定义
│   ├── crc32.h / .c               # IEEE 802.3 CRC32
│   ├── fw_image.h / .c            # 镜像尾部描述块：完整性 + 身份（硬件 ID / 链接地址 / 版本）
│   ├── boot_meta.h / .c           # 双扇区元数据校验与交替读写
│   └── iap_protocol.h / .c        # 串口帧编解码与逐字节解析器
├── bootloader/
│   ├── inc/stm32f103_regs.h       # 外设寄存器定义
│   ├── inc/boot_fsm.h             # 状态机与平台适配接口
│   └── src/
│       ├── startup_stm32f103.c    # 向量表与 Reset_Handler
│       ├── jump.c                 # 清中断/外设、重映射 VTOR 并跳转 App
│       ├── boot_fsm.c             # 升级协议处理、搬运、断电恢复与回滚
│       ├── spi_flash_w25q64.c     # SPI1 + W25Q64 驱动（含 256B 跨页拆包）
│       ├── internal_flash_stm32.c # 内部 Flash 解锁、页擦除与 16-bit 编程
│       ├── iwdg_stm32.c           # 独立看门狗与复位标志锁存清除
│       ├── uart_ringbuf.c         # USART1 驱动与无锁接收环形缓冲（大小推导见文件头）
│       ├── pvd_stm32.c            # 片内 PVD 低压检测，电压不足时推迟擦写
│       └── boot_main.c            # 72MHz 时钟配置与主流程
├── app/
│   └── src/app_main.c             # App 侧自检与健康确认示例
├── host_tool/
│   ├── make_image.py              # 构建后处理：追加 32B 尾部描述块
│   └── iap_uploader.py            # Python 串口升级工具（按器件最坏擦写时间设置超时）
└── sim_test/
    ├── test_powerfail_suite.c     # 50 次随机断电与看门狗回滚仿真测试
    ├── sim_device_bridge.c        # 持久化虚拟 Flash 节点
    └── run_demo.py                # 断点续传端到端联调脚本
```
