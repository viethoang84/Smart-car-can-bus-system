# Smart Car CAN Bus System

**Mạng CAN 4 Node cho xe điều khiển từ xa tích hợp phanh khẩn cấp AEB**
Trọng tâm: tự viết Driver CAN mức thanh ghi (`PTM_CAN_Driver`) cho khối FlexCAN trên NXP S32K144.

> Đồ án Thực tập Kỹ thuật – Trường Điện – Điện tử, ĐH Bách khoa Hà Nội × FSOFT Automotive (12/2026).
> Repo gốc của nhóm: https://github.com/trieuminhpham/Smart-car-can-bus-system

| Hạng mục  | Thông số                                                                                                                                                                   |
| --------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Bus       | Classic CAN 2.0A, 11-bit ID, **500 kbps**, 4 × SN65HVD230 (3,3 V), 2 điện trở 120 Ω                                                                                                   |
| Giao thức | **ICD v2.1** – 17 bản tin + 2 bản tin đi theo quãng đường (`0x150`/`0x151`), Little-Endian, kiểm tra DLC / miền giá trị / timeout                                                                                            |
| Node      | ESP32-S3 (Gateway) · **S32K144 (Main ECU)** · ESP32-S3 (ADAS) · STM32F103 (BCM)                                                                                            |
| An toàn   | Phiên STOP/ARM token, Lease 1 s, AEB trước + hông, Crash latch, Heartbeat, WDOG                                                                                            |
| Tài liệu  | [ICD v2.1](docs/can_network_architecture_v2_1.html) · [Thanh ghi FlexCAN](docs/FlexCAN_S32K144_Register_Reference_Fixed.md) · [Báo cáo](docs/Báo_cáo_TTKT.pdf) · [Slide](docs/SmartCar_CAN_Slide_HUST.pdf) · [BOM](docs/BOM.md) · [Video demo](https://drive.google.com/file/d/1gBdvlyLWbD9SucMmQRmbf1MyPFv1qx-W/view) |

---

## Phần tôi phụ trách – Hoàng Quốc Việt (TV2 · Node 2 · NXP S32K144)

**EN:** In this 5-person, 4-ECU CAN-bus car project I owned the motor and wheel-encoder layer of the Main ECU (NXP S32K144): dual DC-motor drive through an L298N (10 kHz PWM, direction interlock), an interrupt-driven LM393 encoder driver, speed and odometry estimation, closed-loop "drive an exact distance" and in-place turns over two new CAN frames (`0x150`/`0x151`), and encoder-based cruise control with IMU slope compensation.

- **Điều khiển động cơ** – [`ecu_board.c`](firmware/Node2_MainECU_S32K144/Sources/HAL/ecu_board.c): 2 motor DC qua L298N, PWM 10 kHz (FTM0), chiều quay qua GPIO, chặn đảo chiều trực tiếp, kiểm tra cấu hình chân trước khi cấp điện.
- **Driver encoder LM393** – [`vehicle_encoder.c`](firmware/Node2_MainECU_S32K144/Sources/HAL/vehicle_encoder.c), [`encoder_profile.h`](firmware/Common/encoder_profile.h): ngắt sườn PORT, lọc nhiễu số 0,24 ms và kiểm tra mức chân, đếm cả 2 sườn (≈ 0,51 cm/xung), phát hiện mất xung khi đang cấp PWM.
- **Tốc độ và quãng đường** – [`wheel_input.c`](firmware/Node2_MainECU_S32K144/Sources/HAL/wheel_input.c): đọc mỗi 20 ms, lọc trượt 200 ms cho PID, phát `0x200`.
- **Đi theo quãng đường và quay tại chỗ** – [`distance.c`](firmware/Node2_MainECU_S32K144/Sources/App/distance.c), [đặc tả](docs/distance_move.md): thiết kế 2 bản tin CAN mới `0x150`/`0x151`; tăng tốc mềm, giảm tốc 6 cm cuối, bù trớn, giữ thẳng theo chênh lệch 2 bánh, timeout và mã lỗi.
- **Cruise control** – [`motion.c`](firmware/Node2_MainECU_S32K144/Sources/App/motion.c), [`ecu.c`](firmware/Node2_MainECU_S32K144/Sources/App/ecu.c): PID tốc độ theo encoder kèm feed-forward, bù dốc theo IMU của Node 4, giữ thẳng bằng encoder.
- **Tích hợp hệ thống**: web Gateway (tab đi theo quãng đường, lộ trình 10×10 theo encoder, cruise); Node 3 tự khởi tạo lại cảm biến ToF khi lỗi kéo dài.
- **Kiểm thử trên máy tính** – [`firmware/tests`](firmware/tests): mô phỏng ECU 19 kịch bản, ghép code Gateway với code ECU qua bus CAN giả 7 kịch bản, Node 3 tự phục hồi 4 kịch bản.

## 0. Hình ảnh thực tế sản phẩm
<img width="1124" height="1312" alt="image" src="https://github.com/user-attachments/assets/01a59c51-f7c1-4cd8-97b1-c46032081ae5" /><img width="984" height="876" alt="image" src="https://github.com/user-attachments/assets/d1b8eed7-44ed-4c22-9ba0-3a153626183d" /><img width="978" height="742" alt="image" src="https://github.com/user-attachments/assets/2c9d1a2c-0a77-4319-859d-0c35676864cb" />

## 1. Kiến trúc hệ thống

```
   Laptop / Điện thoại (Web HMI, bàn phím, tay cầm Xbox)
                    │  Wi-Fi 2.4 GHz (STA → hotspot, dự phòng AP "SmartCar-GW")
                    ▼
            ┌───────────────┐
            │ Node 1        │ ESP32-S3 – Gateway: HTTP API, Lease, STOP/ARM
            └──────┬────────┘
 120 Ω ════════════╪══════════════╪══════════════╪════════════ 120 Ω   CAN_H / CAN_L, 500 kbps
                   │              │              │
            ┌──────┴──────┐ ┌─────┴───────┐ ┌────┴──────────┐
            │ Node 2      │ │ Node 3      │ │ Node 4        │
            │ S32K144     │ │ ESP32-S3    │ │ STM32F103     │
            │ Main ECU    │ │ ADAS        │ │ Cluster / BCM │
            │ L298N, PWM, │ │ VL53L5CX +  │ │ MPU-6050/6500 │
            │ Safety, PID │ │ 2× VL53L0X  │ │ LCD 1602      │
            └─────────────┘ └─────────────┘ └───────────────┘
```

| Node            | Phần cứng                        | Vai trò                                                                | Phát (TX)                                            |
| --------------- | -------------------------------- | ---------------------------------------------------------------------- | ---------------------------------------------------- |
| 1 – Gateway     | ESP32-S3 + SN65HVD230            | Web HMI, quản lý quyền điều khiển, chuyển lệnh sang CAN                | `0x030`, `0x100`, `0x120`, `0x130`, `0x150`, `0x700` |
| 2 – Main ECU    | **S32K144EVB** + SN65HVD230 + L298N | **Độc quyền điều khiển động cơ**, máy trạng thái an toàn, PID/lộ trình | `0x141`, `0x151`, `0x200`, `0x210`, `0x701`                 |
| 3 – ADAS        | ESP32-S3 + 3 cảm biến ToF        | Đo khoảng cách trước/trái/phải, quyết định AEB phía trước              | `0x050`, `0x250`, `0x702`                            |
| 4 – Cluster/BCM | STM32F103 + IMU + LCD            | Pitch/Yaw, phát hiện va chạm, hiển thị trạng thái thật của ECU         | `0x020`, `0x300`, `0x310`, `0x703`                   |

Nguyên tắc: **mỗi CAN ID chỉ có đúng một Node phát**; chỉ Node 2 được quyết định PWM thực tế. ID nhỏ ưu tiên cao (`0x020` Crash, `0x030` STOP thắng trọng tài trước mọi bản tin khác).

## 2. Ma trận bản tin CAN (tóm tắt ICD v2.1)

| ID                | Tên               | TX → RX     |  DLC  | Chu kỳ                  | Payload                                      |
| ----------------- | ----------------- | ----------- | :---: | ----------------------- | -------------------------------------------- |
| `0x020`           | CRASH_EVENT       | N4 → N1,2,3 |   2   | Event + 50 ms khi latch | B0 `0xAA`; B1 i8 gia tốc ×10                 |
| `0x030`           | RUN_CONTROL       | N1 → N2,4   |   2   | Event                   | B0 0=STOP/1=ARM; B1 token                    |
| `0x050`           | AEB_TRIGGER       | N3 → N1,2,4 |   2   | Event + chu kỳ          | B0 0/1; B1 khoảng cách trước (cm, 255 = lỗi) |
| `0x100`           | MANUAL_CONTROL    | N1 → N2,4   |   3   | 50 ms                   | B0 PWM %; B1 i8 lái; B2 0 dừng/1 tiến/2 lùi  |
| `0x120`           | AUTO_MODE_CMD     | N1 → N2,4   |   2   | Event                   | B0 mode 0/1/2; B1 route ID                   |
| `0x130`           | CRUISE_SET        | N1 → N2,4   |   2   | Event                   | B0 cm/s; B1 enable                           |
| `0x140` / `0x141` | ROUTE_DATA / ACK  | N1 ↔ N2     | 8 / 4 | Theo chunk              | Lộ trình 5 bước/chunk, có ACK                |
| `0x150`           | DISTANCE_CMD      | N1 → N2     |   8   | Event, lặp ≤ 5 × 50 ms  | seq; mm u16; hướng 1–4; PWM max/min; bù trớn |
| `0x151`           | DISTANCE_STATUS   | N2 → N1     |   7   | 50 ms khi chạy          | seq; trạng thái; mã; đã đi i16; đích u16 (mm)|
| `0x200`           | ODOMETRY_SPEED    | N2 → N1,4   |   4   | 50 ms                   | i16 LE cm/s; u16 LE cm                       |
| `0x210`           | ECU_STATUS        | N2 → N1,4   |   5   | Event + 100 ms          | mode, state, stop reason, cờ, token          |
| `0x250`           | DISTANCE_OBSTACLE | N3 → N1,2,4 |   3   | Chu kỳ + event          | trước, trái, phải (cm)                       |
| `0x300` / `0x310` | INCLINE / YAW     | N4 → N1,2   |   2   | 50 ms                   | i16 LE ×10 độ, `0x8000` = lỗi                |
| `0x700`–`0x703`   | HEARTBEAT N1..N4  | mỗi Node    |   1   | 200 ms                  | `0x00` OK, khác 0 = lỗi                      |

Định nghĩa dùng chung: [`firmware/Common/can_messages.h`](firmware/Common/can_messages.h), kiểm tra hợp lệ: [`firmware/Common/wire21.h`](firmware/Common/wire21.h).

## 3. Cấu trúc thư mục

```
Smart-car-can-bus-system/

├── docs/
|   ├── BOM.md, Báo_cáo_TTKT.pdf, SmartCar_CAN_Slide_HUST.pdf
│   ├── distance_move.md                         # Đặc tả 0x150/0x151 – đi theo quãng đường
│   ├── can_network_architecture_v2_1.html      # ICD v2.1 (mở bằng trình duyệt, chạy offline)
│   └── FlexCAN_S32K144_Register_Reference_Fixed.md
└── firmware/
    ├── Common/                                  # Hợp đồng dữ liệu dùng chung
    ├── Node1_Gateway_ESP32/Node1_Gateway_3N/    # Arduino sketch – Gateway + Web HMI
    ├── Node2_MainECU_S32K144/
    │   ├── Sources/PTM_CAN_Driver/              # ★ Driver FlexCAN tự viết (ptmcan_driver.c/.h)
    │   ├── Sources/Services/                    # can_port (32 MB, hàng đợi 64), route
    │   ├── Sources/HAL/                         # L298N/FTM0/WDOG, timebase, encoder
    │   ├── Sources/App/                         # main (tick 5 ms), ecu (safety), motion (PID)
    │   └── SDK/                                 # S32 SDK (clock, pins, FTM, WDOG, OSIF)
    ├── Node3_ADAS_ESP32/Node3_ADAS_Single/      # Arduino sketch – ToF + AEB (FreeRTOS)
    ├── Node4_Cluster_STM32/                     # Project STM32CubeIDE + Makefile + unit test
    └── tests/                                   # Mô phỏng trên máy tính: ECU, Gateway+ECU, Node 3
```

## 4. Phần cứng cần chuẩn bị

Danh sách đầy đủ và giá: xem **[BOM.md](docs/BOM.md)** (tổng ≈ 7,7 triệu VNĐ).

### 4.1. Sơ đồ chân

**Node 1 – ESP32-S3 Gateway**

| Chân      | Nối tới                                         |
| --------- | ----------------------------------------------- |
| GPIO9     | SN65HVD230 CTX                                  |
| GPIO8     | SN65HVD230 CRX (nối thẳng, 3,3 V)              |
| 3V3 / GND | VCC / GND SN65HVD230                            |

**Node 2 – S32K144EVB Main ECU**

| Chân          | Chức năng                         | Nối tới                                            |
| ------------- | --------------------------------- | -------------------------------------------------- |
| PTB0 / PTB1   | CAN0_RX / CAN0_TX (ALT5)          | SN65HVD230 CRX / CTX                               |
| PTD0 / PTD1   | GPIO (ALT1)                       | L298N IN1 / IN2 (bánh trái)                        |
| PTD2 / PTD3   | GPIO (ALT1)                       | L298N IN3 / IN4 (bánh phải)                        |
| PTD15 / PTD16 | FTM0_CH0 / CH1 (ALT2), PWM 10 kHz | L298N ENA / ENB (**tháo jumper ENA/ENB**)          |
| Encoder A/B   | GPIO ngắt (ALT1), tùy chọn        | Khai báo trong `firmware/Common/encoder_profile.h` |

**Node 3 – ESP32-S3 ADAS**

| Chân            | Nối tới                                                     |
| --------------- | ----------------------------------------------------------- |
| GPIO10 / GPIO11 | SN65HVD230 CTX / CRX (nối thẳng)                            |
| GPIO8 / GPIO9   | I2C SDA / SCL chung cho 3 cảm biến (400 kHz, pull-up 3,3 V) |
| GPIO1 / GPIO2   | XSHUT VL53L0X trái (→ 0x30) / phải (→ 0x31)                 |
| GPIO4           | LPn VL53L5CX phía trước (0x29)                              |

**Node 4 – STM32F103C8T6 Cluster/BCM**

| Chân           | Nối tới                                                      |
| -------------- | ------------------------------------------------------------ |
| PB8 / PB9      | CAN RX / TX (remap) → SN65HVD230 CRX / CTX                   |
| PB10 / PB11    | I2C2 SCL / SDA → LCD (PCF8574) + IMU, 100 kHz                |
| PB1            | INT của IMU (nếu không nối, firmware tự chuyển sang polling) |
| PA1..PA4, PC13 | Xi-nhan trái/phải, đèn phanh, còi (tùy chọn), LED trạng thái |

### 4.2. Bus CAN và nguồn – kiểm tra trước khi cấp điện

1. Nối **CAN_H với CAN_H, CAN_L với CAN_L**, dùng dây xoắn đôi, bus thẳng (không hình sao).
2. Chỉ giữ **120 Ω ở Node 1 và Node 4**. Tắt nguồn, đo CAN_H–CAN_L ≈ **60 Ω**.
3. SN65HVD230 cấp **3,3 V** (lấy 3V3 từ board MCU), nối thẳng CTX/CRX với MCU, không cần chuyển mức. Không cấp 5 V vào chip.
4. **GND chung** cho tất cả các Node.
5. Nguồn motor (pin 2S qua L298N) tách riêng nguồn logic 5 V, có **công tắc cắt motor** độc lập. Kê bánh xe khi debug.

## 5. Biên dịch và nạp firmware

### 5.1. Node 2 – S32K144 (S32 Design Studio)

Yêu cầu: **S32 Design Studio for ARM** + **S32K1 SDK** (RTM 3.0.x hoặc 4.0.x), board S32K144EVB-Q100 (nạp qua OpenSDA).

1. Tạo project mới *S32DS Application Project* cho **S32K144**, chọn SDK, ngôn ngữ C.
2. Chép thư mục `firmware/Node2_MainECU_S32K144/Sources/` và `firmware/Common/` vào project (thêm `Common` vào include path, sao cho `#include "../Common/wire21.h"` từ `Services/` phân giải được).
3. Mở **Pins tool** và cấu hình đúng như bảng 4.1: PTB0/PTB1 ALT5, PTD0..PTD3 GPIO output, PTD15/PTD16 ALT2 (FTM0). Bật clock PORTB, PORTD.
4. Mở **Clocks tool**: SOSC 8 MHz, bật **SOSCDIV2 = 8 MHz** (nguồn clock CAN), SYS_CLK 80 MHz. Bật clock cho FTM0.
5. Thêm các component SDK: `pins`, `clock`, `ftm_pwm`, `wdog`, `osif`, `interrupt_manager`. **Không thêm component FlexCAN của SDK** – CAN do `PTM_CAN_Driver` đảm nhiệm.
6. *Update Code* để sinh `sdk_project_config.h`, `pin_mux.h`, `clock_config.h`, rồi Build và Debug qua OpenSDA.

Khởi tạo driver (đã có sẵn trong `Services/can_port.c`):

```c
ptmcan_user_config_t cfg = {
    .max_num_mb = 32U, .clk_src = PTMCAN_CLK_SRC_OSC,
    .bitrate = PTMCAN_BITRATE_500KBPS_8MHz,   /* 16 Tq, SP 81,25 %, RJW 3 Tq */
    .enable_loopback = false, .enable_abort = true, .enable_rx_interrupt = true
};
PTMCAN_Init(0, &cfg);  PTMCAN_RegisterRxCallback(0, on_rx);
PTMCAN_Stop(0);  /* ConfigRxMB / ConfigTxMB cho 17 hộp thư */  PTMCAN_Start(0);
```

Tự kiểm tra driver không cần bus: đặt `.enable_loopback = true` (hoặc gọi `PTMCAN_SetLoopbackMode(0, true)`), phát trên MB truyền và quan sát MB nhận, `ESR1`, `ECR` trong cửa sổ Debug.

### 5.2. Node 1 và Node 3 – ESP32-S3 (Arduino IDE)

1. Cài **Arduino IDE 2.x** và board package **esp32 by Espressif** (≥ 2.0.x). Chọn board *ESP32S3 Dev Module* (USB CDC On Boot: Enabled nếu dùng Super Mini).
2. Node 3 cần thêm thư viện: **Adafruit VL53L0X** và **SparkFun VL53L5CX** (Library Manager).
3. Node 1: sửa SSID/mật khẩu trong `Node1_Gateway_3N.ino` (`WIFI_SSID`, `WIFI_PASS`) trước khi nạp – **không commit mật khẩu thật**.
4. Mở sketch tương ứng, *Upload*, mở Serial Monitor 115200 baud:
   - Node 1 in địa chỉ `http://<IP>` (STA) hoặc `SmartCar-GW` / `smartcar123` (AP dự phòng, `http://192.168.4.1`).
   - Node 3 in trạng thái 3 cảm biến (`OK/FAIL`) và `CAN 500 kbit/s ... STARTED`.

### 5.3. Node 4 – STM32F103 (STM32CubeIDE hoặc Makefile)

- **CubeIDE:** *File → Import → Existing Projects into Workspace* → chọn `firmware/Node4_Cluster_STM32` (**không** tick *Copy projects into workspace*). Build *Debug*, nạp bằng ST-Link.
- **Dòng lệnh:** dùng toolchain GNU Arm có trong CubeIDE, chạy `make -j8` trong thư mục Node 4 → `build/Node4_Cluster.elf/.hex/.bin`.
- **Unit test trên PC** (201 test, gồm các test vector ICD v2.1):

  ```powershell
  python -m pip install --user ziglang
  cd firmware/Node4_Cluster_STM32/tests
  make CC="python -m ziglang cc"     # Kết quả mong đợi: "Ket qua: 201 dat, 0 loi"
  ```

- Chạy thử một mình không cần bus: đặt `CFG_CAN_LOOPBACK 1` trong `App_Cluster/node4_config.h`.
- Chi tiết thêm: [Node 4 README](firmware/Node4_Cluster_STM32/README.md).

## 6. Vận hành

1. Bật nguồn logic cho cả 4 Node (công tắc motor **tắt**). Giữ xe đứng yên ~1 s để Node 4 hiệu chỉnh gyro.
2. Kiểm tra LCD Node 4: dòng heartbeat hiện số các Node đang online; Node 2 ở trạng thái `IDLE`, `DISARMED`.
3. Mở Web HMI của Node 1 → **Nhận quyền** → chờ ECU xác nhận STOP → **ARM** (hoặc phím `R` / nút A trên tay cầm).
4. Bật công tắc motor, lái bằng W/A/S/D, joystick ảo hoặc tay cầm. **Esc / nút STOP** dừng toàn hệ thống.
5. Khi có vật cản < 15 cm (trước, hoặc hai bên theo hướng rẽ), Node 2 cắt PWM, chuyển `AEB` và **hủy ARM**. Xe không tự chạy lại: dọn vật cản (> 30 cm, 3 mẫu liên tiếp) rồi ARM lại.

Bảng mã lý do dừng (`0x210` B2): 1 Crash · 2 lỗi phần cứng/CAN · 3 STOP/chưa ARM · 4 mất heartbeat · 5 lỗi ToF · 6 AEB · 7 timeout lệnh Manual · 8 lỗi cảm biến chuyển động · 9 lệnh bằng 0 · 10 khóa đảo chiều · 11 lệnh không hợp lệ.

## 7. Trạng thái hiện tại và giới hạn

-  `PTM_CAN_Driver` trên S32K144: init 10 bước, 32 MB, lọc RXIMR, ngắt + callback, Abort, chống RX_BUSY, phát hiện Overrun, Bus-Off, Loopback.
- Chế độ **Manual** ba Node (Gateway – Main ECU – ADAS) với AEB trước/hai bên, STOP/ARM, Lease; Node 4 tham gia giám sát khi có mặt.
- Node 4: 201/201 unit test, đã chạy với MPU-6500 + LCD 1602.
- **Đi theo quãng đường** bằng encoder (`0x150`/`0x151`): đã chạy trên xe thật. **Lộ trình 10×10** (web chia thành chuỗi lệnh `0x150`: đi thẳng n ô, quay tại chỗ 90°) và **Cruise** (PID encoder + bù dốc IMU): đạt trên mô phỏng, còn hiệu chỉnh hệ số encoder, khoảng cách hai bánh và PID trên xe (`firmware/Common/encoder_profile.h`).
- Auto Map theo giao thức lộ trình `0x140`/`0x141` (mode 2) có sẵn trong ECU nhưng web chưa dùng.
- ENA = ENB = 0 là **thả trôi (coast)**, không phải phanh hãm. Không có cảm biến phía sau – chỉ chạy lùi trong khu vực có giám sát.
- Đây là mô hình học tập, **không phải** hệ thống an toàn ô tô được chứng nhận.

## 8. Xử lý sự cố CAN nhanh

| Hiện tượng                              | Kiểm tra                                                                                                   |
| --------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| Không Node nào nhận được tin, `ACKERR`  | Trở bus ≈ 60 Ω? SN65HVD230 có 3,3 V? GND chung? CAN_H/CAN_L có bị đảo?                                          |
| `STFERR` / `BIT0ERR`, TEC tăng liên tục | Sai bit timing hoặc sai clock: S32K144 phải dùng SOSCDIV2 = 8 MHz; STM32 Prescaler 4, BS1 14, BS2 3, SJW 3 |
| `PTMCAN_Init` trả `STATUS_TIMEOUT`      | Chưa bật SOSC/SOSCDIV2 trong Clocks tool, hoặc chưa cấp clock PORTB                                        |
| MB nhận một khung rồi đứng              | Phải đọc `CAN0->TIMER` sau khi đọc MB (driver đã làm trong `PTMCAN_Receive`)                               |
| SN65HVD230 nóng / không phản hồi        | Cấp nhầm 5 V vào chân 3V3 – chip chỉ được cấp 3,3 V                                                        |
| Xe reset khi motor khởi động            | Tách nguồn motor khỏi nguồn logic, kiểm tra dòng pin                                                       |

Checklist đầy đủ: mục 19 trong [FlexCAN_S32K144_Register_Reference_Fixed.md](docs/FlexCAN_S32K144_Register_Reference_Fixed.md).

## 9. Nhóm thực hiện

| Thành viên | Họ tên             | Phụ trách                                                      |
| ---------- | ------------------ | -------------------------------------------------------------- |
| TV1        | Phạm Triệu Minh    | Kiến trúc CAN, ICD v2.1, `firmware/Common`, **PTM_CAN_Driver** |
| TV2        | Hoàng Quốc Việt    | Node 2 – động cơ, encoder, đi theo quãng đường, cruise (S32K144) |
| TV3        | Nghiêm Đức An      | Node 3 – ADAS, AEB                                             |
| TV4        | Nguyễn Lê Việt Anh | Node 4 – Cluster/BCM, IMU, LCD                                 |
| TV5        | Bùi Trọng Nam Anh  | Node 1 – Gateway, Web HMI, phần cứng & nguồn                   |

Sinh viên: Nghiêm Đức An, Bùi Trọng Nam Anh, Nguyễn Lê Việt Anh, Phạm Triệu Minh, Hoàng Quốc Việt.

