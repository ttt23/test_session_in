# Test Dual-POST OV7670 + 2× RC522 (Vào/Ra) + 3× HC-SR04 + Active Buzzer -> `/sessions/in`, `/sessions/out` & Archive Server

Thư mục này chạy hệ thống cổng bãi đỗ xe 2 chiều (Vào & Ra) trên **ESP32-S3 N16R8** gồm **3 Task (Core 1 ngoại vi + Core 0 đồng bộ mạng)**:
- **Task 2 (`spotTask`, Core 1, Priority 2)**: Quét tuần tự 3 cảm biến siêu âm **HC-SR04 (`A1`, `A2`, `A3`)**, cập nhật `new_count` và bật bit tương ứng trong `g_spotDirtyMask` (qua `g_stateMutex`) mỗi khi có ô đổi trạng thái (không thay đổi biến `count`).
- **Task 3 (`spotSyncTask`, Core 0, Priority 1)**: Đọc `g_spotDirtyMask` và đẩy trạng thái ô bất đồng bộ lên Backend (`POST /spots/{id}/in` khi có xe, `POST /spots/{id}/out` khi trống), tự gộp trạng thái mới nhất và tự retry mỗi `2 giây` khi mất mạng/Backend chưa sẵn sàng.
- **Task 1 (`gateTask`, Core 1, Priority 1)**: Lắng nghe **Serial** và **2 đầu đọc RC522 (`IN` ở `SDA=47`, `OUT` ở `SDA=3`)**:
  - **Cổng VÀO (`SDA = GPIO 47`)**: Log tình hình vị trí (`A1: free, A2: occupied, A3: free`), kiểm tra `count > 0` rồi mới chụp **OV7670** và gửi **Dual-POST** (`:8090/archive` + `:5000/sessions/in`). Khi Backend trả `SUCCESS`, `Task 1` trừ `count` (`if (count > 0) count--;`).
  - **Cổng RA (`SDA = GPIO 3`)**: Chụp **OV7670** và gửi **Dual-POST** (`:8090/archive` + `:5000/sessions/out`) **không chặn khi `count == 0`** (xe vẫn ra được khi bãi đầy). Khi Backend trả `SUCCESS`, `Task 1` tăng `count` (`if (count < NUM_SPOTS) count++;`).
- **Active Buzzer 2 chân (`GPIO 46`, non-blocking qua `esp_timer`)**: Phát âm báo phân biệt rõ từng trạng thái (khởi động xong, nhận tín hiệu thẻ, xe vào `SUCCESS` = 2 bíp ngắn, xe ra `SUCCESS` = 3 bíp ngắn, hoặc hết chỗ / lỗi = 1 bíp dài).
- **Servo thanh chắn (`GPIO 40`, nguồn ngoài `5V`, non-blocking qua `esp_timer`)**: Khi Backend trả `SUCCESS` cho xe vào **hoặc** xe ra, thanh chắn mở `90°`, giữ mở `5 giây` rồi tự động đóng về `0°` (sau đó ngắt xung PWM để servo không rung/nóng). Quẹt tiếp khi đang mở sẽ gia hạn thêm thời gian giữ.

---

## 1. Cấu hình mạch & Arduino IDE

- **Camera OV7670**: nối theo chân mặc định của [driver/OV7670](file:///c:/Users/THINKPAD/Documents/iot_prj/driver/OV7670/README.md) (`GPIO 4..17`, nguồn `3.3V`, `PWDN -> GND`, `RESET -> 3.3V`, điện trở kéo lên `4.7 kΩ` cho `SIOD/SIOC`).
- **2 Module RFID RC522 dùng chung bus SPI**: nối theo bảng dưới (khớp [driver/RC522](file:///c:/Users/THINKPAD/Documents/iot_prj/driver/RC522/README.md)):

| Chân trên module RC522 | Module 1 (`IN` - Cổng Vào) | Module 2 (`OUT` - Cổng Ra) | Ghi chú quan trọng |
| :--- | :--- | :--- | :--- |
| **`3.3V`** | **`3.3V`** | **`3.3V`** | **Chỉ cấp 3.3V** (tuyệt đối không cấp 5V). Nên gắn tụ lọc `100 nF` + `10–100 µF` sát mỗi module. |
| **`GND`** | **`GND`** | **`GND`** | Nối chung `GND` toàn mạch. |
| **`SDA`** (`CS`) | **`GPIO 47`** | **`GPIO 3`** | **Tách riêng từng module** (`GPIO 47` → `/sessions/in`, `GPIO 3` → `/sessions/out`). |
| **`SCK`** | **`GPIO 18`** | **`GPIO 18`** | Nối chung; tách xa dây `PCLK (15)` / `XCLK (16)` của OV7670 vài cm để tránh nhiễu ảnh. |
| **`MOSI`** | **`GPIO 21`** | **`GPIO 21`** | Nối chung SPI MOSI. |
| **`MISO`** | **`GPIO 42`** | **`GPIO 42`** | Nối chung SPI MISO. |
| **`RST`** | **`GPIO 48`** | **`GPIO 48`** | Nối chung `GPIO 48` (code tự phát 1 xung reset lúc boot và cấu hình `rstPin = -1` để tránh xung đột). |
| **`IRQ`** | *Để trống* | *Để trống* | Không cần nối. |

- **3 cảm biến siêu âm HC-SR04 (sơ đồ 4 chân tiết kiệm dùng chung `TRIG`, khớp [driver/HCSR04](file:///c:/Users/THINKPAD/Documents/iot_prj/driver/HCSR04/README.md))**:

| Vị trí | `VCC` | `GND` | `TRIG` *(nối chung)* | `ECHO` *(qua cầu phân áp `1 kΩ + 2 kΩ`)* |
| :--- | :--- | :--- | :--- | :--- |
| **A1** | `5V` | `GND` chung | **`GPIO 1`** | **`GPIO 2`** |
| **A2** | `5V` | `GND` chung | **`GPIO 1`** | **`GPIO 38`** |
| **A3** | `5V` | `GND` chung | **`GPIO 1`** | **`GPIO 39`** |

> ⚠️ **Lưu ý phần cứng HC-SR04:**
> - Bản HC-SR04 `5V` đẩy tín hiệu `5V` trên chân `ECHO` → bắt buộc qua cầu phân áp **`1 kΩ` (từ `ECHO` vào GPIO) + `2 kΩ` (từ GPIO xuống `GND`)** cho từng chân `GPIO 2, 38, 39`.
> - Gắn 3 cảm biến có vách ngăn hoặc chiếu thẳng từ trên xuống từng ô để tránh nhiễu sóng chéo khi dùng chung `TRIG`. (Nếu muốn tách `TRIG` riêng thì chỉnh mảng `SPOT_MAPS` đầu file `.ino`.)

- **Active Buzzer 2 chân (`GPIO 46`, Active High)**:
  - **Cách 1 (Khuyên dùng - qua Transistor NPN S8050/2N2222/BC547)**: `GPIO 46` → trở `1 kΩ` → chân `B`; chân `E` → `GND`; chân `C` → cực âm `(-)` Buzzer; cực dương `(+)` (chân dài) → `5V` hoặc `3.3V`.
  - **Cách 2 (Đấu trực tiếp khi không có Transistor)**: `GPIO 46` → trở hạn dòng `100 Ω` → cực dương `(+)` (chân dài) Buzzer; cực âm `(-)` (chân ngắn) → `GND`.

| Sự kiện | Nhịp còi Buzzer | Ý nghĩa |
| :--- | :--- | :--- |
| **Khởi động xong** | `1 bíp rất ngắn (80 ms)` | ESP32-S3 đã sẵn sàng nhận thẻ / lệnh Serial |
| **Nhận thẻ / bắt đầu chụp gửi** | `1 bíp ngắn (120 ms)` | Đang chụp & gửi Dual-POST lên Archive Server + Backend |
| **Cho xe VÀO thành công (`SUCCESS`)** | `2 bíp ngắn (100 ms × 2)` | Backend `/sessions/in` xác nhận `HTTP 200` + `code == "SUCCESS"`, đã trừ `count` |
| **Cho xe RA thành công (`SUCCESS`)** | `3 bíp ngắn (100 ms × 3)` | Backend `/sessions/out` xác nhận `HTTP 200` + `code == "SUCCESS"`, đã cập nhật `count` |
| **Từ chối / Hết chỗ / Lỗi** | `1 bíp dài (700 ms)` | Hết chỗ (cổng vào `count <= 0`), lỗi Camera/Wi-Fi/HTTP hoặc Backend từ chối |

- **Servo thanh chắn (SG90 / MG90S / MG996R) dùng nguồn ngoài `5V`**:

| Dây Servo | Nối vào | Ghi chú |
| :--- | :--- | :--- |
| **Đỏ** (`VCC`) | **`+5V` nguồn ngoài** | Nguồn `5V ≥ 1A` (MG996R nên dùng `5V 2A`). **Không** lấy từ chân `3.3V`/`5V` của ESP32. |
| **Nâu/Đen** (`GND`) | **`GND` nguồn ngoài + `GND` ESP32-S3** | **Bắt buộc nối chung GND**, nếu không servo sẽ giật loạn. |
| **Cam/Vàng** (`Signal`) | **`GPIO 40`** (qua trở `220–330 Ω` nếu có) | PWM `50 Hz` mức `3.3V`, servo `5V` vẫn nhận tốt. |

> ⚠️ Nên mắc tụ hóa `470–1000 µF (≥10V)` giữa `+5V` và `GND` sát servo để chống sụt áp khi thanh chắn khởi động. Servo dùng **`LEDC_TIMER_1` / `LEDC_CHANNEL_2`** (cấu hình trực tiếp qua IDF) để không đụng **`LEDC_TIMER_0` / `LEDC_CHANNEL_0`** đang cấp `XCLK` cho OV7670 — không thay bằng `ledcAttach()`/`ESP32Servo` vì chúng có thể chiếm nhầm `TIMER_0` làm mất ảnh camera.

Thông số chỉnh nhanh ở đầu file `.ino`: `SERVO_CLOSED_ANGLE = 0`, `SERVO_OPEN_ANGLE = 90`, `SERVO_OPEN_HOLD_MS_DEFAULT = 5000`, `SERVO_MIN/MAX_PULSE_US = 500/2400`, và `SERVO_OPEN_ON_SUCCESS_ONLY = true` (đổi `false` nếu muốn mở ngay khi quẹt thẻ mà không chờ Backend).

- **Arduino IDE**:
  - Copy **cả 3 thư viện** `driver/OV7670`, `driver/RC522` và `driver/HCSR04` vào `Documents/Arduino/libraries/`.
  - **Tools → Board**: `ESP32S3 Dev Module`
  - **Tools → PSRAM**: `OPI PSRAM`
- Kiểm tra nhanh thông số đầu file [esp32_session_in_client.ino](file:///c:/Users/THINKPAD/Documents/iot_prj/test_session_in/esp32_session_in_client/esp32_session_in_client.ino):
  - `WIFI_SSID = "Hong Son 5G"` / `WIFI_PASSWORD = "16082000"`
  - `BACKEND_HOST = "192.168.1.97"`, `BACKEND_PORT = 5000` (`BACKEND_PATH_IN = "/sessions/in"`, `BACKEND_PATH_OUT = "/sessions/out"`)
  - `ARCHIVE_HOST = "192.168.1.97"`, `ARCHIVE_PORT = 8090`

---

## 2. Logic cập nhật biến toàn cục `count`

- `new_count`: tổng số ô đang đo được trạng thái `Empty` (`free`) từ 3 cảm biến HC-SR04 (dùng để tham khảo/hiển thị và lệnh `sync count`).
- `count`: số vị trí trống khả dụng do **2 ngõ vào/ra** quản lý độc lập:
  - **Khi khởi động**: mặc định `count = NUM_SPOTS` (`3`), không phụ thuộc cảm biến siêu âm.
  - **Khi Task 1 cho xe VÀO (`Backend /sessions/in` trả `SUCCESS`)**:
    `if (count > 0) count--;`
  - **Khi Task 1 cho xe RA (`Backend /sessions/out` trả `SUCCESS`)**:
    `if (count < NUM_SPOTS) count++;`
  - **Khi Task 2 quét HC-SR04**:
    - Chỉ cập nhật `g_spotStates`, `new_count` và bật bit `g_spotDirtyMask` để `spotSyncTask` đồng bộ lên Backend (`POST /spots/{id}/in` hoặc `/out`); **không thay đổi `count`**.
- Nếu `count <= 0` khi quẹt ở **cổng VÀO (`SDA = 47`)** hoặc gửi lệnh vào từ Serial, **Task 1 chỉ log tình hình vị trí và thông báo hết chỗ**, không chụp ảnh và không gửi request lên server. Riêng **cổng RA (`SDA = 3`)** luôn hoạt động bình thường kể cả khi `count == 0`.

---

## 3. Chạy Archive Server (lưu ảnh riêng)

Mở terminal tại thư mục `image_archive_server` và chạy (không cần cài thêm gói Python nào):

```bash
python archive_server.py --port 8090 --dir saved_images
```

Kiểm tra nhanh server đang sống:
- Mở trình duyệt hoặc `curl http://localhost:8090/health`
- Khi ESP32 gửi ảnh, file được lưu vào `image_archive_server/saved_images/` theo dạng `YYYYMMDD_HHMMSS_seq0001_IN_A1B2C3D4.jpg` hoặc `YYYYMMDD_HHMMSS_seq0002_OUT_A1B2C3D4.jpg` (vẫn tương thích các request cũ không có `dir`).

---

## 4. Kích hoạt & Lệnh Serial Monitor (`115200 baud`, `Newline`)

| Lệnh | Tác dụng |
| :--- | :--- |
| `in [card_id]` | Giả lập quẹt cổng VÀO (`/sessions/in`), có thể kèm `card_id` mới |
| `out [card_id]` | Giả lập quẹt cổng RA (`/sessions/out`), có thể kèm `card_id` mới |
| `<card_id>` / `s` | Giữ tương thích: kiểm tra `count > 0` rồi chụp gửi cổng VÀO (`/sessions/in`) |
| `spots` / `detail` / `d` | Xem trạng thái, `count`/`new_count` và khoảng cách (`cm`) 3 cảm biến |
| `sync count` | Đồng bộ lại `count = new_count` (hữu ích khi test quét thẻ giả không cho xe đỗ thật) |
| `sync spots` | Đẩy lại toàn bộ trạng thái các ô `A1..A3` lên Backend (`POST /spots/{id}/in\|out`) |
| `spotsync on` / `spotsync off` | Bật/tắt tự động đồng bộ trạng thái vị trí đỗ lên Backend |
| `buzzer on` / `buzzer off` | Bật/tắt âm báo Active Buzzer (`GPIO 46`) |
| `buzzer test [1..4]` | Test nhịp còi Buzzer (`1`=nhận thẻ, `2`=VAO `SUCCESS` 2 bíp, `3`=RA `SUCCESS` 3 bíp, `4`=hết chỗ/lỗi) |
| `auto <giay>` | Tự động kiểm tra & gửi cổng VÀO mỗi `N` giây (`auto 0` để tắt) |
| `archive on` / `archive off` | Bật/tắt bước gửi bản sao sang Archive Server |
| `rfid init` | Khởi tạo lại cả 2 đầu đọc RC522 (`SDA 47` & `SDA 3`) |
| `rfid gain <0..7>` | Đổi độ lợi thu sóng cả 2 đầu đọc RC522 (`0=18dB .. 7=48dB`, mặc định `4=33dB`) |
| `rfid mux on` / `rfid mux off` | Bật/tắt luân phiên ăng-ten tránh nhiễu RF khi đặt 2 module gần nhau (< 15 cm) |
| `servo open` | Mở thanh chắn (`GPIO 40`), tự động đóng sau thời gian giữ |
| `servo close` | Đóng thanh chắn ngay lập tức |
| `servo time <giay>` | Đổi thời gian giữ thanh chắn mở (`1..60` giây, mặc định `5`) |
| `status` | Xem trạng thái Wi-Fi, NTP, Camera, 2× RC522, 3 vị trí đỗ, Buzzer, Servo, Heap/PSRAM |
| `init` | Khởi tạo lại camera |

### Log mẫu khi quẹt cổng VÀO (`SDA = 47`) còn chỗ trống (`count > 0`)

```text
[    15400 ms][RFID] Quet the cong IN (SDA=47): UID=A1B2C3D4 (4 byte, MIFARE 1K)
[    15401 ms][SPOT] A1: free, A2: occupied, A3: free | count=2 (new_count=2)
[    15402 ms][RUN ] ========== Lan gui #1 | dir=IN | source=RFID_IN(SDA=47) | card_id=A1B2C3D4 ==========
[    15510 ms][CAP ] 640x480 JPEG, 24180 byte (capture 65 ms, encode 24 ms)
[    15512 ms][TIME] Thoi diem gui tin: 2026-11-26 17:40:10 (uptime 15512 ms) | seq=#1 | dir=IN | card_id=A1B2C3D4
[    15515 ms][ARCH] POST http://192.168.1.97:8090/archive?seq=1&dir=IN&card_id=A1B2C3D4&sent_at=2026-11-26%2017%3A40%3A10 (24180 byte)
[    15548 ms][ARCH] HTTP 200 sau 33 ms | Da luu file: 20261126_174010_seq0001_IN_A1B2C3D4.jpg
[    15550 ms][HTTP] Bat dau POST http://192.168.1.97:5000/sessions/in?card_id=A1B2C3D4 (24180 byte, Content-Type: image/jpeg) luc 2026-11-26 17:40:10 | RSSI -54 dBm
[    17820 ms][RESP] Backend HTTP 200 sau 2270 ms | Content-Type: application/json | 16 byte
[    17821 ms][RESP] Backend Body: {"code":"SUCCESS"}
[    17822 ms][RESP] code = SUCCESS -> Xe vao bai thanh cong
[    17823 ms][SPOT] Cho xe VAO thanh cong (card_id=A1B2C3D4) -> cap nhat count=1 (new_count=2)
[    17824 ms][SERV] MO thanh chan (xe VAO SUCCESS) -> 90 do, tu dong dong sau 5000 ms | lan mo #1
```

### Log mẫu khi hết chỗ trống (`count == 0`)

```text
[    28100 ms][RFID] Quet the cong IN (SDA=47): UID=11223344 (4 byte, MIFARE 1K)
[    28101 ms][SPOT] A1: occupied, A2: occupied, A3: occupied | count=0 (new_count=0)
[    28102 ms][GATE] HET VI TRI TRONG (count=0) -> Khong gui request (source=RFID_IN(SDA=47), card_id=11223344)
```
