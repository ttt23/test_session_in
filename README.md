# Test Dual-POST OV7670 + RC522 + 3× HC-SR04 + Active Buzzer -> `/sessions/in` & Archive Server

Thư mục này chạy hệ thống cổng bãi đỗ xe hoàn chỉnh trên **ESP32-S3 N16R8** gồm **2 Task trên Core 1**:
- **Task 2 (`spotTask`, Core 1, Priority 2)**: Quét tuần tự 3 cảm biến siêu âm **HC-SR04 (`A1`, `A2`, `A3`)** và cập nhật biến toàn cục `count` / `new_count` được bảo vệ bằng Mutex.
- **Task 1 (`gateTask`, Core 1, Priority 1)**: Lắng nghe **Serial** và **RC522**; khi có tín hiệu sẽ log tình hình vị trí (`A1: free, A2: occupied, A3: free`), kiểm tra `count > 0` rồi mới chụp **OV7670** và gửi **Dual-POST** (`:8090/archive` + `:8080/sessions/in`). Khi backend trả `SUCCESS` cho xe vào, `Task 1` trừ `count` (`count--; count = min(new_count, count)`).
- **Active Buzzer 2 chân (`GPIO 46`, non-blocking qua `esp_timer`)**: Phát âm báo tức thời ở từng trạng thái (khởi động xong, nhận tín hiệu thẻ, Backend trả `SUCCESS`, hoặc hết chỗ / lỗi) mà không chặn luồng chụp ảnh hay HTTP POST.

---

## 1. Cấu hình mạch & Arduino IDE

- **Camera OV7670**: nối theo chân mặc định của [driver/OV7670](file:///c:/Users/THINKPAD/Documents/iot_prj/driver/OV7670/README.md) (`GPIO 4..17`, nguồn `3.3V`, `PWDN -> GND`, `RESET -> 3.3V`, điện trở kéo lên `4.7 kΩ` cho `SIOD/SIOC`).
- **Module RFID RC522**: nối theo bảng dưới (khớp [driver/RC522](file:///c:/Users/THINKPAD/Documents/iot_prj/driver/RC522/README.md)):

| Chân trên module RC522 | Nối vào ESP32-S3 N16R8 | Ghi chú quan trọng |
| :--- | :--- | :--- |
| **`3.3V`** | **`3.3V`** | **Chỉ cấp 3.3V** (tuyệt đối không cấp 5V gây hỏng chip MFRC522). Nên gắn tụ lọc `100 nF` + `10–100 µF` sát module. |
| **`GND`** | **`GND`** | Nối chung `GND` toàn mạch. |
| **`SDA`** (`CS`) | **`GPIO 47`** | **Không nối chung với `SIOD (GPIO 4)` của OV7670** — đây là chân Chip Select (`CS`) của SPI. |
| **`SCK`** | **`GPIO 18`** | Tách xa dây `PCLK (15)` / `XCLK (16)` của OV7670 vài cm để tránh nhiễu ảnh. |
| **`MOSI`** | **`GPIO 21`** | SPI MOSI. |
| **`MISO`** | **`GPIO 42`** | SPI MISO. |
| **`RST`** | **`GPIO 48`** | Hoặc đổi `RC522_PIN_RST` thành `3` (hoặc `-1` nếu nối thẳng `RST -> 3.3V`). |
| **`IRQ`** | *Để trống* | Không cần nối. |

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
| **Nhận thẻ / bắt đầu chụp gửi** | `1 bíp ngắn (120 ms)` | Đang còn chỗ trống (`count > 0`), bắt đầu chụp & gửi Dual-POST |
| **Cho xe vào thành công (`SUCCESS`)** | `2 bíp ngắn (100 ms × 2)` | Backend xác nhận `HTTP 200` + `code == "SUCCESS"`, đã trừ `count` |
| **Từ chối / Hết chỗ / Lỗi** | `1 bíp dài (700 ms)` | Hết chỗ (`count <= 0`), lỗi Camera/Wi-Fi/HTTP hoặc Backend từ chối |

- **Arduino IDE**:
  - Copy **cả 3 thư viện** `driver/OV7670`, `driver/RC522` và `driver/HCSR04` vào `Documents/Arduino/libraries/`.
  - **Tools → Board**: `ESP32S3 Dev Module`
  - **Tools → PSRAM**: `OPI PSRAM`
- Kiểm tra nhanh thông số đầu file [esp32_session_in_client.ino](file:///c:/Users/THINKPAD/Documents/iot_prj/test_session_in/esp32_session_in_client/esp32_session_in_client.ino):
  - `WIFI_SSID = "Hong Son 5G"` / `WIFI_PASSWORD = "16082000"`
  - `BACKEND_HOST = "192.168.1.97"`, `BACKEND_PORT = 8080`
  - `ARCHIVE_HOST = "192.168.1.97"`, `ARCHIVE_PORT = 8090`

---

## 2. Logic cập nhật biến toàn cục `count`

- `new_count`: tổng số ô đang đo được trạng thái `Empty` (`free`) từ 3 cảm biến HC-SR04.
- `count`: số vị trí trống khả dụng (tính cả xe vừa được cho qua cổng nhưng chưa chạy vào tới ô đỗ):
  - **Khi Task 1 cho xe vào (`Backend /sessions/in` trả `SUCCESS`)**:
    `if (count > 0) count--; count = min(new_count, count);`
  - **Khi Task 2 quét HC-SR04**:
    - Ô chuyển `free -> occupied` hoặc giữ nguyên: `count = min(new_count, count);`
    - Ô chuyển `occupied -> free` (xe rời bãi) hoặc `unknown -> free` (khởi động): `count = min(new_count, count + 1);`
- Nếu `count <= 0` khi có tín hiệu từ Serial hoặc RC522, **Task 1 chỉ log tình hình vị trí và thông báo hết chỗ**, không chụp ảnh và không gửi request lên server.

---

## 3. Chạy Archive Server (lưu ảnh riêng)

Mở terminal tại thư mục `image_archive_server` và chạy (không cần cài thêm gói Python nào):

```bash
python archive_server.py --port 8090 --dir saved_images
```

Kiểm tra nhanh server đang sống:
- Mở trình duyệt hoặc `curl http://localhost:8090/health`
- Khi ESP32 gửi ảnh, file được lưu vào `image_archive_server/saved_images/` theo dạng `YYYYMMDD_HHMMSS_seq0001_A1B2C3D4.jpg`.

---

## 4. Kích hoạt & Lệnh Serial Monitor (`115200 baud`, `Newline`)

| Lệnh | Tác dụng |
| :--- | :--- |
| `<card_id>` | Đổi `card_id` (vd `CARD001`), kiểm tra `count > 0` rồi chụp gửi |
| `s` | Kiểm tra `count > 0` rồi chụp gửi với `card_id` hiện tại |
| `spots` / `detail` / `d` | Xem trạng thái, `count`/`new_count` và khoảng cách (`cm`) 3 cảm biến |
| `sync count` | Đồng bộ lại `count = new_count` (hữu ích khi test quét thẻ giả không cho xe đỗ thật) |
| `buzzer on` / `buzzer off` | Bật/tắt âm báo Active Buzzer (`GPIO 46`) |
| `buzzer test [1|2|3]` | Test nhịp còi Buzzer (`1`=nhận tín hiệu, `2` hoặc mặc định=`SUCCESS`, `3`=hết chỗ/lỗi) |
| `auto <giay>` | Tự động kiểm tra & gửi định kỳ mỗi `N` giây (`auto 0` để tắt) |
| `archive on` / `archive off` | Bật/tắt bước gửi bản sao sang Archive Server |
| `rfid init` | Khởi tạo lại đầu đọc RC522 |
| `rfid gain <0..7>` | Đổi độ lợi thu sóng RC522 (`0=18dB .. 7=48dB`, mặc định `4=33dB`) |
| `status` | Xem trạng thái Wi-Fi, NTP, Camera, RC522, 3 vị trí đỗ, Heap/PSRAM |
| `init` | Khởi tạo lại camera |

### Log mẫu khi còn chỗ trống (`count > 0`)

```text
[    15400 ms][RFID] Quet the: UID=A1B2C3D4 (4 byte, MIFARE 1K)
[    15401 ms][SPOT] A1: free, A2: occupied, A3: free | count=2 (new_count=2)
[    15402 ms][RUN ] ========== Lan gui #1 | source=RFID | card_id=A1B2C3D4 ==========
[    15510 ms][CAP ] 640x480 JPEG, 24180 byte (capture 65 ms, encode 24 ms)
[    15512 ms][TIME] Thoi diem gui tin: 2026-11-26 17:40:10 (uptime 15512 ms) | seq=#1 | card_id=A1B2C3D4
[    15515 ms][ARCH] POST http://192.168.1.97:8090/archive?seq=1&card_id=A1B2C3D4&sent_at=2026-11-26%2017%3A40%3A10 (24180 byte)
[    15548 ms][ARCH] HTTP 200 sau 33 ms | Da luu file: 20261126_174010_seq0001_A1B2C3D4.jpg
[    15550 ms][HTTP] Bat dau POST http://192.168.1.97:8080/sessions/in?card_id=A1B2C3D4 (24180 byte, Content-Type: image/jpeg) luc 2026-11-26 17:40:10 | RSSI -54 dBm
[    17820 ms][RESP] Backend HTTP 200 sau 2270 ms | Content-Type: application/json | 16 byte
[    17821 ms][RESP] Backend Body: {"code":"SUCCESS"}
[    17822 ms][RESP] code = SUCCESS -> Xe vao bai thanh cong
[    17823 ms][SPOT] Cho xe vao thanh cong (card_id=A1B2C3D4) -> cap nhat count=1 (new_count=2)
```

### Log mẫu khi hết chỗ trống (`count == 0`)

```text
[    28100 ms][RFID] Quet the: UID=11223344 (4 byte, MIFARE 1K)
[    28101 ms][SPOT] A1: occupied, A2: occupied, A3: occupied | count=0 (new_count=0)
[    28102 ms][GATE] HET VI TRI TRONG (count=0) -> Khong gui request (source=RFID, card_id=11223344)
```
