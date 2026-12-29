# EMG Testing — Hướng dẫn & Giải thích chi tiết

Tài liệu tổng hợp toàn bộ cơ chế hoạt động, phần cứng, mô hình phân loại, kết quả thử nghiệm và kịch bản thuyết trình cho module **EMG Testing** trong [Launch/UI/emg/](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg).

> **Nguyên tắc an toàn:** Cả hai chế độ test EMG đều **chỉ đọc (read-only)**. Chúng không import controller bay, không kết nối MSP/UART của FC, và **không gửi bất kỳ lệnh điều khiển nào** tới drone hoặc SITL.

---

## 1. Cấu trúc module & luồng đọc tín hiệu

| File | Vai trò |
| --- | --- |
| [cyton.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/cyton.py) | Đọc trực tiếp dongle USB OpenBCI Cyton (`pyserial`, `115200 baud`, `250 Hz`), giải mã gói 33 byte 8 kênh 24-bit ADS1299 sang `µV` (`gain 24×`). Không cần mở OpenBCI GUI hay cài `brainflow`. |
| [monitor.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/monitor.py) | **Chế độ 1 — `EMG TEST`:** tính envelope RMS `0..1` theo thời gian thực, vẽ đồ thị từng kênh, `CAPTURE` 3 tư thế (nearest-centroid) và tùy chọn ghi CSV. |
| [features.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/features.py) | Parser gói UDP `emg` và bộ phân loại prototype `GestureModel` (nearest-centroid có ngưỡng từ chối). |
| [raw_test.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/raw_test.py) | **Chế độ 2 — `EMG RAW (SVM)`:** trích 5 đặc trưng miền thời gian trên 4 kênh thô `CH1–CH4`, huấn luyện sẵn SVM trong RAM từ file `.txt` và hỗ trợ `CALIBRATE` đè lại tại chỗ. |
| [analyze_recordings.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/analyze_recordings.py) | Hàm `load()` dữ liệu Cyton `250 Hz` và `features()` trích đặc trưng (`RMS, MAV, WL, ZC, SSC`). |

**Hai nguồn dữ liệu đầu vào (`Source`):**
- **`Cyton Direct` (mặc định mới):** tự dò `/dev/ttyUSB*`, bắt tay `s` → `v` → `b` trực tiếp với board Cyton (cần gạt công tắc nguồn board sang **`PC`**).
- **`OpenBCI GUI (UDP)` (chế độ cũ):** nhận gói JSON qua loopback (`127.0.0.1:12345` loại `emg` cho Chế độ 1; `127.0.0.1:12346` loại `timeSeriesRaw` cho Chế độ 2).

---

## 2. Phần cứng & bố trí 4 cảm biến EMG

- **Cảm biến:** 4 module sEMG điện cực khô **DFRobot Gravity / OYMotion `SEN0240`** nối vào board **OpenBCI Cyton (`250 Hz`, 4 kênh `CH1–CH4`)**.
- **Vị trí gắn (vùng cẳng tay — đi từ phía khuỷu tay sang phía cổ tay):**
  1. **Brachioradialis (`BR`)** — cơ cánh tay quay (nhô gần khuỷu tay).
  2. **Extensor Digitorum (`ED`)** — cơ duỗi chung các ngón (giữa mặt sau cẳng tay).
  3. **Extensor Carpi Ulnaris (`ECU`) / đoạn xa `ED`** — nhóm cơ duỗi cổ tay/ngón gần cổ tay.
  4. **Extensor Carpi Radialis (`ECR`)** — cơ duỗi cổ tay quay *(hoặc nếu cảm biến vòng xuống mặt trong cẳng tay thì thuộc nhóm cơ gập: **Flexor Carpi Radialis/Ulnaris — `FCR/FCU`**)*.

> **Lưu ý về mặt sinh cơ học:** Ảnh chụp bị cắt mất bàn tay/khuỷu tay nên tên từng cơ ở trên là ước lượng vị trí. Vì **sEMG bề mặt (điện cực khô)** luôn có **crosstalk** giữa các cơ nằm sát nhau, cách diễn đạt chính xác nhất là: *“4 kênh sEMG thu từ các nhóm cơ nông vùng cẳng tay điều khiển gập/duỗi cổ tay và ngón tay”*.
>
> **Cách tự kiểm tra nhanh (10 giây):** Mở `EMG TEST`, nhìn đồ thị `CH1–CH4`:
> - **Xòe ngón / duỗi cổ tay** → kênh vọt cao là **nhóm cơ duỗi (`ED / ECR / ECU`)**.
> - **Nắm chặt / gập cổ tay** → kênh vọt cao là **nhóm cơ gập (`FCR / FCU / FDS`)**.

**Lưu ý khi gắn để giảm nhiễu:** cố định chắc dây đai, tránh để dây cảm biến quấn chồng lên nhau, kiểm tra dây `BIAS` và giữ nguyên tư thế tay / gain trong suốt buổi đo.

---

## 3. So sánh 2 chế độ test EMG

| Tiêu chí | Chế độ 1: `EMG TEST` (`monitor.py`) | Chế độ 2: `EMG RAW (SVM)` (`raw_test.py`) |
| --- | --- | --- |
| **Lệnh mở** | `./Launch/UI/run_emg.sh` | `./Launch/UI/run_emg_raw.sh` |
| **Nút trên Flight Desk (mô phỏng)** | `EMG TEST` | `EMG RAW (SVM)` |
| **Số kênh** | `1 / 2 / 3 / 4 / 8` (mặc định `4`) | Cố định `CH1–CH4` (`250 Hz`) |
| **Đặc trưng** | Chỉ **RMS envelope** nén `log1p` cố định (`0..1`) + EMA | **5 đặc trưng/kênh × 4 kênh = 20 đặc trưng** |
| **Thuật toán** | **Nearest-centroid** (có ngưỡng từ chối `NEUTRAL`) | **`StandardScaler + SVC` (SVM kernel RBF)** |
| **Dữ liệu sẵn** | Không có — phải bấm `CAPTURE` mỗi phiên | Tự fit từ `OpenBCI-RAW-2026-11-06_13-26-30.txt` (`723` windows) |
| **Nhãn đầu ra** | `NEUTRAL`, `CLOSED FIST`, `EXTENDED FINGERS` | `RELAXED`, `EXTENDED`, `CLOSED` |
| **Ghi file** | Có nút `RECORD CSV` (lưu vào `Launch/UI/.logs/`) | Không (chỉ hiển thị & in log terminal) |
| **Lưu calibration** | Chỉ trong RAM | Chỉ trong RAM |

---

## 4. Chi tiết Chế độ 1 — `EMG TEST` (Envelope + Nearest-Centroid)

1. Nhận mẫu raw từ `Cyton Direct` (hoặc envelope `0..1` qua UDP).
2. Với `Cyton Direct`, `EmgEnvelopeProcessor` trong [cyton.py](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/emg/cyton.py) thực hiện:
   - Lọc bandpass causal **`20–110 Hz`** (Butterworth bậc 4).
   - Chặn nhiễu điện lưới dải rộng **`45–55 Hz`** và **`95–105 Hz`**.
   - Tính **RMS trượt `200 ms`** (`50` mẫu ở `250 Hz`), làm mượt **EMA** (`0.75 / 0.25`).
   - Nén thang **`log1p(rms) / log1p(500)`** cố định (`0..1`) — đảm bảo cùng một lực co cơ luôn ra cùng một mức giá trị, không bị trôi thang giữa các lần `CAPTURE`.
3. Người dùng bấm thu đủ 3 tư thế (`2 s` chuẩn bị + `3 s` giữ, tự bỏ `0.3 s` đầu chuyển tư thế).
4. So khoảng cách chuẩn hóa từ vector envelope trung bình `200 ms` tới tâm 3 cụm; nếu quá xa (`> 3`), mơ hồ (`hiệu < 0.6`), chưa ổn định `250 ms`, hoặc mất dữ liệu `> 500 ms` → trả về **`NEUTRAL`**.

---

## 5. Chi tiết Chế độ 2 — `EMG RAW (SVM)`

### 5.1. Pipeline xử lý tín hiệu

```mermaid
flowchart LR
  A["Cyton CH1-CH4 (250 Hz, uV)"] --> B["Bandpass 20-110 Hz + Bandstop 45-55 / 95-105 Hz"]
  B --> C["Cua so 256 ms (64 mau)"]
  C --> D["5 dac trung x 4 kenh = 20 chieu"]
  D --> E["StandardScaler + SVM (RBF)"]
  E --> F["Cong on dinh 250 ms"]
  F --> G["RELAXED / EXTENDED / CLOSED"]
```

### 5.2. 5 đặc trưng miền thời gian (trích trên mỗi cửa sổ `256 ms` / 64 mẫu)

| Đặc trưng | Ý nghĩa |
| --- | --- |
| **`log1p(RMS)`** | Độ mạnh / năng lượng của tín hiệu co cơ |
| **`log1p(MAV)`** | Biên độ trung bình tuyệt đối |
| **`log1p(WL)`** | Độ dài đường sóng (Waveform Length — mức biến thiên tín hiệu) |
| **`ZC` (Zero Crossings)** | Số lần sóng cắt qua mức `0` (vượt ngưỡng `5 µV`) |
| **`SSC` (Slope Sign Changes)** | Số lần đạo hàm đổi dấu (vượt ngưỡng `5 µV`) |

`4 kênh × 5 đặc trưng = 20 số` → mỗi `256 ms`, mô hình nhận 1 điểm dữ liệu trong không gian 20 chiều.

### 5.3. SVM là gì?
**`SVM` (Support Vector Machine — Máy vectơ hỗ trợ)** là thuật toán học máy phân loại:
- Nó tìm **các mặt ranh giới tối ưu** tách biệt 3 nhóm điểm (`RELAXED`, `EXTENDED`, `CLOSED`) sao cho **lề an toàn (margin)** tới các điểm gần nhất của mỗi nhóm là lớn nhất.
- Code dùng **`StandardScaler` + `SVC(C=1, gamma='scale', class_weight='balanced')`** (mặc định kernel **RBF**, cho phép vẽ ranh giới cong).
- Nhẹ, huấn luyện lại chỉ mất **dưới 1 giây**, phù hợp với lượng dữ liệu vừa/nhỏ (`723` cửa sổ).

### 5.4. Vì sao tự động train từ file `.txt`, và nút `CALIBRATE` để làm gì?
- Khi mới mở `emg/raw_test.py`, không có file model export sẵn (`.pkl` / `.onnx`). Code tự đọc file mẫu [OpenBCI-RAW-2026-11-06_13-26-30.txt](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING/data/OpenBCI-RAW-2026-11-06_13-26-30.txt) (marker `1 = RELAXED`, `2 = EXTENDED`, `3 = CLOSED`) và **fit lại SVM ngay trong RAM**.
- Khi dán lại điện cực sang vị trí hơi khác, đổi độ ẩm da, đổi tư thế tay hoặc gain, mô hình cũ sẽ kém chính xác → bấm **`CALIBRATE RELAXED` → `CALIBRATE EXTENDED` → `CALIBRATE CLOSED`** (`2 s` chuẩn bị + `8 s` giữ mỗi tư thế, bỏ `0.3 s` đầu). Khi đủ 3 tư thế, code **bỏ model cũ và fit lại SVM** trên dữ liệu mới vừa thu (lưu trong RAM; tắt cửa sổ sẽ quay về file `.txt` mặc định).
- Khi mất dữ liệu `> 500 ms`, bộ lọc được reset và giao diện chuyển về **`WAITING`**.

---

## 6. Kết quả thực nghiệm (dữ liệu ngày `2026-11-06`)

Nguồn: [REPORT.md](file:///home/huy/aeroloop_gazebo_classic/Launch/UI/.logs/emg-2026-11-06-132630/REPORT.md) — `OpenBCI-RAW-2026-11-06_13-26-30.txt` (`249.8 s`, `62,366` mẫu ở `250 Hz`, 8 chu kỳ lặp, **`723` cửa sổ**: `REST 240`, `EXTENDED 246`, `CLOSED 237`).

| Cấu hình (chặn dải rộng `45–55 / 95–105 Hz`) | Leave-one-cycle-out | 6 chu kỳ đầu → 2 cuối | REST false active |
| --- | ---: | ---: | ---: |
| `CH1/CH2` SVM | `89.29%` | `98.89%` | `26.67%` |
| **`CH1–CH4` SVM** | **`98.75%`** | **`98.89%`** | **`2.08%`** |
| `CH1/CH2` LDA | `89.26%` | `97.70%` | `21.25%` |
| `CH1–CH4` LDA | `98.33%` | `98.89%` | `4.17%` |

- **Ma trận nhầm lẫn `CH1–CH4` SVM** (hàng/cột: `REST`, `EXTENDED`, `CLOSED`): `[[235, 0, 5], [0, 245, 1], [2, 1, 234]]`.
- **Ảnh hưởng của bộ lọc điện lưới:** nếu chỉ dùng notch hẹp `50/100 Hz`, độ chính xác `CH1–CH4` SVM tụt còn **`45.05%`** (do năng lượng gần `50/100 Hz` chiếm `99.79–99.995%` dải `20–110 Hz`).

### Hạn chế cần ghi rõ
- `98.75%` là kết quả **trong cùng 1 buổi đo** với thứ tự động tác lặp cố định — **chưa** kiểm chứng chéo khác ngày hoặc với thứ tự ngẫu nhiên độc lập.
- SVM hiện **chưa có cơ chế từ chối mẫu lạ / outlier** (cử động bất thường vẫn bị ép gán vào 1 trong 3 nhãn).
- Vẫn phụ thuộc mạnh vào bộ lọc chặn dải rộng `45–55 / 95–105 Hz`; cần tiếp tục cải thiện chất lượng tiếp xúc điện cực / nối `BIAS`.
- Hiện tại chỉ là **prototype read-only**, chưa tích hợp vào điều khiển bay.

---

## 7. Cách chạy nhanh

```bash
cd ~/aeroloop_gazebo_classic

# Chế độ 1: Envelope + Nearest-Centroid (không cần OpenBCI GUI)
./Launch/UI/run_emg.sh

# Chế độ 2: Raw 4 kênh + SVM (không cần OpenBCI GUI)
./Launch/UI/run_emg_raw.sh

# Tự động kết nối luôn dongle Cyton khi mở Chế độ 2:
/usr/bin/python3 Launch/UI/emg/raw_test.py --serial /dev/ttyUSB0
```

Các bước trên UI: gạt công tắc nguồn board Cyton sang **`PC`** → bấm **`CONNECT`** → đợi trạng thái **`LIVE`** → thử hoặc bấm **`CAPTURE` / `CALIBRATE`** đủ 3 tư thế.

*(Cũng có thể chạy bộ test parser/classifier của Chế độ 1 bằng `/usr/bin/python3 -m unittest discover -s Launch/UI -p 'test_emg.py' -v`.)*

---

## 8. Kịch bản thuyết trình ngắn (~35 giây)

> “Ở chế độ 2 (**EMG Raw + SVM**), hệ thống đọc trực tiếp **4 kênh điện cơ thô (`CH1–CH4`)** từ board OpenBCI Cyton ở `250 Hz` mà không cần mở OpenBCI GUI. Tín hiệu thu từ 4 cảm biến sEMG khô `SEN0240` đặt trên các nhóm cơ nông vùng cẳng tay, được lọc băng thông **`20–110 Hz`** và loại mạnh nhiễu điện lưới **`50/100 Hz`**, sau đó cắt cửa sổ **`256 ms`**. Ở mỗi cửa sổ, em trích **5 đặc trưng miền thời gian** mỗi kênh (`RMS, MAV, WL, ZC, SSC`) thành vector 20 chiều và đưa vào **SVM (`StandardScaler + SVC`)** để phân loại 3 tư thế tay: **`RELAXED`**, **`EXTENDED`**, **`CLOSED`**, qua cổng ổn định **`250 ms`**.
>
> Mô hình đạt **`98.75%`** balanced accuracy trong đánh giá leave-one-cycle-out cùng buổi đo; ngoài ra UI có nút **`CALIBRATE`** để thu lại 3 tư thế và huấn luyện lại SVM trong RAM mỗi khi dán lại điện cực. Hiện module hoạt động **read-only** để kiểm chứng độ ổn định trước khi nối vào điều khiển drone.”
