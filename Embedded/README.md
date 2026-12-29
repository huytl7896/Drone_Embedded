# EMG test — các lệnh chạy

## 1. Chạy riêng trên máy Huy, không dùng Jetson

Cắm dongle vào máy Huy. Mở OpenBCI GUI, kết nối Cyton rồi bật **Start Data Stream**.

Trong widget **Networking** chọn **UDP / TimeSeriesRaw / 127.0.0.1 / 12346**, bật **Start Networking**. Trong System Control Panel, BrainFlow Streamer chọn **File** để không gửi lẫn dữ liệu nhị phân.

Mở terminal trên máy Huy:

```bash
cd ~/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING
./run.sh
```

UI tên **Aeroloop · Raw EMG gesture test**. Nếu chưa nghe, bấm **START LISTENING**. Calibration lần lượt **RELAXED → EXTENDED → CLOSED**, mỗi lần **2 giây chuẩn bị + 8 giây giữ**. Chờ hoàn tất từng lần, rồi thử lại theo thứ tự khác.

Bản chạy độc lập đã lưu code và file raw train trong `Launch/UI/EMG_RAW_WORKING/`. Không cần Jetson hay SSH. Phần mềm này không tự cấu hình Cyton: trong OpenBCI Hardware Settings đặt **CH1–CH4 ON / Normal, Bias Include OFF, SRB2 OFF; CH5–CH8 OFF**, giữ gain/SRB1 phù hợp như phiên đã thu. Calibration cần làm lại mỗi lần mở hoặc đổi cấu hình/vị trí cảm biến.

## 2. Dongle trên Jetson, UI trên máy Huy

Không mở OpenBCI GUI dùng dongle trên Jetson. Cửa sổ thứ nhất trên máy Huy:

```bash
ssh -L 18765:127.0.0.1:18765 h115labrehab@100.123.93.32
cd ~/Embedded
./run_server.sh
```

Giữ terminal này mở. Cửa sổ thứ hai trên máy Huy:

```bash
cd ~/aeroloop_gazebo_classic
./Embedded/run_ui.sh
```

UI tên **Aeroloop · Jetson EMG · Three gestures**. Chờ **LIVE**, rồi calibration ba mode như phần 1. Jetson đọc dongle, lọc và nhận dạng; máy Huy chỉ hiển thị và gửi thao tác calibration.

Service tự đặt **CH1–CH4 ON / Normal, Bias Include OFF, SRB2 OFF; CH5–CH8 OFF**. Gain/SRB1 giữ theo board. Đã xác nhận hai thanh ghi Bias bằng `0x00` trong phiên ngày 06/11/2026.

Raw CSV, calibration và cấu hình được lưu tại `~/Embedded/sessions/<time>/` trên Jetson. Đóng UI sẽ dừng service và giải phóng dongle; muốn chạy lại thì mở lại service và UI. Chi tiết: [README_GESTURE.md](README_GESTURE.md).

## 3. Chỉ test Jetson đọc dongle, không UI/nhận dạng

Chạy trong terminal SSH trên Jetson khi service và OpenBCI GUI đã dừng:

```bash
cd ~/Embedded
./run_test.sh --port /dev/ttyUSB0 --seconds 10
```

Raw CSV và báo cáo lưu ở `~/Embedded/recordings/`. Lệnh này chỉ kiểm tra thu mẫu, không áp dụng cấu hình kênh ở phần 2.

## Dung lượng

Đo ngày 06/11/2026: `Embedded` trên máy Huy khoảng **100 KB**; `~/Embedded` trên Jetson khoảng **241 MB**. Con số trên máy Huy không bao gồm thư mục độc lập `Launch/UI/EMG_RAW_WORKING` và dữ liệu train trong đó. CSV tiếp tục tăng khi đang thu.

```bash
# Máy Huy
du -sh ~/aeroloop_gazebo_classic/Embedded
du -sh ~/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING
# Jetson
du -sh ~/Embedded
```

Cả hai UI đều chỉ test EMG, không gửi lệnh drone. Calibration không phải phép đo độ chính xác độc lập.
