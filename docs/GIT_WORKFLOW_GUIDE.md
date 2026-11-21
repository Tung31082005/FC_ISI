# HƯỚNG DẪN QUY CHUẨN QUẢN LÝ DỰ ÁN & QUY TRÌNH GIT (GIT WORKFLOW GUIDE)

Tài liệu này quy định tiêu chuẩn phối hợp làm việc nhóm, phân chia trách nhiệm thư mục và quy trình quản lý nhánh Git chuyên nghiệp cho dự án phát triển hệ thống điều khiển bay **FC_ISI (Flight Controller)**.

---

## 1. Cấu Trúc Dự Án Đơn Nhánh Tập Trung (Monorepo Architecture)

Dự án sử dụng mô hình **Monorepo** – toàn bộ các thành phần của hệ thống cùng tồn tại trên một nhánh và được phân chia theo thư mục độc lập để tránh xung đột mã nguồn khi nhiều người cùng làm:

```text
Flight-Controller/
├── firmware/       # [Kỹ sư Firmware] RTOS ChibiOS, Driver cảm biến, AHRS, Cascaded PID
├── web_gcs/        # [Kỹ sư Web/Frontend] Giao diện trạm mặt đất 3D Dashboard, Web Serial
├── tools/          # [Kỹ sư Công cụ] Script nạp firmware (.px4), tiện ích test cổng COM
├── scripts/        # [Kỹ sư Toán/Điều khiển] Code mô phỏng Python (Quaternion, Dynamics)
└── docs/           # [Tất cả] Báo cáo kỹ thuật, sơ đồ kiến trúc, tài liệu hướng dẫn
```

> [!IMPORTANT]
> **Quy tắc phân vùng trách nhiệm (Directory Ownership):**
> * Kỹ sư làm mảng nào chỉ sửa mã nguồn trong thư mục phụ trách của mảng đó.
> * Không tạo các nhánh Git vĩnh viễn mang tên thư mục (như nhánh `web`, nhánh `driver`) vì sẽ làm chia cắt hệ thống và gây xung đột nghiêm trọng khi gộp code.

---

## 2. Hệ Thống Phân Cấp Nhánh Git (Branching Strategy)

Dự án áp dụng mô hình **Feature-Branch Workflow** chuẩn công nghiệp:

```mermaid
gitGraph
   commit id: "v0.1.0-Initial"
   branch base_dev
   checkout base_dev
   commit id: "chibios_setup"
   
   branch feat/mpu6000-driver
   checkout feat/mpu6000-driver
   commit id: "spi1_bus"
   commit id: "read_accel_gyro"
   checkout base_dev
   merge feat/mpu6000-driver id: "PR #1 (Merged)"
   
   branch feat/web-dashboard
   checkout feat/web-dashboard
   commit id: "threejs_cube"
   checkout base_dev
   merge feat/web-dashboard id: "PR #2 (Merged)"
   
   checkout main
   merge base_dev id: "Release v0.2.0" tag: "v0.2.0"
```

### Chi tiết 3 cấp độ nhánh:

| Cấp độ | Tên nhánh | Mục đích & Quy định |
| :--- | :--- | :--- |
| **Cấp 1: Release** | `main` | **Tuyệt đối an toàn.** Chỉ chứa code đã bay thử ngoài trời thành công, ổn định 100%. Gắn thẻ phiên bản (ví dụ: `v1.0.0`). Bị khóa push trực tiếp. |
| **Cấp 2: Tích hợp** | `base_dev` | **Nhánh trung tâm.** Chứa code đang trong quá trình thử nghiệm và tích hợp của cả đội. Mọi tính năng hoàn thành đều gộp về đây. |
| **Cấp 3: Tính năng** | `feat/...`<br>`fix/...`<br>`test/...` | **Nhánh làm việc ngắn hạn.** Sinh ra từ `base_dev` để làm 1 nhiệm vụ cụ thể. Khi hoàn thành và test OK $\rightarrow$ Gộp về `base_dev` qua Pull Request rồi xóa nhánh. |

---

## 3. Quy Ước Đặt Tên Nhánh & Commit (Naming Conventions)

### 3.1. Quy ước đặt tên nhánh
Cú pháp: `<tiền_tố>/<nội_dung_ngắn_gọn>`

* **`feat/...` (Feature - Tính năng mới):**
  * `feat/mpu6000-driver`: Viết driver SPI đọc cảm biến MPU-6000.
  * `feat/mahony-ahrs`: Thuật toán ước lượng góc nghiêng Roll/Pitch/Yaw.
  * `feat/cascaded-pid`: Vòng lặp điều khiển PID phân tầng.
  * `feat/web-attitude-visualizer`: Giao diện 3D theo dõi góc bay thời gian thực.
  * `feat/mavlink-telemetry`: Đóng gói giao thức truyền tin MAVLink 2.0.
* **`fix/...` (Sửa lỗi):**
  * `fix/usb-disconnect-hang`: Khắc phục lỗi treo khi ngắt kết nối USB.
  * `fix/spi-dma-timeout`: Sửa lỗi tràn timeout bus SPI1.
* **`test/...` (Thử nghiệm / Nghiên cứu):**
  * `test/ekf3-filter-sim`: Thử nghiệm mô phỏng Kalman Filter trên Python.

### 3.2. Quy ước đặt tên Commit (Conventional Commits)
Cú pháp: `<loại>(<phạm vi>): <mô tả ngắn bằng tiếng Anh hoặc tiếng Việt không dấu>`

* `feat(firmware): add MPU-6000 SPI initialization`
* `fix(usb): handle soft disconnect on startup`
* `docs(readme): update build and upload instructions`
* `refactor(math): optimize quaternion multiplication`

---

## 4. Quy Trình Phối Hợp Làm Việc Nhóm (Team Workflow)

Mỗi thành viên khi nhận một nhiệm vụ mới đều thực hiện theo đúng 6 bước sau:

### Bước 1: Luôn cập nhật code mới nhất từ GitHub
Trước khi bắt tay vào làm, chuyển về `base_dev` và kéo toàn bộ cập nhật của các thành viên khác về máy:
```bash
git checkout base_dev
git pull origin base_dev
```

### Bước 2: Tạo nhánh riêng cho tính năng của mình
```bash
git checkout -b feat/ten-tinh-nang
```

### Bước 3: Viết code, nạp test và commit thường xuyên
Chia nhỏ công việc thành nhiều commit rõ ràng, không gom toàn bộ vào một commit khổng lồ:
```bash
git add .
git commit -m "feat(scope): noi dung cong viec vua hoan thanh"
```

### Bước 4: Đồng bộ lại với nhánh chính trước khi gộp (Chống xung đột)
Trước khi đẩy code lên GitHub, cần kiểm tra xem trong lúc mình làm có ai vừa gộp code mới vào `base_dev` hay không:
```bash
# 1. Kéo cập nhật mới nhất của base_dev
git checkout base_dev
git pull origin base_dev

# 2. Quay lại nhánh của mình và gộp code mới vào
git checkout feat/ten-tinh-nang
git merge base_dev
```
*(Nếu có xung đột, VS Code sẽ làm nổi bật vị trí xung đột. Bạn chỉ cần chọn dòng code đúng rồi lưu lại).*

### Bước 5: Đẩy nhánh lên GitHub & Mở Pull Request (PR)
```bash
git push -u origin feat/ten-tinh-nang
```
1. Truy cập vào kho chứa trên GitHub: `https://github.com/Tung31082005/FC_ISI`.
2. Bấm vào nút **Compare & pull request**.
3. Điền mô tả chi tiết công việc đã làm, đính kèm kết quả test trên bo mạch thực tế.
4. Gán (Assign) thành viên trong nhóm vào mục **Reviewers**.

### Bước 6: Duyệt code và Gộp nhánh (Code Review & Merge)
* Người được gán review sẽ kiểm tra logic code, các cảnh báo biên dịch và tính an toàn.
* Sau khi bấm **Approve**, tiến hành **Merge pull request** vào `base_dev`.
* Xóa nhánh `feat/ten-tinh-nang` trên GitHub và trên máy cục bộ:
  ```bash
  git checkout base_dev
  git pull origin base_dev
  git branch -d feat/ten-tinh-nang
  ```

---

## 5. Các Lệnh Cứu Hộ Khi Gặp Sự Cố Git (Cheat Sheet)

| Tình huống | Lệnh thực hiện | Giải thích |
| :--- | :--- | :--- |
| **Muốn lưu tạm code chưa xong để đổi nhánh gấp** | `git stash`<br>`git checkout <nhanh-khac>`<br>`git stash pop` | Cất toàn bộ code đang viết dở vào bộ nhớ tạm và lấy lại khi quay về. |
| **Hủy bỏ toàn bộ thay đổi chưa commit** | `git restore .` | Đưa toàn bộ file về trạng thái sạch sẽ của commit gần nhất. |
| **Xóa một commit vừa tạo nhưng giữ lại code** | `git reset --soft HEAD~1` | Hủy commit gần nhất, code vẫn còn nguyên trong vùng làm việc để sửa lại. |
| **Xem lịch sử commit dạng cây trực quan** | `git log --oneline --graph --all` | Hiển thị toàn bộ các nhánh và điểm gộp code trực quan trong terminal. |
