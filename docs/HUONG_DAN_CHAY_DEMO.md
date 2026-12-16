# Hướng dẫn Chạy & Trình diễn Demo (Bản đồ Thực tế + Tự dựng Đồ thị)

Tài liệu này hướng dẫn nhanh cách khởi chạy và trình diễn **Hệ thống Định tuyến & Mô phỏng Thuật toán Đồ thị** chạy trực tiếp trên Linux (giao diện tiếng Việt phẳng tone trắng / đen / xám / xanh dương đậm, gồm **2 chế độ trong cùng 1 cửa sổ**: **Bản đồ thực tế** và **Tự dựng đồ thị**).

---

## 1. Chạy nhanh ứng dụng trên Linux và Windows

### Trên Linux (Ubuntu / Debian)
```bash
cd /home/an-vu/CodingCoding/ktrqd
./run_linux_demo.sh
```

> **Lưu ý:** Nếu trước đó bạn đang mở cửa sổ phiên bản cũ, hãy đóng cửa sổ cũ trước khi chạy lại `./run_linux_demo.sh`.
> Nếu cài trên máy Ubuntu Linux mới, cài sẵn các gói GTK4/Cairo:
> ```bash
> sudo apt update
> sudo apt install -y python3-gi python3-cairo gir1.2-gtk-4.0 gir1.2-adw-1
> ```

### Trên Windows 10 / 11
- **Cách 1 (WSL2 + WSLg — khuyến nghị):** chạy `wsl --install` trong PowerShell, mở Ubuntu WSL2, cài các gói GTK4/Cairo ở trên rồi chạy `./run_linux_demo.sh` để cửa sổ hiển thị trực tiếp trên Windows.
- **Cách 2 (Thuần Windows qua MSYS2 UCRT64):** cài Rust cho Windows và MSYS2, chạy trong MSYS2 UCRT64:
  ```bash
  pacman -S --needed mingw-w64-ucrt-x86_64-gtk4 mingw-w64-ucrt-x86_64-libadwaita \
    mingw-w64-ucrt-x86_64-python-gobject mingw-w64-ucrt-x86_64-python-cairo
  ```
  Sau đó chạy `.\run_windows_demo.ps1` trong PowerShell tại thư mục gốc dự án.

---

## 2. Chế độ 1 — Tab `Bản đồ thực tế` (Đường đi ngắn nhất trên map thật)

Tab này vẽ trực tiếp toàn bộ mạng lưới đường phố OpenStreetMap khu vực Làng Đại học ĐHQG-HCM & Phúc Đạt Tower (**13.174 nút đường**, **26.019 cạnh đường bộ thực tế**, **54 địa điểm** và thước tỷ lệ mét thật ở góc dưới trái).

- **Chọn Điểm đi (`S`) & Điểm đến (`T`):**
  - **Chuột trái** vào bất kỳ chấm địa điểm nào trên bản đồ để đặt **Điểm đi (`S`)**.
  - **Chuột phải** vào bất kỳ chấm địa điểm nào trên bản đồ để đặt **Điểm đến (`T`)**.
  - Hoặc gõ tìm kiếm không dấu vào ô tìm kiếm bên phải (ví dụ: `phuc dat`, `uit`, `ktx b`, `ho da`, `bach khoa`), dùng nút **`Gán cho T` / `Gán cho S`** để chuyển đối tượng gán, hoặc chọn từ danh sách xổ xuống.
- **Thu phóng & Di chuyển:** Lăn con lăn chuột để phóng to/thu nhỏ; kéo giữ nền bản đồ để di chuyển; bấm **`Vừa bản đồ`** hoặc **`Phóng vào tuyến`**.
- **Chọn tiêu chí & So sánh thuật toán:**
  - Chọn **`Ngắn nhất (mét)`** hoặc **`Nhanh nhất (phút)`**.
  - Chuyển đổi giữa **`A* Hai chiều`**, **`A*`** và **`Dijkstra`**.
  - Bấm **`So sánh 3 thuật toán`** để thấy cả 3 thuật toán đều ra cùng quãng đường vật lý chính xác tới từng mét (`sai lệch 0 m`), đồng thời đối chiếu số nút phải mở rộng.

---

## 3. Chế độ 2 — Tab `Tự dựng đồ thị` (Tự đặt tên đỉnh, khoảng cách & chạy từng bước)

Tab này cho phép bạn tự vẽ đồ thị tùy ý hoặc nạp mẫu dựng sẵn để xem mô phỏng từng bước:

### Thao tác dựng đồ thị của riêng bạn
1. Chuyển sang mẫu **`Đồ thị trống`** (hoặc bấm **`Xóa hết`**).
2. Nhập tên tùy ý vào ô **`Tên đỉnh mới:`** ở cột phải (ví dụ: `Nhà trọ`, `Cổng A`, `Thư viện`... — nếu để trống hệ thống tự đặt `A, B, C...`), chọn chế độ **`+ Thêm đỉnh`** rồi bấm lên vùng vẽ để đặt từng đỉnh.
3. Chỉnh thông số cạnh mặc định ở mục **2. Thêm đỉnh / Cạnh & Chỉnh sửa**:
   - **`Khoảng cách (m/w):`** nhập số khoảng cách bất kỳ (có thể bật **`Tự tính khoảng cách`** để tự lấy khoảng cách Euclid theo vị trí vẽ).
   - **`Dung lượng luồng:`** dùng cho bài toán Luồng cực đại.
   - **`Cạnh có hướng:`** bật nếu là đường một chiều, tắt nếu là đường hai chiều.
4. Chọn chế độ **`+ Nối cạnh`**, bấm đỉnh đầu rồi bấm đỉnh cuối để nối.
5. Ở chế độ **`Chọn / Kéo`**, bạn có thể kéo đỉnh di chuyển tự do, hoặc chạm vào bất kỳ đỉnh/cạnh nào để **Đổi tên**, sửa **Khoảng cách / Dung lượng**, **Đảo chiều** hay **Xóa**.
6. Chọn **`Đặt S / T`** (hoặc chuột phải vào đỉnh bất kỳ) để đặt Nguồn `S` và Đích `T`, sau đó bấm **`Chạy từng bước`** hoặc **`So sánh tất cả`**.

### Kịch bản các mẫu dựng sẵn đáng thử
1. **`Làng Đại học ĐHQG-HCM (11 đỉnh - mét thật)`**: Tọa độ các đỉnh chiếu theo GPS thật từ `lang_dai_hoc_coordinates.geojson` và trọng số từng cạnh là **khoảng cách đường bộ thực tế bằng mét** lấy từ mạng đường thật.
2. **`Mạng lõi IP/OSPF & MPLS-TE (12 router)`**: Mô hình 12 router phân tầng minh họa tuyến Dijkstra độ trễ cực tiểu `26 ms` và Max-Flow `140 Gbps` cùng 4 tuyến Min-Cut.
3. **`Tuyến quang EDFA trọng số âm (10 nút)`**: Minh họa Dijkstra từ chối cạnh âm và Bellman-Ford tìm suy hao tối ưu `14 dB`.
4. **`So sánh A* và Dijkstra (9 đỉnh)`**: Cùng tìm đường tối ưu `29`, thấy rõ Dijkstra mở `9` đỉnh (kể cả `Bẫy 1, Bẫy 2, Bẫy 3`), A\* mở `5` đỉnh và A\* Hai chiều chỉ mở `3` đỉnh.
5. **`Trọng số âm - Bellman-Ford (6 đỉnh)`**: Đường ngắn nhất qua cạnh âm (`0`); thử sửa cạnh `A -> C` từ `5` thành `1` để xem Bellman-Ford phát hiện chu trình âm (`A -> C -> A`).
6. **`Mạng Luồng Cực Đại CLRS (6 đỉnh)`**: Chuyển sang **`Luồng cực đại`**, bấm **`|<`** rồi **`Chạy`** để xem từng pha đồ thị tầng `Tầng 0..3`, đẩy luồng `flow/cap` và phân hoạch lát cắt cực tiểu **`Luồng cực đại = 23 | Lát cắt cực tiểu = 23 (Khớp)`**.

---

## 4. Kiểm chứng tự động & Bản đồ Android Offline

- **Chạy toàn bộ unit test kiểm chứng toán học (gồm 120 đồ thị ngẫu nhiên):**
  ```bash
  cd /home/an-vu/CodingCoding/ktrqd/rust
  cargo test --workspace --release
  ```
- **Tài liệu ứng dụng Android Offline (`com.ktrqd.nav`):** xem [TAI_LIEU_VA_HUONG_DAN.md](file:///home/an-vu/CodingCoding/ktrqd/docs/TAI_LIEU_VA_HUONG_DAN.md) và [LangDaiHocNav_Docs_va_HuongDan.pdf](file:///home/an-vu/CodingCoding/ktrqd/docs/LangDaiHocNav_Docs_va_HuongDan.pdf).
