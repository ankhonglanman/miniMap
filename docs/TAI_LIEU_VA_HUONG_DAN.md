# Ứng dụng Định tuyến GPS Offline Khu vực Làng Đại học ĐHQG-HCM & Phúc Đạt Tower
**Tài liệu Kỹ thuật Hệ thống & Hướng dẫn Sử dụng (Rust Core + Android Native)**

- **Phiên bản:** `1.0.0` (`applicationId = "com.ktrqd.nav"`)
- **Ngày phát hành:** `06/12/2026`
- **Kiến trúc:** Lõi định tuyến **Rust** (`nav-core`, không dùng thư viện ngoài) + cầu nối **JNI trực tiếp** (`libnav_android.so`) + giao diện **Kotlin / Jetpack Compose + MapLibre Native 11.13.5 Offline**
- **Phạm vi dữ liệu:** `54` địa điểm (POI) thuộc `11` nhóm, `13.174` nút đường, `26.019` cạnh có hướng, `262` tên đường OpenStreetMap (thành phần liên thông mạnh SCC), bản đồ nền vector offline `z10–z14` (`3,4 MB`), **hoạt động 100% không cần Internet** (`AndroidManifest.xml` không khai báo quyền `INTERNET`).

---

## Mục lục

1. [Tổng quan Hệ thống & Kiến trúc](#1-tổng-quan-hệ-thống--kiến-trúc)
2. [Hướng dẫn Sử dụng Ứng dụng Android](#2-hướng-dẫn-sử-dụng-ứng-dụng-android)
3. [Tài liệu Kỹ thuật Chi tiết (Developer Docs)](#3-tài-liệu-kỹ-thuật-chi-tiết-developer-docs)
4. [Kết quả Kiểm chứng & Đánh giá Hiệu năng (Benchmark)](#4-kết-quả-kiểm-chứng--đánh-giá-hiệu-năng-benchmark)
5. [Hướng dẫn Build, Kiểm thử & Mở rộng sang iOS](#5-hướng-dẫn-build-kiểm-thử--mở-rộng-sang-ios)
6. [Phụ lục A: Danh sách đầy đủ 54 địa điểm (POI)](#6-phụ-lục-a-danh-sách-đầy-đủ-54-địa-điểm-poi)

---

## 1. Tổng quan Hệ thống & Kiến trúc

### 1.1. Mục tiêu & Phạm vi địa lý

Ứng dụng giải quyết bài toán **tìm đường ngắn nhất / nhanh nhất và dẫn đường GPS thời gian thực** trong khu vực **Làng Đại học ĐHQG-HCM (Thủ Đức – Dĩ An) và cụm Phúc Đạt Tower** với yêu cầu:

- **Tốc độ xử lý cấp micro-giây (`µs`):** Mọi thuật toán đồ thị, chỉ mục không gian, lọc nhiễu GPS, bám đường (map matching) và tái định tuyến (rerouting) đều viết bằng **Rust** biên dịch về mã máy ARM64/x86_64, không cấp phát heap trong lúc truy vấn.
- **Hoạt động 100% Offline:** Cả đồ thị định tuyến (`lang_dai_hoc_roads.navbin`, `732 KB`) lẫn gói bản đồ nền vector (`lang_dai_hoc.mbtiles`, font tiếng Việt `Noto Sans`, sprite) đều đóng gói trực tiếp trong APK. Không gọi API mạng, không tốn cước 4G/5G, vẫn chạy ổn định ở **Chế độ Máy bay**.
- **Sẵn sàng đa nền tảng:** Lõi `nav-core` tách biệt hoàn toàn khỏi Android; `nav-android-jni` phục vụ Android (đã hoàn thiện và kiểm chứng), còn `nav-ffi` cung cấp chuẩn C-ABI (`nav_ffi.h`) và script `build_ios_rust.sh` để đóng gói `NavCore.xcframework` cho iOS ở bước tiếp theo.

### 1.2. Kiến trúc 3 tầng hiệu năng cao

```text
+------------------------------------------------------------------------------+
| Tầng 3: Giao diện & Cảm biến thiết bị (Android Native - Kotlin / Compose)    |
|  - MainActivity.kt / NavController.kt : UI Jetpack Compose, StateFlow        |
|  - MapLibreView.kt                    : MapLibre Native 11.13.5 + MBTiles    |
|  - OfflineMapInstaller.kt             : Giải nén gói offline_map khi mở app  |
|  - LocationTracker.kt                 : FusedLocationProviderClient + GPS    |
+---------------------------------------+--------------------------------------+
                                        | JNI trực tiếp (0 overhead wrapper)
                                        v
+------------------------------------------------------------------------------+
| Tầng 2: Cầu nối Native                                                       |
|  - Android : rust/crates/nav-android-jni -> libnav_android.so (arm64/x86_64) |
|  - iOS/C   : rust/crates/nav-ffi         -> libnav_ffi.a + nav_ffi.h         |
+---------------------------------------+--------------------------------------+
                                        | Zero-copy slice & Mutex scratchpad
                                        v
+------------------------------------------------------------------------------+
| Tầng 1: Lõi Tính toán Rust (rust/crates/nav-core - 0 external crates)        |
|  - graph.rs   : Đồ thị CSR fixed-point (.navbin NVGR v1 + CRC32)             |
|  - heap.rs    : 4-ary Min-Heap                                               |
|  - routing.rs : Dijkstra, A*, Bidirectional A* (0 heap alloc/query)          |
|  - spatial.rs : Lưới không gian 50m (SpatialGrid) & phép chiếu đoạn thẳng    |
|  - gps.rs     : GpsFilter (làm mượt theo sai số) & MapMatcher theo hướng     |
|  - session.rs : NavSession (chỉ dẫn rẽ tiếng Việt, hysteresis lệch tuyến)    |
+------------------------------------------------------------------------------+
```

### 1.3. Cấu trúc mã nguồn & Thành phần gói ứng dụng

| Đường dẫn | Vai trò | Kích thước / Quy mô |
|---|---|---|
| `lang_dai_hoc_coordinates.geojson` | Dữ liệu tọa độ 54 POI chuẩn hóa từ OpenStreetMap | `54` POI, `11` nhóm |
| `scripts/fetch_osm_roads.py` | Tải dữ liệu đường phố OSM, tách thành phần liên thông mạnh (SCC) | `13.174` nút, `26.019` cạnh, `262` tên đường |
| `scripts/fetch_offline_map.py` | Tải vector tiles `z10–z14`, glyphs tiếng Việt, sprites thành gói offline | `3,4 MB` (`1,5 MB` `.mbtiles` với `30` tile) |
| `rust/crates/nav-core` | Thư viện lõi Rust thuần (CSR graph, routing, spatial grid, GPS, session) | `0` dependency ngoài |
| `rust/crates/nav-compiler` | Trình biên dịch JSON OSM/POI sang `.navbin` và tính hệ số heuristic | CLI công cụ build |
| `rust/crates/nav-android-jni` | Thư viện động JNI `libnav_android.so` | `383 KB` (`arm64-v8a`), `427 KB` (`x86_64`) |
| `rust/crates/nav-ffi` | C-ABI (`nav_ffi.h`) phục vụ iOS `XCFramework` và test C | `455 KB` (`libnav_ffi.so` desktop) |
| `rust/crates/nav-bench` | Bộ benchmark và kiểm chứng đối chiếu thuật toán | Test POI-54 + Roads + Replay |
| `mobile/android/app/src/main/assets/` | Chứa `lang_dai_hoc_roads.navbin` và thư mục `offline_map/` | `732 KB` + `3,4 MB` |
| `mobile/android/app/build/outputs/apk/debug/app-debug.apk` | Gói cài đặt Android đã tích hợp đầy đủ JNI + bản đồ offline | `68 MB` |

---

## 2. Hướng dẫn Sử dụng Ứng dụng Android

### 2.1. Yêu cầu thiết bị, Cài đặt & Khởi chạy lần đầu

- **Thiết bị hỗ trợ:** Điện thoại/máy tính bảng **Android 7.0 trở lên** (`minSdk = 24`, `targetSdk = 35`), hỗ trợ ABI `arm64-v8a` (máy thật) hoặc `x86_64` (máy ảo Emulator).
- **Quyền truy cập:** Ứng dụng chỉ xin quyền vị trí (`ACCESS_FINE_LOCATION`, `ACCESS_COARSE_LOCATION`). Hoàn toàn **không** yêu cầu quyền truy cập Internet.
- **Lần mở đầu tiên:** Ứng dụng hiển thị thông báo *"Đang nạp lõi Rust & bản đồ Làng Đại học..."* trong tích tắc để:
  1. Giải nén gói `offline_map/` (`style_local.json`, `lang_dai_hoc.mbtiles`, `fonts/`, `sprites/`) vào thư mục nội bộ của ứng dụng (`OfflineMapInstaller.ensureInstalled`).
  2. Nạp đồ thị nhị phân `lang_dai_hoc_roads.navbin` vào RAM và làm nóng bộ nhớ đệm thuật toán (`EngineState`).
  3. Mặc định tính sẵn tuyến **Phúc Đạt Tower → UIT** và tự động thu phóng bản đồ vừa khung đường đi.

### 2.2. Giao diện bản đồ & Bảng màu phân loại 54 địa điểm

Bản đồ nền vector hiển thị chi tiết đường phố, khối nhà 3D, cây xanh, mặt nước (Hồ Đá) và nhãn địa danh tiếng Việt có dấu rõ nét. Các POI được tô màu theo nhóm chức năng trong `MapLibreView.kt`:

| Màu hiển thị | Mã màu | Nhóm địa điểm | Số lượng | Ví dụ tiêu biểu |
|---|---|---|---|---|
| Xanh dương đậm | `#2563EB` | Trường thành viên ĐHQG-HCM | `7` | UIT, HCMUT CS2, HCMUS CS2, UEL, HCMIU |
| Xanh dương nhạt | `#0284C7` | Trường ĐH lân cận | `3` | ĐH Nông Lâm, ĐH An ninh, ĐH TDTT |
| Tím | `#7C3AED` | Ký túc xá | `3` | KTX Khu A, KTX Khu B, KTX Cỏ May |
| Đỏ tươi | `#EF4444` | Chung cư / Điểm gốc | `1` | Phúc Đạt Tower |
| Vàng hổ phách | `#D97706` | Quán cà phê & trà sữa | `8` | Highlands GO! Dĩ An, Jiangnam, BoBaPop |
| Cam | `#EA580C` | Quán ăn & chuỗi ẩm thực | `10` | Mì Cay Naga, Cơm Chay 8k, Bún đậu Gánh |
| Xanh ngọc | `#0D9488` | Giao thông / Bến xe | `4` | Ga ĐHQG, Bến xe Miền Đông Mới |
| Đỏ đậm | `#DC2626` | Y tế / Bệnh viện | `2` | BV Hoàn Mỹ Thủ Đức, BV Ung bướu CS2 |
| Xanh lá | `#16A34A` | Đơn vị ĐHQG / Chợ / Giải trí | `16` | NVHSV, Thư viện Trung tâm, Hồ Đá, GO! Dĩ An |

Ngoài các chấm POI, trên bản đồ còn hiển thị:
- **Đường dẫn tuyến:** Nét xanh dương sáng `#3B82F6` viền xanh đậm `#1E3A8A`.
- **Điểm xuất phát & Đích:** Chấm tròn lớn viền trắng kèm nhãn `Từ: ...` (xanh lá `#16A34A`) và `Đến: ...` (đỏ `#DC2626`).
- **Vị trí hiện tại (khi dẫn đường):** Chấm xanh dương có quầng sáng mờ bao quanh, tự bám theo tim đường.

### 2.3. Tìm kiếm địa điểm & Lập tuyến đường

1. **Chọn nhanh điểm đến:** Vuốt ngang dãy chip phía dưới ô tìm kiếm gồm 8 địa điểm hay dùng (`UIT`, `HCMUT CS2`, `KTX Khu A`, `KTX Khu B`, `Hồ Đá`, `GO! Dĩ An`, `Ga ĐHQG`, `Chợ Đông Hòa`).
2. **Tìm kiếm thông minh không dấu:** Chạm vào ô *"Tìm điểm đến (vd: uit, bach khoa, ktx b)..."* và gõ không cần dấu tiếng Việt (ví dụ: `phuc dat`, `thu vien`, `ho da`, `naga`). Lõi Rust sẽ lọc tức thì danh sách địa điểm khớp nhất.
3. **Đổi điểm xuất phát / Đảo chiều tuyến:**
   - Ở thẻ thông tin phía dưới, chạm vào dòng màu xanh lá **`Từ: ... (chạm để đổi)`** để mở danh sách chọn lại điểm bắt đầu.
   - Chạm biểu tượng **hai mũi tên đảo chiều (`SwapVert`)** bên phải để hoán đổi nhanh điểm đi và điểm đến.

| Tổng quan 100% Offline ở Chế độ Máy bay | Chọn nhanh tuyến Phúc Đạt Tower → HCMUT CS2 |
| :---: | :---: |
| ![Màn hình tổng quan ở chế độ máy bay](./images/android_05_offline_airplane_mode.png) | ![Xem trước tuyến đến HCMUT CS2](./images/android_02_route_preview.png) |
| *Tuyến mặc định Phúc Đạt Tower → UIT (`5.22 km • ~10 phút`, `769 µs`), góc phải hiển thị trạng thái `⚡ Offline • 54 POI`.* | *Chạm chip `HCMUT CS2`: tính tuyến `4.08 km • ~7 phút (92 nút đường)` trong `399 µs`.* |

### 2.4. Tùy chỉnh Tiêu chí & So sánh Thuật toán

Ngay dưới dòng quãng đường ở thẻ phía dưới là 5 nút chọn nhanh (chip):
- **Tiêu chí tối ưu:**
  - `Ngắn nhất`: Tối ưu theo tổng chiều dài thực tế trên mạng lưới đường (`road_distance_m`).
  - `Nhanh nhất`: Tối ưu theo thời gian di chuyển ước tính (`road_duration_s`), ưu tiên đường lớn/trục chính có vận tốc cao hơn.
- **Thuật toán tìm đường:**
  - `Bi-A*` *(Mặc định)*: Thuật toán A\* hai chiều, tìm kiếm đồng thời từ điểm đi và điểm đến để đạt tốc độ cao nhất.
  - `A*`: Thuật toán A\* một chiều dùng heuristic khoảng cách phẳng Equirectangular.
  - `Dijkstra`: Thuật toán tham chiếu cổ điển để đối chiếu độ chính xác và độ chênh số nút phải duyệt.

Thời gian tính toán thực tế của lõi Rust hiển thị ngay trong khung xanh lá bên phải (ví dụ `⚡ 399 µs`).

### 2.5. Chế độ Dẫn đường GPS Thực tế (`Dẫn đường GPS`)

Khi bấm nút xanh **`Dẫn đường GPS`**:
- **Banner chỉ dẫn trên cùng:**
  - Nền **xanh đen (`#0F172A`)**: Đang bám đúng tuyến, hiển thị mũi tên hướng đi (đi thẳng, rẽ trái, rẽ phải, quay đầu) kèm tên đường sắp rẽ và khoảng cách còn lại tới ngã rẽ (`Còn X m tới chỗ rẽ`).
  - Nền **đỏ đậm (`#B91C1C`)**: Cảnh báo bắt đầu đi lệch khỏi tuyến; nếu lệch liên tiếp 2 nhịp GPS, lõi Rust tự động tính lại tuyến mới và tăng bộ đếm **`Reroute #n`**.
  - Nền **xanh ngọc (`#065F46`)**: Khi cách đích `<= 25 m`, hiển thị thông báo **"Bạn đã đến <Tên địa điểm>"** và trạng thái `Hoàn thành`.
- **Thẻ thông số dưới cùng:**
  - Hiện tên điểm đích `(GPS Thực)`, quãng đường còn lại (`km`), thời gian ước tính (`phút`), tọa độ GPS sau khi đã khớp lên mặt đường (`Snap: lat, lon (rev n)`).
  - Nút biểu tượng **`MyLocation`** (tâm ngắm): Đưa camera khóa lại theo vị trí GPS nếu bạn vừa kéo tay xem trước bản đồ.
  - Nút đỏ **`Dừng`**: Kết thúc phiên dẫn đường và quay về màn hình lập tuyến.

| Dẫn đường GPS thực tế & bám đường | Tự động định tuyến lại (Reroute) ra QL.1K |
| :---: | :---: |
| ![Dẫn đường GPS thực tế](./images/android_03_live_gps_nav.png) | ![Tự động reroute khi đi lệch tuyến](./images/android_04_reroute_live.png) |
| *GPS bám tim đường, chỉ dẫn `Rẽ trái`, xử lý mỗi nhịp GPS hết `55 µs`, ghi nhận `Reroute #1`.* | *Khi đi lệch tuyến sang khu Bcons City, lõi Rust tự reroute ra QL.1K (`Rẽ phải vào Lê Quý Đôn`) chỉ trong `33 µs`.* |

### 2.6. Chế độ Mô phỏng Chạy xe (`Mô phỏng`)

Bấm nút **`Mô phỏng`** bên cạnh nút dẫn đường để kiểm thử hành trình trực tiếp trên màn hình mà không cần di chuyển ngoài thực tế. Ứng dụng sẽ nội suy từng bước dọc theo tuyến đường đã lập với chu kỳ `650 ms`/bước và tốc độ giả lập `11,0 m/s` (~`40 km/h`), đưa qua toàn bộ pipeline `GpsFilter → MapMatcher → NavSession` y hệt GPS thật.

| Mô phỏng hành trình ở Chế độ Máy bay | Chú thích các thành phần trên màn hình dẫn đường |
| :---: | :---: |
| ![Mô phỏng offline trong chế độ máy bay](./images/android_06_offline_sim_airplane.png) | **1. Banner chỉ dẫn (trên):** Mũi tên rẽ + câu lệnh tiếng Việt (*"Rẽ trái vào Tô Vĩnh Diện"*), khoảng cách tới chỗ rẽ (`61 m`), tốc độ xử lý Rust (`36 µs`).<br><br>**2. Bản đồ vector Offline:** Toàn bộ đường nội khu, công viên và khối tòa nhà 3D (Phúc Đạt Tower) hiển thị sắc nét ngay cả khi bật **Chế độ Máy bay** (`✈`).<br><br>**3. Chấm xanh GPS & tuyến:** Vị trí xe tự động bám đường theo hướng di chuyển (`rev 1`).<br><br>**4. Thanh điều khiển dưới:** Hiển thị đích đến `(Mô phỏng)`, quãng đường/thời gian còn lại, nút định tâm và nút **Dừng**. |

### 2.7. Xử lý sự cố thường gặp

| Tình huống | Nguyên nhân có thể | Cách khắc phục |
|---|---|---|
| Hiện `"Đang đợi tín hiệu GPS thiết bị..."` mãi | Đang ở trong nhà kín hoặc chưa bật Vị trí (GPS) trên máy | Bật dịch vụ Vị trí trong Cài đặt nhanh của Android, di chuyển ra khu vực thoáng hơn hoặc dùng nút **Mô phỏng** để kiểm thử trong nhà |
| Bấm `Dẫn đường GPS` hiện hộp thoại xin quyền | Lần đầu người dùng chưa cấp quyền vị trí | Chọn **Trong khi dùng ứng dụng** và cấp **Vị trí chính xác** |
| Bản đồ không tự chạy theo chấm xanh | Người dùng vừa chạm/kéo bản đồ bằng tay | Chạm vào biểu tượng tâm ngắm (**`MyLocation`**) ở thanh dưới cùng |
| Chậm nhẹ ~0,3–0,5 giây ở lần mở đầu tiên | Ứng dụng đang giải nén `offline_map/` (`3,4 MB`) vào bộ nhớ trong | Chỉ xảy ra đúng một lần đầu sau khi cài mới hoặc nâng cấp `bundle_version.txt`; các lần mở sau khởi động tức thì |

---

## 3. Tài liệu Kỹ thuật Chi tiết (Developer Docs)

### 3.1. Đặc tả định dạng đồ thị nhị phân `.navbin` (`NVGR` v1)

Tệp `.navbin` (little-endian) được thiết kế để nạp trực tiếp toàn bộ đồ thị vào mảng phẳng **CSR (Compressed Sparse Row)** chỉ với một lần cấp phát tuần tự, tránh hoàn toàn chi phí phân tích JSON hay con trỏ cấp phát rời rạc trên thiết bị di động.

#### Cấu trúc Header cố định `72 byte`

| Offset | Kích thước | Kiểu | Trường (`CsrGraph`) | Mô tả |
|---:|---:|---|---|---|
| `0` | `4 B` | `[u8; 4]` | `NAVBIN_MAGIC` | Hằng số nhận dạng `"NVGR"` |
| `4` | `4 B` | `u32` | `version` | Phiên bản định dạng (`1`) |
| `8` | `4 B` | `u32` | `flags` | Cờ đồ thị (`1<<0`: POI-54; `1<<1`: Street Graph) |
| `12` | `4 B` | `u32` | `node_count` | Tổng số nút (`13.174` cho đồ thị đường OSM) |
| `16` | `4 B` | `u32` | `edge_count` | Tổng số cạnh có hướng (`26.019`) |
| `20` | `4 B` | `u32` | `poi_count` | Số lượng địa điểm POI (`54`) |
| `24` | `4 B` | `u32` | `street_count` | Số lượng tên đường duy nhất (`262`) |
| `28` | `8 B` | `f64` | `max_abs_lat_rad` | Vĩ độ tuyệt đối lớn nhất (rad) để tính hệ số chiếu |
| `36` | `8 B` | `f64` | `dist_heuristic_scale` | Hệ số scale khả chấp cho trọng số độ dài |
| `44` | `8 B` | `f64` | `dur_heuristic_scale` | Hệ số scale khả chấp cho trọng số thời gian |
| `52` | `8 B` | `f64` | `hv_heuristic_scale` | Hệ số scale khả chấp cho trọng số Haversine |
| `60` | `8 B` | `f64` | `max_speed_dm_per_ds` | Vận tốc tối đa toàn đồ thị (decimet/decigiây) |
| `68` | `4 B` | `u32` | `crc32_ieee` | Tổng kiểm lỗi IEEE 802.3 CRC32 của toàn bộ payload |

#### Cấu trúc Payload theo thứ tự tuần tự

1. **Tọa độ nút (Fixed-point `i32`):** `lat_e7[N]`, `lon_e7[N]`, `snapped_lat_e7[N]`, `snapped_lon_e7[N]` (nhân `10^7` độ, độ phân giải ~`1,1 cm`, tiết kiệm 50% RAM so với `f64`).
2. **Đồ thị CSR chiều tiến:** `fwd_offsets[N+1]`, `fwd_targets[E]`, `fwd_dist_dm[E]` (đơn vị `decimet`), `fwd_dur_ds[E]` (đơn vị `decigiây`), `fwd_hv_dm[E]`, `fwd_name_id[E]`.
3. **Đồ thị CSR chiều ngược (`bwd_*`):** Không cần lưu trùng trên đĩa; được `CsrGraph::from_bytes` tái tạo tự động trong RAM lúc khởi chạy để phục vụ thuật toán **Bidirectional A\***.
4. **Bảng tên đường & Bản ghi POI:** Danh sách chuỗi UTF-8 tên đường, theo sau là `54` bản ghi `PoiRecord` gồm `node_idx`, `lat_e7`, `lon_e7`, `snap_distance_dm`, `id`, `name`, `short_name`, `category`, `category_vi`, và `search_key` (đã bỏ dấu tiếng Việt sẵn bởi `fold_vietnamese_ascii`).

### 3.2. Thiết kế thuật toán & Tối ưu hiệu năng lõi Rust (`nav-core`)

- **Zero-allocation khi truy vấn (`SearchScratch` & `BiSearchScratch`):** Mọi mảng `dist`, `parent`, `seen_epoch`, `settled_epoch`, và hàng đợi ưu tiên được cấp phát đúng một lần khi nạp engine (`EngineState`). Mỗi truy vấn mới chỉ tăng biến đếm `epoch += 1` nên có độ phức tạp khởi tạo `O(1)`, đạt **0 lần cấp phát heap** trong lúc tìm đường.
- **Pre-warmed Scratchpad trong JNI (`nav-android-jni`):** Ở phiên bản đầu, lần gọi `nativeRoutePois` đầu tiên mất `11.676 µs` do cấp phát mới scratchpad và lỗi trang RAM (page fault). Việc chuyển `Mutex<SearchScratch>` và `Mutex<BiSearchScratch>` vào `EngineState` và chạy làm nóng lúc `nativeLoadBytes` đã giảm độ trễ thực tế trên Android xuống còn **`399–769 µs`**.
- **Hàng đợi ưu tiên 4-ary Min-Heap (`heap.rs`):** Mỗi nút cha có 4 nút con giúp giảm chiều cao cây heap xuống một nửa so với binary heap, tăng tỷ lệ trúng cache L1/L2 khi xử lý 13 nghìn nút.
- **Heuristic Equirectangular khả chấp tuyệt đối:** Thay vì gọi `sin/cos/atan2` (Haversine) hàng nghìn lần trong vòng lặp, lõi dùng phép chiếu phẳng Equirectangular với hằng số `WGS84_MIN_RADIUS_M = 6.335.439,0 m` kết hợp `dist_heuristic_scale` do `nav-compiler` kiểm chứng chặt trên đồ thị. Nhờ vậy tránh được hiện tượng ước lượng quá `0,312 m` từng phát hiện khi dùng bán kính cầu trung bình `6.371.000 m`.
- **Bidirectional A\* nhất quán (Average Potential):** Dùng hàm thế trung bình $p_f(u) = \frac{h_f(u) - h_b(u)}{2}$ (và $p_b(u) = -p_f(u)$) bảo đảm trọng số rút gọn luôn không âm và điều kiện dừng $\min(\text{top}_f) + \min(\text{top}_b) \ge \mu + \text{const}$ hội tụ đúng tuyệt đối về giá trị tối ưu của Dijkstra.
- **Pipeline định vị thời gian thực (`spatial.rs`, `gps.rs`, `session.rs`):**
  - `SpatialGrid`: Chia lưới ô vuông `50 m × 50 m` (`CELL_SIZE_M = 50.0`) theo CSR; tìm tập đoạn đường ứng viên quanh vị trí GPS trong vài micro-giây.
  - `GpsFilter`: Làm mượt tọa độ theo trọng số thích nghi độ chính xác: `alpha = clamp(12.0 / clamp(accuracy_m, 3.0, 60.0), 0.25, 0.85)`; nâng `alpha >= 0.65` khi vận tốc `>= 4,0 m/s` để giảm độ trễ bám theo xe chạy nhanh; tự reset nếu mất tín hiệu quá `15.000 ms`.
  - `MapMatcher`: Chấm điểm từng cạnh ứng viên theo công thức `score = perp_dist_m + 0.35 * heading_err` (khi `speed >= 1,5 m/s` và có góc hướng hợp lệ), cộng ưu tiên `-10,0 m` nếu trùng cạnh trước đó hoặc nằm trên tuyến đường hiện hành để tránh nhảy sai sang hẻm cắt ngang.
  - `NavSession`: Kích hoạt cảnh báo lệch tuyến khi khoảng cách vuông góc vượt ngưỡng `max(30,0 m; 1,5 × accuracy_m)` và chỉ tái định tuyến (`reroute`) sau **2 nhịp liên tiếp** lệch tuyến (chống nhiễu tức thời). Đánh dấu tới đích khi quãng đường còn lại hoặc khoảng cách thẳng tới đích `<= 25 m`.

### 3.3. Kiến trúc bản đồ nền Vector Offline (`fetch_offline_map.py` & `OfflineMapInstaller.kt`)

1. **Phạm vi trích xuất:** Vùng bao phủ `10.845°–10.910° N`, `106.755°–106.835° E` ở các mức zoom `10..14`, gồm đúng `30` vector tile nén trong `lang_dai_hoc.mbtiles` (`1.464 KB`).
2. **Xử lý tương thích MapLibre Native:**
   - OpenFreeMap trả về MVT protobuf chưa nén (`1ae8`), nên `fetch_offline_map.py` tự động nén gzip (`\x1f\x8b`) cho từng tile trước khi ghi vào SQLite.
   - Đổi tọa độ hàng tile từ chuẩn web `XYZ` sang chuẩn **`TMS`** mà đặc tả MBTiles yêu cầu: `tms_y = (1 << z) - 1 - xyz_y`.
   - Loại bỏ các nguồn raster toàn cầu (`ne2_shaded` / `natural_earth`) khỏi style Liberty để tránh MapLibre chờ tải raster online.
   - Đóng gói `4` tệp sprite `ofm` và `18` tệp glyph PBF của 3 kiểu chữ `Noto Sans Regular`, `Noto Sans Bold`, `Noto Sans Italic` trên 6 dải Unicode (`0-255`, `256-511`, `512-767`, `768-1023`, `7680-7935`, `8192-8447`) nhằm hiển thị đầy đủ dấu tiếng Việt ngoại tuyến.
3. **Cài đặt lúc chạy (`OfflineMapInstaller.kt`):** Giải nén gói vào `context.filesDir/offline_map`, đối chiếu `bundle_version.txt`, và thay token `__OFFLINE_DIR__` trong `style_template.json` thành đường dẫn cục bộ `mbtiles:///` và `file:///` để sinh `style_local.json`.

### 3.4. Giao diện cầu nối JNI (`RustNavBridge.kt`) & C-FFI (`nav_ffi.h`)

#### Các hàm `external fun` JNI (`com.ktrqd.nav.RustNavBridge`)

| Hàm JNI | Tham số chính | Kiểu trả về | Chức năng |
|---|---|---|---|
| `nativeLoadBytes` | `data: ByteArray` | `Long` (`handle`) | Giải mã `.navbin`, dựng `SpatialGrid`, làm nóng scratchpad |
| `nativeGetStats` | `handle: Long` | `String?` (JSON) | Trả về `nodes`, `edges`, `pois`, `streets` |
| `nativeGetAllPois` | `handle: Long` | `String?` (GeoJSON) | Xuất GeoJSON 54 POI để đưa vào `GeoJsonSource` bản đồ |
| `nativeSearchPois` | `handle, query: String, limit: Int` | `String?` (JSON) | Tìm kiếm POI không dấu tiếng Việt |
| `nativeRoutePois` | `handle, startId, goalId, weightCode, algoCode` | `String?` (JSON) | Tìm tuyến giữa 2 POI (`weight`: `0/1/2`, `algo`: `0/1/2`) |
| `nativeCreateSession` | `handle, goalId: String, weightCode: Int` | `Long` (`session`) | Khởi tạo phiên dẫn đường `NavSession` |
| `nativePushGps` | `session, lat, lon, acc, speed, bearing, ts` | `String?` (JSON) | Cập nhật GPS, trả về `NavUpdate` (tọa độ snap, câu rẽ, reroute) |
| `nativeGetRouteGeoJson` | `session: Long` | `String?` (GeoJSON) | Lấy hình học tuyến hiện tại sau khi reroute |
| `nativeFreeSession` | `session: Long` | `Unit` | Giải phóng `SessionState` |
| `nativeFreeEngine` | `handle: Long` | `Unit` | Giải phóng `EngineState` |

> **Quy ước mã tham số:**
> - `weightCode`: `0` = `road_distance_m` (ngắn nhất), `1` = `road_duration_s` (nhanh nhất), `2` = `haversine_m`.
> - `algoCode`: `0` = `Dijkstra`, `1` = `A*`, `2` = `Bidirectional A*`.

#### Giao diện C-ABI chuẩn cho iOS & Cross-platform (`nav_ffi.h`)

- `nav_engine_load_file(path_utf8)` / `nav_engine_load_bytes(data, len)` / `nav_engine_free(handle)`
- `nav_engine_search_pois_json(handle, query_utf8, limit)`
- `nav_engine_route_pois_json(handle, start_poi_utf8, goal_poi_utf8, weight_code, algo_code)`
- `nav_session_create(handle, goal_poi_utf8, weight_code)`
- `nav_session_push_gps_json(session, lat, lon, accuracy_m, speed_mps, bearing_deg, timestamp_ms)`
- `nav_session_get_route_geojson(session)` / `nav_session_free(session)`
- `nav_string_free(ptr)` — *Bắt buộc gọi để giải phóng mọi chuỗi `char *` do thư viện cấp phát.*

### 3.5. Tầng thu nhận GPS Android (`LocationTracker.kt`)

`LocationTracker.kt` đăng ký đồng thời `FusedLocationProviderClient` (`PRIORITY_HIGH_ACCURACY`, chu kỳ `1.000 ms`, tối thiểu `500 ms`) và `LocationManager.GPS_PROVIDER`. Để tránh lỗi Emulator hoặc cache cũ của hệ thống đẩy tọa độ lỗi thời khiến tuyến đường bị nhảy khi vừa mở dẫn đường, bộ thu nhận kiểm tra độ tươi của `lastLocation` phải dưới `10.000 ms` (`(System.currentTimeMillis() - loc.time) < 10_000L`) và lọc bỏ mọi mẫu có dấu thời gian cũ hơn `lastDeliveredTimeMs`.

---

## 4. Kết quả Kiểm chứng & Đánh giá Hiệu năng (Benchmark)

### 4.1. Kiểm chứng độ chính xác tuyệt đối

- **Kiểm chứng Python (`compare_routing.py`):** Đối chiếu tất cả `2.862 × 3 = 8.586` cặp POI trên đồ thị nền: **`0` sai khác chi phí** giữa A\* và Dijkstra; A\* giảm số nút phải mở rộng lần lượt `-30,8%` (`road_distance_m`: `28,00` xuống `19,38`), `-17,5%` (`road_duration_s`: `28,00` xuống `23,10`) và `-58,6%` (`haversine_m`: `28,00` xuống `11,58`).
- **Đối chiếu chéo Rust vs Python:** So sánh `5.724` cặp POI giữa `nav-core` và `dijkstra_routing.py` cho kết quả **`mismatches = 0`**, sai số cực đại **`max_diff = 0,000000`**.
- **Kiểm thử tự động Rust (`cargo test --workspace --release`):** Tất cả bài test đơn vị và test FFI C-ABI đều đạt (`PASS`).

### 4.2. Benchmark Lõi Rust (`nav-bench`)

| Bộ dữ liệu | Tiêu chí | Thuật toán | Thời gian TB/truy vấn | Thông lượng | Heap alloc/query | Sai khác vs Dijkstra |
|---|---|---|---:|---:|---:|---:|
| **POI-54** (`54` nút, `378` cạnh, `8.586` cặp) | Tổng hợp | Dijk / A\* / Bi-A\* | `1,08 – 2,75 µs` | `> 360.000 q/s` | `0` | `0` |
| **OSM Roads** (`13.174` nút, `26.019` cạnh, `2.862` cặp) | `road_distance_m` | Dijkstra | `233,3 µs` | `4.286 q/s` | `0` | *(tham chiếu)* |
| **OSM Roads** (`2.862` cặp) | `road_distance_m` | A\* | `137,1 µs` | `7.294 q/s` | `0` | `0` |
| **OSM Roads** (`2.862` cặp) | `road_distance_m` | Bi-A\* | `152,0 µs` | `6.578 q/s` | `0` | `0` |
| **OSM Roads** (`2.862` cặp) | `road_duration_s` | Dijkstra | `264,6 µs` | `3.779 q/s` | `0` | *(tham chiếu)* |
| **OSM Roads** (`2.862` cặp) | `road_duration_s` | A\* | `251,4 µs` | `3.978 q/s` | `0` | `0` |
| **OSM Roads** (`2.862` cặp) | `road_duration_s` | Bi-A\* | `189,4 µs` | `5.279 q/s` | `0` | `0` |
| **GPS Replay + Reroute** (`Phúc Đạt → UIT`) | `road_distance_m` | Bi-A\* (`NavSession`) | `396,7 µs` lúc reroute | — | `0` | Về đích chuẩn |

### 4.3. Hiệu năng thực tế trên Android Emulator (Chế độ Máy bay)

Kiểm thử trực tiếp trên Android Emulator (`emulator-5554`, AVD `lang_dai_hoc_pixel`, API 34 `x86_64`, bật KVM và Chế độ Máy bay):

- **Tìm tuyến `Phúc Đạt Tower → UIT` (`5,22 km`, `169` nút đường):** **`769 µs`** (`< 0,8 ms`).
- **Tìm tuyến `Phúc Đạt Tower → HCMUT CS2` (`4,08 km`, `92` nút đường):** **`399 µs`** (`< 0,4 ms`).
- **Xử lý mỗi nhịp GPS & mô phỏng dẫn đường (`NavSession::push_gps_fix`):** **`33 – 55 µs`**.
- **Nhật ký hệ thống (`adb logcat`):** `0` lỗi mạng, `0` lỗi thiếu tile/glyph/sprite trong suốt quá trình thao tác ở Chế độ Máy bay.

---

## 5. Hướng dẫn Build, Kiểm thử & Mở rộng sang iOS

### 5.1. Yêu cầu môi trường phát triển

- **Hệ điều hành:** Ubuntu Linux `x86_64` (đã kiểm chứng).
- **Rust toolchain:** `rustc 1.99+` đã cài thêm target `aarch64-linux-android` và `x86_64-linux-android`.
- **Java JDK:** **JDK 21** (`/usr/lib/jvm/java-21-openjdk-amd64`) — cần xuất biến `JAVA_HOME` trỏ tới JDK 21 nếu máy cài sẵn JDK mới hơn để tương thích AGP `8.8.2` / Gradle `8.11.1`.
- **Android SDK & NDK:** Android SDK (`compileSdk 35`, `ANDROID_HOME=$HOME/Android/Sdk`), Android NDK `27.x` (`27.3.13750724`), Gradle `8.11.1`.
- **Python 3:** Dùng cho các script chuẩn bị dữ liệu OSM, MBTiles và đối chiếu định tuyến Python.

### 5.2. Quy trình biên dịch & kiểm thử từ đầu đến cuối

```bash
# 1. (Tuy chon) Tai du lieu duong pho OSM & bien dich do thi .navbin
python3 scripts/fetch_osm_roads.py
cd rust
cargo run --release -p nav-compiler -- \
  --mode roads --input ../data/osm_roads_lang_dai_hoc.json --output ../data/compiled/lang_dai_hoc_roads.navbin
cd ..

# 2. (Tuy chon) Tai lai goi ban do vector offline + font tieng Viet
python3 scripts/fetch_offline_map.py

# 3. Bien dich thu vien Rust JNI (.so) cho x86_64 & arm64-v8a
./scripts/build_android_rust.sh

# 4. Bien dich Android APK & cai dat len thiet bi / Emulator
export JAVA_HOME=/usr/lib/jvm/java-21-openjdk-amd64
cd mobile/android
~/.local/gradle-8.11.1/bin/gradle assembleDebug
adb install -r app/build/outputs/apk/debug/app-debug.apk
cd ../..

# 5. Chay kiem thu don vi, FFI & benchmark Rust
cd rust
cargo test --workspace --release
cargo run --release -p nav-bench -- \
  --poi ../data/compiled/lang_dai_hoc_poi54.navbin \
  --roads ../data/compiled/lang_dai_hoc_roads.navbin
```

> **Lưu ý khi giả lập GPS trên Android Emulator:** Lệnh `adb emu geo fix <lon> <lat>` nhận **kinh độ (`lon`) trước, vĩ độ (`lat`) sau**. Ví dụ để đặt vị trí tại Phúc Đạt Tower, chạy:
> `adb -s emulator-5554 emu geo fix 106.785631 10.891243`

### 5.3. Lộ trình mở rộng sang iOS (Phase 5)

Toàn bộ lõi định tuyến và dữ liệu bản đồ đã được thiết kế để tái sử dụng 100% cho iOS:
1. Chạy `./scripts/build_ios_rust.sh` trên máy macOS có Xcode (hoặc GitHub Actions `macos-latest`) để tạo **`mobile/ios/Frameworks/NavCore.xcframework`** (gồm `aarch64-apple-ios`, `aarch64-apple-ios-sim` và `x86_64-apple-ios`).
2. Liên kết `NavCore.xcframework` cùng header `rust/crates/nav-ffi/include/nav_ffi.h` vào dự án SwiftUI.
3. Nhúng nguyên vẹn `lang_dai_hoc_roads.navbin` và thư mục `offline_map/` (`lang_dai_hoc.mbtiles`, glyphs, sprites) vào App Bundle iOS.
4. Kết nối **`MapLibre Native iOS`** để hiển thị bản đồ offline và **`CLLocationManager`** (`kCLLocationAccuracyBestForNavigation`) truyền GPS sang hàm `nav_session_push_gps_json`.

---

## 6. Phụ lục A: Danh sách đầy đủ 54 địa điểm (POI)

| STT | ID | Tên ngắn | Nhóm địa điểm | Tọa độ (Lat, Lon) |
|---:|---|---|---|---|
| 1 | `phuc_dat_tower` | Phúc Đạt Tower | Chung cư / Địa điểm cá nhân | `10.891243, 106.785631` |
| 2 | `cho_dong_hoa` | Chợ Đông Hòa | Chợ, siêu thị & mua sắm | `10.890277, 106.785820` |
| 3 | `coopxtra_linh_trung` | Co.opXtra Linh Trung | Chợ, siêu thị & mua sắm | `10.868106, 106.776215` |
| 4 | `go_di_an` | GO! Dĩ An | Chợ, siêu thị & mua sắm | `10.889435, 106.775827` |
| 5 | `sieu_thi_621` | Siêu thị 621 | Chợ, siêu thị & mua sắm | `10.873814, 106.808065` |
| 6 | `ben_xe_mien_dong_moi` | Bến xe Miền Đông Mới | Giao thông công cộng / Bến xe | `10.879879, 106.816212` |
| 7 | `ben_xe_buyt_khu_a` | Bến xe buýt Khu A | Giao thông công cộng / Bến xe | `10.874465, 106.807628` |
| 8 | `ben_xe_buyt_khu_b` | Bến xe buýt Khu B | Giao thông công cộng / Bến xe | `10.884183, 106.778731` |
| 9 | `ga_metro_dhqg` | Ga ĐHQG | Giao thông công cộng / Bến xe | `10.866301, 106.801181` |
| 10 | `ktx_co_may` | KTX Cỏ May | Ký túc xá | `10.870067, 106.790157` |
| 11 | `ktx_khu_a` | KTX Khu A | Ký túc xá | `10.878571, 106.807787` |
| 12 | `ktx_khu_b` | KTX Khu B | Ký túc xá | `10.883963, 106.780957` |
| 13 | `bobapop_lang_dai_hoc` | BoBaPop | Quán cà phê & trà sữa nổi bật | `10.874759, 106.799405` |
| 14 | `dormitory_coffee` | Dormitory Coffee | Quán cà phê & trà sữa nổi bật | `10.874323, 106.799409` |
| 15 | `highlands_go_di_an` | Highlands GO! Dĩ An | Quán cà phê & trà sữa nổi bật | `10.889119, 106.775891` |
| 16 | `highlands_linh_trung` | Highlands Linh Trung | Quán cà phê & trà sữa nổi bật | `10.868450, 106.776082` |
| 17 | `jiangnam_coffee` | Jiangnam Coffee | Quán cà phê & trà sữa nổi bật | `10.886052, 106.781932` |
| 18 | `kophin_coffee` | Kôphin Coffee | Quán cà phê & trà sữa nổi bật | `10.885579, 106.782574` |
| 19 | `six_coffee` | Six Coffee | Quán cà phê & trà sữa nổi bật | `10.885079, 106.782815` |
| 20 | `student_station_coffee` | Student Station | Quán cà phê & trà sữa nổi bật | `10.874938, 106.799470` |
| 21 | `bun_dau_ganh_cn2` | Bún đậu Gánh CN2 | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.884435, 106.783224` |
| 22 | `bun_dau_thang_bom_3` | Bún đậu Thằng Bờm 3 | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.886226, 106.781275` |
| 23 | `bun_dau_thi_no_cs5` | Bún đậu Thị Nở | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.885409, 106.782460` |
| 24 | `com_chay_8k` | Cơm Chay 8k | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.872518, 106.804079` |
| 25 | `jollibee_go_di_an` | Jollibee GO! Dĩ An | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.889349, 106.775443` |
| 26 | `kfc_go_di_an` | KFC GO! Dĩ An | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.889782, 106.775817` |
| 27 | `king_bbq_go_di_an` | King BBQ GO! Dĩ An | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.889513, 106.775580` |
| 28 | `mi_cay_naga` | Mì Cay Naga | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.874946, 106.798869` |
| 29 | `spicy_box_go_di_an` | Spicy Box GO! Dĩ An | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.889143, 106.775632` |
| 30 | `tiem_lau_nha_boi` | Tiệm lẩu nhà Bối | Quán ăn nổi tiếng & chuỗi ẩm thực | `10.875078, 106.778217` |
| 31 | `dhannd` | ĐH An ninh | Trường đại học lân cận trong/giáp Làng Đại học | `10.872518, 106.805097` |
| 32 | `hcmuaf` | ĐH Nông Lâm | Trường đại học lân cận trong/giáp Làng Đại học | `10.872571, 106.789332` |
| 33 | `ush` | ĐH TDTT | Trường đại học lân cận trong/giáp Làng Đại học | `10.872005, 106.795750` |
| 34 | `hcmiu` | HCMIU | Trường đại học thành viên ĐHQG-HCM | `10.877671, 106.801378` |
| 35 | `hcmus_cs2` | HCMUS CS2 | Trường đại học thành viên ĐHQG-HCM | `10.876093, 106.796887` |
| 36 | `hcmussh_cs2` | HCMUSSH CS2 | Trường đại học thành viên ĐHQG-HCM | `10.870580, 106.800146` |
| 37 | `hcmut_cs2` | HCMUT CS2 | Trường đại học thành viên ĐHQG-HCM | `10.880265, 106.805490` |
| 38 | `uel` | UEL | Trường đại học thành viên ĐHQG-HCM | `10.871179, 106.778526` |
| 39 | `uhs` | UHS | Trường đại học thành viên ĐHQG-HCM | `10.888546, 106.797679` |
| 40 | `uit` | UIT | Trường đại học thành viên ĐHQG-HCM | `10.870015, 106.803333` |
| 41 | `bv_hoan_my_thu_duc` | BV Hoàn Mỹ Thủ Đức | Y tế / Bệnh viện | `10.887712, 106.773754` |
| 42 | `bv_ung_buou_cs2` | BV Ung bướu CS2 | Y tế / Bệnh viện | `10.870252, 106.809370` |
| 43 | `ier` | IER | Đơn vị & công trình ĐHQG-HCM | `10.878871, 106.786927` |
| 44 | `itp` | ITP | Đơn vị & công trình ĐHQG-HCM | `10.868122, 106.794127` |
| 45 | `nha_van_hoa_sinh_vien` | NVHSV | Đơn vị & công trình ĐHQG-HCM | `10.875148, 106.800716` |
| 46 | `nha_dieu_hanh_dhqg` | Nhà Điều hành | Đơn vị & công trình ĐHQG-HCM | `10.868956, 106.796229` |
| 47 | `ptnk_cs2` | PTNK CS2 | Đơn vị & công trình ĐHQG-HCM | `10.878021, 106.799156` |
| 48 | `tt_gdqp_an` | TT GDQP-AN | Đơn vị & công trình ĐHQG-HCM | `10.889765, 106.801655` |
| 49 | `tt_tdtt_dhqg` | TT TDTT | Đơn vị & công trình ĐHQG-HCM | `10.882415, 106.810844` |
| 50 | `thu_vien_trung_tam` | Thư viện Trung tâm | Đơn vị & công trình ĐHQG-HCM | `10.869777, 106.796209` |
| 51 | `cinestar_sinh_vien` | Cinestar NVHSV | Địa điểm nổi bật & giải trí | `10.875382, 106.800706` |
| 52 | `doc_shakespeare` | Dốc Shakespeare | Địa điểm nổi bật & giải trí | `10.879755, 106.797814` |
| 53 | `galaxy_linh_trung` | Galaxy Linh Trung | Địa điểm nổi bật & giải trí | `10.867819, 106.776564` |
| 54 | `ho_da_01` | Hồ Đá | Địa điểm nổi bật & giải trí | `10.883171, 106.794504` |
