# miniMap — Rust Routing & Maximum-Flow Engine + KTRQD Project

Dự án cài đặt lõi thuật toán **Tìm đường đi ngắn nhất** (**Dijkstra**, cùng đối chứng $A^*$, $A^*$ hai chiều, Bellman--Ford, BFS) và **Luồng cực đại -- Lát cắt cực tiểu** (**Ford--Fulkerson**, cùng đối chứng Edmonds--Karp, Dinic) hoàn toàn bằng **Rust** (không phụ thuộc crate ngoài), kèm bộ thực nghiệm đánh giá hiệu năng trong kỹ thuật **Điện tử -- Viễn thông** và mạng đường phố thực tế khu vực **Làng Đại học ĐHQG-HCM**.

## Cấu trúc thư mục chính

- `rust/crates/nav-core/`: Lõi thuật toán thuần Rust (`heap.rs`, `graph.rs`, `routing.rs`, `network_flow.rs`, `algo_demo.rs`, `spatial.rs`, `gps.rs`, `session.rs`).
- `rust/crates/nav-bench/`: Bộ kiểm chứng bất biến toán học (`0` cấp phát heap động mỗi truy vấn CSR, `120` đồ thị ngẫu nhiên, benchmark Viễn thông `telecom_bench`, benchmark OSM `nav-bench`).
- `rust/crates/nav-ffi/` & `rust/crates/nav-android-jni/`: Giao diện C-ABI và JNI cho công cụ trực quan hóa kiểm thử.
- `desktop/linux/`: Ứng dụng demo trực quan hóa đồ thị và bản đồ thực địa trên Linux Desktop (GTK4/Cairo).
- `mobile/android/`: Ứng dụng dẫn đường ngoại tuyến Android (Offline MBTiles + JNI).
- `data/`: Đồ thị biên dịch `.navbin` và dữ liệu tọa độ/đường phố Làng Đại học ĐHQG-HCM.
- `report/`: Mã nguồn LaTeX (`main.tex`, `hcmut.sty`, `Sections/*.tex`, `data/*.csv`) và báo cáo PDF hoàn chỉnh (`main.pdf`) môn **Kỹ thuật Ra Quyết Định (HCMUT)**.

## Kiểm thử và Chạy benchmark bằng Rust

```bash
# 1. Chạy toàn bộ unit tests và kiểm chứng chéo 120 đồ thị ngẫu nhiên
cargo test --workspace --release --manifest-path rust/Cargo.toml

# 2. Chạy bộ thực nghiệm Kỹ thuật & Điện tử - Viễn thông
cargo run --release --bin telecom_bench --manifest-path rust/Cargo.toml

# 3. Chạy kiểm chứng mạng đường phố thực Làng Đại học (13.174 nút / 26.019 cạnh)
cargo run --release --bin nav-bench --manifest-path rust/Cargo.toml \
  -- --poi54 data/compiled/lang_dai_hoc_poi54.navbin \
     --roads data/compiled/lang_dai_hoc_roads.navbin
```

## Biên dịch báo cáo LaTeX

```bash
cd report && pdflatex main.tex && pdflatex main.tex && pdflatex main.tex
```
