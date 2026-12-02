========================================================================
         THƯ VIỆN ĐỘNG HỌC ROBOT DELTA 3-DOF (NGÔN NGỮ C)
========================================================================

Thư viện C99 tinh gọn, không cấp phát động (`malloc`), không biến trạng
thái toàn cục, cung cấp Động học Thuận (Forward Kinematics - FK) và Động
học Nghịch (Inverse Kinematics - IK) cho Robot Delta 3 bậc tự do (3-DOF).
Phù hợp cho cả hệ thống nhúng (STM32, Arduino, ESP32) lẫn máy tính (PC).

------------------------------------------------------------------------
1. CẤU TRÚC THƯ MỤC DỰ ÁN
------------------------------------------------------------------------
- include/
  └── kinematics_delta_3dof.h  : Header công khai của thư viện.
- src/
  ├── kinematics_core.c        : Triển khai thuật toán FK và IK.
  └── kinematics_math.h        : Các hàm/macro toán học nội bộ.
- examples/
  └── main.c                   : Chương trình mẫu gọi IK -> FK.
- tests/
  └── test_kinematics.c        : Bộ unit test C kiểm tra API & độ chính xác.
- tools/
  └── scan_workspace.py        : Script Python quét và vẽ vùng làm việc 3D.
- CMakeLists.txt               : Cấu hình build CMake chuẩn.

------------------------------------------------------------------------
2. CỜ BIÊN DỊCH TÙY CHỌN (COMPILE-TIME FLAGS)
------------------------------------------------------------------------
- Mặc định: thư viện dùng `float` (`kinematics_float_t = float`), tối ưu
  cho MCU có FPU đơn (sai số khép vòng IK -> FK cỡ `1e-5` ~ `1e-4` mm).
- `KINEMATICS_USE_DOUBLE`: định nghĩa cờ này khi muốn tính bằng `double`
  (`kinematics_float_t = double`, sai số khép vòng cỡ `1e-13` mm).

* Lưu ý: Cờ `KINEMATICS_USE_DOUBLE` phải được định nghĩa **đồng nhất**
cho cả file nguồn thư viện (`src/kinematics_core.c`) và mã nguồn gọi
thư viện để khớp kiểu `kinematics_float_t`.

------------------------------------------------------------------------
3. LƯU Ý HÌNH HỌC
------------------------------------------------------------------------
- Tham số hình học yêu cầu: `A >= 0`, `B >= 0`, `RF > 0`, `RE > 0`, `A >= B`.
  Trong đó `A` là bán kính từ tâm đế tĩnh tới khớp xoay chủ động, `B` là
  bán kính từ tâm đế động tới khớp cầu thụ động.
- Hàm FK hiện đang tối ưu cho cấu hình `A = B` và chọn nghiệm thấp hơn
  (cấu hình Delta hướng xuống). Khi góc khớp dương quá lớn (`θ` > ~45–60°),
  vùng gần mặt phẳng trên có thể xuất hiện nghiệm đối xứng.

------------------------------------------------------------------------
4. HƯỚNG DẪN BIÊN DỊCH VÀ TÍCH HỢP
------------------------------------------------------------------------

A. Biên dịch thủ công bằng GCC (Linux / macOS / MinGW):
------------------------------------------------------------------------
- Chế độ `float` (mặc định):
$ gcc -std=c99 -O2 -Iinclude src/kinematics_core.c examples/main.c -lm -o main_demo
$ ./main_demo

- Chế độ `double`:
$ gcc -std=c99 -O2 -DKINEMATICS_USE_DOUBLE -Iinclude src/kinematics_core.c examples/main.c -lm -o main_demo_double
$ ./main_demo_double

B. Chạy Unit Test bằng GCC:
------------------------------------------------------------------------
$ gcc -std=c99 -O2 -Wall -Wextra -Iinclude src/kinematics_core.c tests/test_kinematics.c -lm -o test_f && ./test_f
$ gcc -std=c99 -O2 -Wall -Wextra -DKINEMATICS_USE_DOUBLE -Iinclude src/kinematics_core.c tests/test_kinematics.c -lm -o test_d && ./test_d

C. Tích hợp bằng CMake:
------------------------------------------------------------------------
$ cmake -B build -DKINEMATICS_USE_DOUBLE=OFF
$ cmake --build build
$ ctest --test-dir build --output-on-failure

D. Tích hợp làm Git Submodule:
------------------------------------------------------------------------
git submodule add https://github.com/TranDucKhai-0/Kinematics_Robot_Delta_3DOF_Library_C extern/kinematics_delta

Trong `CMakeLists.txt` dự án cha:
add_subdirectory(extern/kinematics_delta)
target_link_libraries(<target_cua_ban> PRIVATE kinematics_delta)

E. Quét và trực quan hóa vùng làm việc (Python):
------------------------------------------------------------------------
$ python3 tools/scan_workspace.py --theta-min -80 --theta-max 45 --tol 1e-3
$ python3 tools/scan_workspace.py --double --theta-min -80 --theta-max 45

------------------------------------------------------------------------
5. MÔ TẢ API CHÍNH
------------------------------------------------------------------------
Kiểu dữ liệu:
- `kinematics_float_t`: `float` (mặc định) hoặc `double` (khi bật `KINEMATICS_USE_DOUBLE`).
- `kinematics_error_code_t`: `KINEMATICS_ERROR_NONE (0)`, `KINEMATICS_ERROR_INVALID_ARGUMENTS`,
  `KINEMATICS_ERROR_OUT_OF_WORKSPACE`, `KINEMATICS_ERROR_DIVIDE_BY_ZERO`, `KINEMATICS_ERROR_UNKNOWN`.

1. Động học Nghịch (Tọa độ 3D -> 3 Góc khớp [độ]):
---------------------------------------------------
kinematics_error_code_t kinematics_delta_3dof_inverse_kinematics(
    const kinematics_float_t *A,
    const kinematics_float_t *B,
    const kinematics_float_t *RF,
    const kinematics_float_t *RE,
    const kinematics_float_t *x,
    const kinematics_float_t *y,
    const kinematics_float_t *z,
    kinematics_float_t *theta1,
    kinematics_float_t *theta2,
    kinematics_float_t *theta3
);

2. Động học Thuận (3 Góc khớp [độ] -> Tọa độ 3D):
---------------------------------------------------
kinematics_error_code_t kinematics_delta_3dof_forward_kinematics(
    const kinematics_float_t *A,
    const kinematics_float_t *B,
    const kinematics_float_t *RF,
    const kinematics_float_t *RE,
    const kinematics_float_t *theta1,
    const kinematics_float_t *theta2,
    const kinematics_float_t *theta3,
    kinematics_float_t *x,
    kinematics_float_t *y,
    kinematics_float_t *z
);

3. Tài liệu tham khảo:
---------------------------------------------------
Chi tiết cơ sở toán học xem tại Chương 2 của tài liệu:
`docs/Final_Trần Đức Khải_Nghiên Cứu Và Thiết Kế Robot Song Song Delta 3DOF.pdf`.

------------------------------------------------------------------------
6. BẢN QUYỀN VÀ GIẤY PHÉP (LICENSE)
------------------------------------------------------------------------
Dự án được phát hành theo giấy phép MIT License. Xem chi tiết tại tệp [LICENSE](LICENSE).
