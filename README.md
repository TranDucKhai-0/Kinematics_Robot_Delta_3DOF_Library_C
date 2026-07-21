========================================================================
         THƯ VIỆN ĐỘNG HỌC ROBOT DELTA 3-DOF (NGÔN NGỮ C)
========================================================================

Thư viện C tinh gọn này cung cấp các tính toán Động học Thuận (Forward Kinematics - FK) và Động học Nghịch (Inverse Kinematics - IK) cho dòng Robot Delta 3 bậc tự do (3-DOF). Thư viện được tối ưu hóa hiệu suất, an toàn và phù hợp cho cả hệ thống nhúng (STM32, Arduino, ESP32) lẫn máy tính (PC).

------------------------------------------------------------------------
1. CẤU TRÚC THƯ MỤC DỰ ÁN
------------------------------------------------------------------------
- include/              : Thư mục chứa tệp header công khai.
  └── kinematics_library.h : Header chính cần khai báo trong code của bạn.
- src/                  : Thư mục chứa mã nguồn triển khai lõi.
  ├── include/
  │   └── kinematics_API_private.h : Các khai báo hàm nội bộ của thư viện.
  ├── kinematics_core.c        : Các phương trình thuật toán FK/IK cốt lõi.
  └── kinematics_interface.c   : Giao diện kiểm tra vùng làm việc và tham số.
- examples/             : Thư mục chứa các chương trình mẫu.
  └── main.c            : Mã nguồn ví dụ khởi tạo và gọi thuật toán.
- CMakeLists.txt        : Tệp cấu hình CMake chuẩn hóa build tự động.

------------------------------------------------------------------------
2. CÁC CỜ BIÊN DỊCH HỖ TRỢ (COMPILE-TIME FLAGS)
------------------------------------------------------------------------
Bạn có thể chỉ định loại cấu hình cánh tay robot tại thời điểm biên dịch để tối ưu hóa bộ nhớ:
- KINEMATICS_ARM_DOWN : Cánh tay robot hướng xuống dưới (Mặc định).
- KINEMATICS_ARM_UP   : Cánh tay robot hướng ngược lên trên.

* Lưu ý: Không định nghĩa đồng thời cả hai cờ trên, trình biên dịch sẽ báo lỗi.

------------------------------------------------------------------------
3. LƯU Ý HÌNH HỌC VỀ THAM SỐ A
------------------------------------------------------------------------
Trong thuật toán hình học của thư viện này:
- Tham số A đại diện cho khoảng cách từ tâm hệ trục tọa độ nền (Base) đến khớp xoay trên (RF).
- Hay chính xác hơn khoảng cách từ tâm hệ trục tọa độ nền (Base) đến khớp xoay trên (RF) = khoảng cách từ tâm hệ trục tọa độ điểm cuối (End) đến khớp xoay dưới (Re)
- Thiết kế hình học trong lõi tính toán mặc định coi độ lệch tịnh tiến hình học khâu chấp hành cuối được bù trừ đồng dạng theo tham số A này. Người dùng cần lưu ý tính toán bù trừ cơ học thực tế tương ứng (Xem chi tiết triển khai toán học trong `src/kinematics_core.c`).

------------------------------------------------------------------------
4. HƯỚNG DẪN TÍCH HỢP VÀ BIÊN DỊCH
------------------------------------------------------------------------

A. Biên dịch thủ công bằng lệnh GCC (Linux / macOS / MinGW):
------------------------------------------------------------------------
Để biên dịch chương trình ví dụ `examples/main.c` cùng thư viện:

$ gcc -Iinclude -Isrc/include src/kinematics_core.c src/kinematics_interface.c examples/main.c -lm -o main_demo

Sau đó chạy chương trình:
$ ./main_demo

B. Tích hợp bằng CMake:
------------------------------------------------------------------------
Thêm thư viện vào `CMakeLists.txt` dự án của bạn:

add_library(kinematics_delta src/kinematics_core.c src/kinematics_interface.c)
target_include_directories(kinematics_delta PUBLIC include)
# Chọn loại cánh tay hướng xuống (Down)
target_compile_definitions(kinematics_delta PRIVATE KINEMATICS_ARM_DOWN)

C. Tích hợp làm Git Submodule cho dự án:
------------------------------------------------------------------------
1. Thêm thư viện này vào dự án cha dưới dạng Git Submodule:
git submodule add https://github.com/TranDucKhai-0/Kinematics_Robot_Delta_3DOF_Library_C extern/kinematics_delta

2. Khai báo liên kết trong `CMakeLists.txt` của dự án cha:
# Khai báo thư mục con của thư viện
add_subdirectory(extern/kinematics_delta)
# Liên kết thư viện vào mục tiêu (target) dự án cha của bạn (thay <target_cua_ban> bằng tên ứng dụng của bạn)
target_link_libraries(<target_cua_ban> PRIVATE kinematics_delta)

------------------------------------------------------------------------
5. MÔ TẢ CÁC HÀM API CHÍNH
------------------------------------------------------------------------

1. Khởi tạo tham số cơ học của Robot:
------------------------------------
int Kinematics_Robot_Init(
    kinematics_robot_object_t *robot, 
    float A, float RF, float RE, 
    float R_WORKSPACE, float Z_WORKSPACE_MAX, float Z_WORKSPACE_MIN
);
- Trả về 0 nếu thành công.
- Trả về mã lỗi âm nếu tham số đầu vào không hợp lệ hoặc chứa NaN.

2. Tính toán Động học Nghịch (Tọa độ 3D -> 3 Góc khớp):
------------------------------------------------------
kinematics_error_code_t Kinematics_Call_Inverse(
    const kinematics_robot_object_t *self, 
    const kinematics_point_t *p_point_target, 
    kinematics_theta_t *p_theta_target
);
- Trả về KINEMATICS_ERROR_NONE (0) nếu thành công và điểm nằm trong tầm hoạt động.

3. Tính toán Động học Thuận (3 Góc khớp -> Tọa độ 3D):
------------------------------------------------------
kinematics_error_code_t Kinematics_Call_Forward(
    const kinematics_robot_object_t *self, 
    const kinematics_theta_t *p_theta_target, 
    kinematics_point_t *p_point_target
);
- Trả về KINEMATICS_ERROR_NONE (0) nếu thành công.

4. Nguyên lý hoạt động
------------------------------------------------------
Bạn có thể đọc nguyên lý hoạt động của các hàm động học chi tiết hơn ở Chương 2 docs/Final_Trần Đức Khải_Nghiên Cứu Và Thiết Kế Robot Song Song Delta 3DOF.pdf

------------------------------------------------------------------------
6. BẢN QUYỀN VÀ GIẤY PHÉP (LICENSE)
------------------------------------------------------------------------
Dự án được phát hành theo giấy phép **MIT License**. Bạn có quyền sử dụng, sửa đổi và phân phối thư viện này miễn phí, kể cả trong các ứng dụng thương mại, với điều kiện đính kèm thông tin bản quyền gốc. Xem chi tiết tại tệp [LICENSE](LICENSE).
