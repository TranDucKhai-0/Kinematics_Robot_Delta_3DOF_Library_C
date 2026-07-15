# Kinematics_Robot_Delta_3DOF_Library_C

========================================================================
             HƯỚNG DẪN CẤU HÌNH LOẠI CÁNH TAY QUA CỜ BIÊN DỊCH
========================================================================

Thư viện Kinematics Delta Robot 3-DOF hỗ trợ cấu hình loại cánh tay của robot
tại thời điểm biên dịch (Compile-time) bằng cách sử dụng các cờ biên dịch (compiler flags). 
Điều này giúp tối ưu hóa dung lượng bộ nhớ chương trình bằng cách chỉ biên dịch phần logic cần thiết.

1. CÁC CỜ BIÊN DỊCH HỖ TRỢ
------------------------------------------------------------------------
- KINEMATICS_ARM_DOWN : Cấu hình robot Delta hướng xuống (mặc định nếu không chỉ định).
- KINEMATICS_ARM_UP   : Cấu hình robot Delta hướng lên.

* Lưu ý: Không định nghĩa đồng thời cả 2 cờ biên dịch trên.


2. HƯỚNG DẪN CẤU HÌNH TRÊN CÁC TRÌNH BIÊN DỊCH / IDE
------------------------------------------------------------------------

A. Trình biên dịch GCC (Command Line / Makefile)
Thêm tham số `-D<TÊN_CỜ>` vào lệnh biên dịch.

Ví dụ biên dịch cho robot hướng lên (UP):
$ gcc -DKINEMATICS_ARM_UP -Iinclude -c src/kinematics_core.c -o kinematics_core.o

Ví dụ biên dịch cho robot hướng xuống (DOWN):
$ gcc -DKINEMATICS_ARM_DOWN -Iinclude -c src/kinematics_core.c -o kinematics_core.o


B. CMake (CMakeLists.txt)
Thêm cấu hình định nghĩa biên dịch vào target của bạn thông qua lệnh `target_compile_definitions`:

add_library(kinematics_delta src/kinematics_core.c src/kinematics_interface.c)
# Chọn loại cánh tay hướng lên:
target_compile_definitions(kinematics_delta PRIVATE KINEMATICS_ARM_UP)


C. PlatformIO (platformio.ini)
Thêm cờ biên dịch vào cấu hình `build_flags`:

[env:my_board]
platform = ststm32
board = bluepill_f103c8
framework = arduino
build_flags = 
    -DKINEMATICS_ARM_UP


D. Arduino IDE
Do Arduino IDE không hỗ trợ chỉnh sửa cờ biên dịch trực tiếp một cách dễ dàng, bạn có thể tạo một file cấu hình trung gian `kinematics_config.h` ở dự án của bạn và viết:

#define KINEMATICS_ARM_UP // Hoặc KINEMATICS_ARM_DOWN

Và include file này trước khi include thư viện chính trong file .ino của bạn:
#include "kinematics_config.h"
#include "kinematics_library.h"


3. VÍ DỤ SỬ DỤNG TRONG CODE
------------------------------------------------------------------------
Sau khi cấu hình cờ biên dịch phù hợp, bạn chỉ cần khởi tạo robot như bình thường mà không cần truyền loại cánh tay lúc chạy:

#include "kinematics_library.h"

int main() {
    // Khởi tạo các tham số cơ bản cho Robot Delta 3DOF
    kinematics_robot_object_t robot = Kinemactics_Robot_Init_Parameter(
        30.0f,  // A
        100.0f, // RF
        200.0f, // RE
        150.0f, // R_WORKSPACE
        50.0f,  // Z_WORKSPACE_MAX
        -150.0f // Z_WORKSPACE_MIN
    );

    // Thư viện tự động tính toán Động học Thuận/Nghịch dựa theo cờ biên dịch đã chọn.
    return 0;
}