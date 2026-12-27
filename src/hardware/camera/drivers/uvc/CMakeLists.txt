add_library(camera_uvc MODULE driver.cpp)
robot_camera_register_driver(uvc camera_uvc)
target_link_libraries(camera_uvc PRIVATE udev opencv_imgproc)
target_compile_options(camera_uvc PRIVATE -Wall -Wextra)
