# 独立控制台测试程序（不需要摄像头/图片，程序化生成测试图）
add_executable(visionplugin_test test_main.cpp)
target_link_libraries(visionplugin_test PRIVATE visioncore)

# 纯算法自检（不依赖 Qt，可在任何有 g++ 的环境跑）
add_executable(vision_math_selftest test_cal_math_noprobe.cpp)
