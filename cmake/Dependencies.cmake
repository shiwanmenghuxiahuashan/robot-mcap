include(FetchContent)

# 上游 MCAP 依赖的唯一入口。构建期从 GitHub 拉取固定提交，只暴露头文件 include 路径，
# 不生成上游 target；实现由 src/mcap/mcap_vendor.cpp 定义 MCAP_IMPLEMENTATION 后编入。
# 所有代码统一通过 robot_mcap_upstream 使用它。
#
# 离线/内网构建：-DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=<checkout> 会让 FetchContent
# 跳过下载，但 checkout 必须是下面这个提交，否则实际头文件版本和预期不一致。
FetchContent_Declare(foxglove_mcap
  GIT_REPOSITORY https://github.com/foxglove/mcap.git
  # Foxglove MCAP C++ v2.2.0 对应的提交。用提交号而不是可移动的 tag 名，保证可复现。
  GIT_TAG 9b4d3e36c7f7742541df33e0cff35c95de6af2a1
  # 上游用 Git LFS 保存 *.mcap 等测试资产；禁用 LFS 过滤器后，没装 git-lfs 也能 checkout，
  # 也不会拉取构建用不到的大文件。
  GIT_CONFIG filter.lfs.process= filter.lfs.smudge= filter.lfs.required=false
  # 指向真正被 include 的目录；该版本上游没有 CMakeLists，MakeAvailable 只完成下载。
  SOURCE_SUBDIR cpp/mcap/include
)
FetchContent_MakeAvailable(foxglove_mcap)

# 把上游头文件包装成接口目标，供静态库、benchmark 和测试统一链接。
add_library(robot_mcap_upstream INTERFACE)
# SYSTEM：上游头文件按第三方系统头处理，编译器的 -W 警告不会落到这些头文件上。
target_include_directories(robot_mcap_upstream SYSTEM INTERFACE
  "${foxglove_mcap_SOURCE_DIR}/cpp/mcap/include"
)
# 核心只写未压缩 chunk（session-v1 契约第 2 节）。这两个宏在编译期移除 LZ4/ZSTD 的
# 读写实现，因此无需链接压缩库；要读取压缩文件，必须同时提供对应库并删掉相应宏。
target_compile_definitions(robot_mcap_upstream INTERFACE
  MCAP_COMPRESSION_NO_LZ4 MCAP_COMPRESSION_NO_ZSTD
)
