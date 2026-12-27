# ONNX Runtime 1.23.2

The headers in `include/` are the unmodified C and C++ API headers from
`https://github.com/microsoft/onnxruntime/tree/v1.23.2/include/onnxruntime/core/session`.
`LICENSE` is the corresponding upstream MIT license.

Linux builds link directly to libonnxruntime.so.1.23.2 from the pinned
Python 3.10 wheel. CMake verifies the following SHA-256 digests before
installing the shared library in the local ROS prefix.

| Architecture | SHA-256 |
| --- | --- |
| aarch64 | ab8c4363e06ac80b3d1279ea55ebea44e906c5b131ba783ff684a067540c0e94 |
| x86_64 | 718c3fb0785d5ea06061b92c32ce4ad35be1bd4c71ae6192efe06f1ab21f0f8a |
