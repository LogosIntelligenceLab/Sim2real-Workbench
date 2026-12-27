# Unitree SDK2 C++ dependency

For new installations use the [official SDK2 revision](https://github.com/unitreerobotics/unitree_sdk2/tree/66cc92816dd4af720e35b75f7dbd5be35381b68b).
Both architecture archives and all four bundled DDS libraries match the
recorded SHA-256 values. The original distribution did not identify a
revision. Its CMake options and G1 locomotion headers differ slightly.

Obtain the C++ SDK2 source distribution from Unitree (see the
[Unitree developer portal](https://support.unitree.com/home/zh/developer)).
Keep its CMake project, headers, architecture libraries and bundled DDS
distribution together. See the [package instructions](../../README.md)
for the expected layout, configuration and verification commands.

[SHA256SUMS](SHA256SUMS) records the verified SDK2 archives and DDS runtime
libraries for aarch64 and x86_64. The SDK, DDS binaries and headers are
external dependencies. The original [license](LICENSE) and [dependency
notices](licenses/) are preserved here.
