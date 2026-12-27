# BrainCo Stark SDK 2.0.5

The original distribution did not include a standalone license or notice.
Obtain the appropriate SDK separately from the source listed in
[manifest.yaml](manifest.yaml). Keep the extracted files outside the checkout.
Set `BRAINCO_SDK_ROOT` to a directory with this layout on the target machine:

```
include/stark-sdk.h
linux-aarch64/libbc_stark_sdk.so   # ARM64
linux-x86_64/libbc_stark_sdk.so    # x86_64
```

Only the matching library is required. CMake verifies the pinned header and
library hashes, and sets the installed plugin's search path to the external
library directory. Keep it available at runtime. On a previously configured
workspace pass `-DBUILD_REVO2=ON -DBRAINCO_SDK_ROOT=/absolute/path` explicitly.
Without the SDK, the generic bridge and public driver API remain available.
