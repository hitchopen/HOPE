# MDU body joint feedback

The Foxglove live scene reads measured waist, leg, arm and neck joint states from the MDU. The field.11 release uses the read-only AArch64 reader in this directory with ROS 2 Jazzy and the robot's AimRT Iceoryx plugin.

The laptop helper invokes `~/.local/share/hope-foxglove/body-feedback-v1/read-feedback` on the MDU. That directory contains `read-feedback`, `hope_body_feedback`, `feedback.yaml`, and the matching `libaimrt_iceoryx_plugin.so` and `libjoint_msgs*.so` from the robot runtime. The launcher and binary must be executable.

To rebuild in the Rockchip cross-build environment, mount the configured A3 deploy example tree at `/work` and a writable copy of this directory at `/job`. Run `python3 /job/build.py` after building the body drive debug targets. The reader uses their compiler and linker settings.
