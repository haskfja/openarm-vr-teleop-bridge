# Third-party components

This repository does not include the source code of `teleop_xr` or `dora-openarm-vr`.

The deployment uses [`teleop_xr`](https://github.com/qrafty-ai/teleop_xr) as a third-party VR and IK dependency. It is distributed under Apache License 2.0 by its respective copyright holders. Install it from upstream and review its license before redistribution.

The bridge in this repository is the user-authored integration layer between `teleop_xr` joint-target JSON output and DaMiao MIT CAN motor frames.
