# Third-party software notices

## IDW-LIO-F

- The filter implementation builds on the ROS 1 version of Super-LIO by Liansheng Wang and contributors. IDW-LIO-F adds inverse density weighting, subvoxel normal estimation, and ROS integration changes to that base. GPL-3.0-only. [Upstream revision](https://github.com/Liansheng-Wang/Super-LIO/tree/60b57aaac8dc397f80c56364e7ccb008c300cc29) · [Included license](src/IDW-LIO-F/LICENSE)
- The Livox ROS Driver `CustomMsg` and `CustomPoint` interface headers under `3rdparty/livox_ros_driver` were generated from Livox message definitions. Copyright 2019 Livox. MIT. [Upstream driver](https://github.com/Livox-SDK/livox_ros_driver) · [Included license](src/IDW-LIO-F/LICENSE.Livox)
- The `tsl` headers in `include/OctVoxMap/tsl` include robin-map by Thibaut Goetghebuer-Planchon and robin-hood-hashing by Martin Ankerl. The bundled headers retain their MIT notices. [robin-map header](src/IDW-LIO-F/include/OctVoxMap/tsl/robin_map.h) · [robin-hood-hashing header](src/IDW-LIO-F/include/OctVoxMap/tsl/robin_hood.h)

## IDW-LIO-O

- The optimizer implementation builds on the LIO-SAM-6AXIS adaptation by JokerJohn and contributors. IDW-LIO-O adds inverse density weighting and ROS integration changes. The package retains the BSD-3-Clause license and original copyright notice of Tixiao Shan's LIO-SAM. [LIO-SAM-6AXIS](https://github.com/JokerJohn/LIO_SAM_6AXIS) · [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) · [Included license](src/IDW-LIO-O/LICENSE)
- GeographicLib 1.49 is bundled under `ThirdParty/GeographicLib`. Copyright 2008–2017 Charles Karney. MIT/X11. [Upstream 1.49 license](https://github.com/geographiclib/geographiclib/blob/v1.49/LICENSE.txt) · [Included license](src/IDW-LIO-O/ThirdParty/GeographicLib/LICENSE.txt)
