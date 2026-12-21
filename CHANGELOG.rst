Changelog
=========

Version 1.8.0
-------------
- Updated compatibility for BeamNG.tech 0.41 and the reworked Mesh sensor.
- Adapted ``MeshPublisher`` to the new dict-based Mesh sensor output (``mass``, ``pos``, ``vel``, ``force``), resolving node ``part_origin`` values from the sensor catalog.
- Handled batched Mesh sensor readings by selecting the latest sample, and sorted beam and node keys for stable ordering.

Version 1.7.0
-------------
- Updated compatibility for BeamNG.tech 0.40 and BeamNGpy 1.37.
- Added Lua and Python APIs to control the C++ ROS2 bridge on the cpp branch.

Version 1.6.0
-------------
- Updated compatibility for BeamNG.tech 0.39 and BeamNGpy 1.36.
- Added ROS2 CPP bridge to in-Simulation ROS2 CPP editor in cpp branch.

Version 1.5.0
-------------
- Updated README for consistent ROS 2 terminology and clearer getting-started guidance.
- Restructured setup documentation to cover general setup, vehicle teleoperation (ETK800 example), and drone teleoperation.
- Added dedicated bridge startup example to the setup documentation and reduced duplication between sections.

Version 1.4.0
-------------
- Fixed sensors occasionally not returning data after the first publish.

Version 1.3.0
-------------
- Fixed various sensor publisher issues.

Version 1.2.0
-------------
- **Code Update**: Updated the code with the latest BeamNGpy 1.31 and BeamNG.tech 0.34.
- **Port Update**: The used port with BeamNG is now 25252 instead of 64256.
- Fixed some sensor issues.
