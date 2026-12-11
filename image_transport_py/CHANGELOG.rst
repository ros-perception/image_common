^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package image_transport_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

7.1.0 (2026-12-11)
------------------
* Remove custom ament_cppcheck usage. (`#440 <https://github.com/ros-perception/image_common/issues/440>`_)
  ament_cppcheck has been effectively dead since 2022, when it was disabled for
  the 2.x versions having very long scan times.  We haven't seemed to miss it
  in the intervening 4 years, so I think it is time to stop using it at all.
  Remove the custom ament_cppcheck setup in this repository.
* Contributors: Chris Lalancette

7.0.5 (2026-10-22)
------------------
* image_transport_py: Improve Image CPP<->PY conversion efficiency (`#436 <https://github.com/ros-perception/image_common/issues/436>`_)
* Contributors: Martin Pecka

7.0.4 (2026-09-03)
------------------
* Optimize includes (`#430 <https://github.com/ros-perception/image_common/issues/430>`_)
* Contributors: Alejandro Hernández Cordero

7.0.3 (2026-07-17)
------------------
* Compile with cpp20 (`#424 <https://github.com/ros-perception/image_common/issues/424>`_)
* Contributors: Alejandro Hernández Cordero

7.0.2 (2026-06-05)
------------------
* Cleanups and removed unused files (`#406 <https://github.com/ros-perception/image_common/issues/406>`_)
* Contributors: Alejandro Hernández Cordero

7.0.1 (2026-05-29)
------------------

7.0.0 (2026-05-06)
------------------

6.4.7 (2026-04-01)
------------------

6.4.6 (2026-03-24)
------------------
* Use new ROSIDL aggregate CMake target (`#396 <https://github.com/ros-perception/image_common/issues/396>`_)
* Contributors: Emerson Knapp

6.4.5 (2026-02-25)
------------------
* Update BSD licenses to SPDX identifier (`#389 <https://github.com/ros-perception/image_common/issues/389>`_)
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Contributors: Garrett Brown

6.4.4 (2025-12-23)
------------------

6.4.3 (2025-11-24)
------------------

6.4.2 (2025-10-16)
------------------
* Use pybind11 from deb or pixi (`#374 <https://github.com/ros-perception/image_common/issues/374>`_)
* Contributors: Alejandro Hernández Cordero

6.4.1 (2025-08-25)
------------------

6.4.0 (2025-08-22)
------------------
* Support lifecycle node - NodeInterfaces (`#352 <https://github.com/ros-perception/image_common/issues/352>`_)
* Contributors: Alejandro Hernández Cordero

6.3.0 (2025-07-25)
------------------

6.2.2 (2025-07-01)
------------------

6.2.1 (2025-06-12)
------------------

6.2.0 (2025-04-28)
------------------

6.1.1 (2025-04-28)
------------------

6.1.0 (2024-12-20)
------------------

6.0.3 (2024-11-25)
------------------

6.0.2 (2024-11-25)
------------------
* Add in python3-dev build dependency (`#334 <https://github.com/ros-perception/image_common/issues/334>`_)
* Contributors: Chris Lalancette

6.0.1 (2024-10-10)
------------------
* feat: python bindings for image_transport and publish (`#323 <https://github.com/ros-perception/image_common/issues/323>`_)
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
* Contributors: Földi Tamás
