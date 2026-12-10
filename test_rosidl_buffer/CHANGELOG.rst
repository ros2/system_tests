^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package test_rosidl_buffer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.26.0 (2026-12-09)
-------------------
* Move the allocation counter into its own source file (`#623 <https://github.com/ros2/system_tests/issues/623>`_)
  test_accel_endpoint_cleanup replaces the global operator new/delete to
  count live allocations.  With the replacements defined in the same
  translation unit as the test, gcc 15 inlines operator delete into
  callers whose operator new was not inlined, and then warns that free()
  is called on memory returned by operator new
  (-Wmismatched-new-delete).  This showed up in the release nightlies.
  Define the replacements in a separate source file so that they cannot
  be inlined, and access the counter through live_allocations().
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Add accelerated endpoint cleanup test (`#609 <https://github.com/ros2/system_tests/issues/609>`_)
  An accelerated subscription and a buffer-aware publisher in the same
  process share the accelerated channel topic `rt/<topic>/_buf/<gid>`.
  Check that the topic is deleted once both are destroyed, in either
  order, so that it does not leak and the participant can be deleted on
  shutdown. The leak is not visible through the RMW API, so the test
  checks the native participant.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Miguel Company <miguelcompany@eprosima.com>
* Use ConstSharedPtr in test_rosidl_buffer subscription callbacks (`#620 <https://github.com/ros2/system_tests/issues/620>`_)
  Subscription callbacks taking a `std::shared_ptr` to a non-const
  message have been deprecated since
  https://github.com/ros2/rclcpp/pull/2975 (Lyrical), and `rclcpp` is
  removing them. These callbacks do not modify the message.
* Test that buffer backends receive the publisher's GID (`#613 <https://github.com/ros2/system_tests/issues/613>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Tomoya Fujita <43395114+fujitatomoya@users.noreply.github.com>
  Co-authored-by: CY Chen <75277827+nvcyc@users.noreply.github.com>
* Test serialized takes on a subscription that accepts non-CPU buffer backends (`#615 <https://github.com/ros2/system_tests/issues/615>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Test that a failing nested buffer fails the message (`#616 <https://github.com/ros2/system_tests/issues/616>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Test the serialized length of a non-CPU Buffer (`#614 <https://github.com/ros2/system_tests/issues/614>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Run test_rosidl_buffer tests on rmw_zenoh_cpp (`#612 <https://github.com/ros2/system_tests/issues/612>`_)
  Pass the RMW to each test from CMake so the test process uses it too,
  and register the tests with the isolated runner.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add acceptable_buffer_backends validation test (`#610 <https://github.com/ros2/system_tests/issues/610>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Removed xml lint warning (`#606 <https://github.com/ros2/system_tests/issues/606>`_)
* Granular rclcpp includes (`#601 <https://github.com/ros2/system_tests/issues/601>`_)
* Cleanup headers (`#600 <https://github.com/ros2/system_tests/issues/600>`_)
* use C++ 20 in default. (`#597 <https://github.com/ros2/system_tests/issues/597>`_)
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Add test_rosidl_buffer for testing rosidl::Buffer features (`#591 <https://github.com/ros2/system_tests/issues/591>`_)
  * Add test_rosidl_buffer
  * Add maybe_unused for unused function inputs
  ---------
* Contributors: Alejandro Hernández Cordero, CY Chen, Chris Lalancette, Christophe Bedard, Maurice Alexander Purnawan, Tomoya Fujita
