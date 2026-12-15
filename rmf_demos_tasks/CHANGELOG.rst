^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmf_demos_tasks
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.11.1 (2026-12-11)
-------------------
* fix(rmf_demos_tasks): modernize request_lift CLI with argparse, proper exit codes, and clean ROS shutdown (`#381 <https://github.com/open-rmf/rmf_demos/issues/381>`_)
* fix(rmf_demos_tasks): improve get_robot_location CLI validation and lifecycle (`#405 <https://github.com/open-rmf/rmf_demos/issues/405>`_)
* docs: add documentation for chart_lab world and dispatch_zone task (`#373 <https://github.com/open-rmf/rmf_demos/issues/373>`_)
* fix(rmf_demos_tasks): improve TaskObserver CLI validation and lifecycle (`#391 <https://github.com/open-rmf/rmf_demos/issues/391>`_)
* fix(rmf_demos_tasks): improve emergency_signal CLI with validation, options and clean shutdown (`#385 <https://github.com/open-rmf/rmf_demos/issues/385>`_)
* Share task API boilerplate across rmf_demos_tasks scripts (`#386 <https://github.com/open-rmf/rmf_demos/issues/386>`_)
* Contributors: Aaron Chong, Muskan Kumari, yadunund

2.11.0 (2026-11-13)
-------------------
* fix(rmf_demos_tasks): handle invalid waypoint exit code and shutdown on timeout (`#378 <https://github.com/open-rmf/rmf_demos/issues/378>`_)
* feat(rmf_demos_tasks): add configurable timeout and non-zero exit codes (`#371 <https://github.com/open-rmf/rmf_demos/issues/371>`_)
  Fixes `#370 <https://github.com/open-rmf/rmf_demos/issues/370>`_
  Co-authored-by: Gary Bey <beyhy94@gmail.com>
* feat(rmf_demos_tasks): expose duration and use_tool_sink in dispatch_cart_delivery (`#375 <https://github.com/open-rmf/rmf_demos/issues/375>`_)
  Co-authored-by: Aaron Chong <aaronchongth@gmail.com>
* Add chart_lab map, zone-related task & launch for GoToZone feature (`#350 <https://github.com/open-rmf/rmf_demos/issues/350>`_)
  Co-authored-by: Brandon Koh <brandonk10.10@gmail.com>
  Co-authored-by: kjchee <keai_jiang_chee@cgh.com.sg>
  Co-authored-by: Tey Leong Teck <leong_teck_tey@cgh.com.sg>
  Co-authored-by: Loke Ji Xian <loke_ji_xian@cgh.com.sg>
  Co-authored-by: Michael X. Grey <mxgrey@intrinsic.ai>
* Fix for nav graph vertex search & safeguard against invalid waypoint name in get_robot_location (`#361 <https://github.com/open-rmf/rmf_demos/issues/361>`_)
* Fix rmf_demos_tasks futures for rclpy spinning (`#365 <https://github.com/open-rmf/rmf_demos/issues/365>`_)
  Co-authored-by: Aaron Chong <aaronchongth@gmail.com>
* Fix: rmf_lift_msgs quality declaration link (`#363 <https://github.com/open-rmf/rmf_demos/issues/363>`_)
* Contributors: Dennis Lanov, Gary Bey, Mosiwon, Muskan Kumari, chart

2.10.0 (2026-09-26)
-------------------
* rmf_demos_tasks: Fix typo in license name in package.xml (`#358 <https://github.com/open-rmf/rmf_demos/issues/358>`_)
* Contributors: Silvio Traversaro

2.9.0 (2026-06-17)
------------------
* Lyrical compatibility (`#353 <https://github.com/open-rmf/rmf_demos/issues/353>`_)
* Contributors: Grey

2.8.2 (2026-02-23)
------------------

2.8.1 (2026-01-13)
------------------
* Add a --start-at-departure option for dispatch_go_to_place (`#331 <https://github.com/open-rmf/rmf_demos/issues/331>`_)
* Fix cancel task stuck indefinitely (`#320 <https://github.com/open-rmf/rmf_demos/issues/320>`_)
* Contributors: Aaron Chong, Grey

2.8.0 (2025-07-21)
------------------

2.7.0 (2025-06-09)
------------------

2.6.0 (2025-05-09)
------------------
* Dynamic events CLI scripts (`#296 <https://github.com/open-rmf/rmf_demos/issues/296>`_)
* Adds a script to cancel the currently executing task on a specific robot. (`#286 <https://github.com/open-rmf/rmf_demos/issues/286>`_)
* Introduce --estimate option to some task dispatch scripts (`#287 <https://github.com/open-rmf/rmf_demos/issues/287>`_)
* Emergency signal script (`#288 <https://github.com/open-rmf/rmf_demos/issues/288>`_)
* created .gitignore in rmf_demos_task for ignoring pycache files. (`#281 <https://github.com/open-rmf/rmf_demos/issues/281>`_)
* Contributors: Arjo Chakravarty, Francesco Fallica, Grey, Jun

2.5.0 (2024-11-27)
------------------
* Add proto-reservation node as core part of RMF (`#212 <https://github.com/open-rmf/rmf_demos/issues/212>`_)
* Fix existing style issues (`#252 <https://github.com/open-rmf/rmf_demos/issues/252>`_)
* Add attach cart action (`#225 <https://github.com/open-rmf/rmf_demos/issues/225>`_)
* Adding requester and request time for dispatch scripts (`#240 <https://github.com/open-rmf/rmf_demos/issues/240>`_)
* Contributors: Aaron Chong, Arjo Chakravarty, Luca Della Vedova, Xiyu

2.4.0 (2024-06-12)
------------------

2.3.0 (2024-06-12)
------------------
* Port to harmonic (`#206 <https://github.com/open-rmf/rmf_demos/pull/206>`_)
* Add script for sending any API request, read from a .json file (`#222 <https://github.com/open-rmf/rmf_demos/pull/222>`_)
* Add a script for dispatching tasks from a json description (`#215 <https://github.com/open-rmf/rmf_demos/pull/215>`_)
* Add all exec deps for rmf_demos_fleet_adapter (`#211 <https://github.com/open-rmf/rmf_demos/pull/211>`_)
* Support one_of for go_to_place (`#200 <https://github.com/open-rmf/rmf_demos/pull/200>`_)
* Update CI to rolling on main (`#208 <https://github.com/open-rmf/rmf_demos/pull/208>`_)
* Support fleet-level task (`#201 <https://github.com/open-rmf/rmf_demos/pull/201>`_)
* Contributors: Grey, Luca Della Vedova, Yadunund, cwrx777

2.2.3 (2023-12-20)
------------------

2.2.2 (2023-08-28)
------------------
* EasyFullControl integration with rmf_demos (`#158 <https://github.com/open-rmf/rmf_demos/pull/158>`_)
* Contributors: Aaron Chong, Grey, Xiyu, Yadunund

2.2.1 (2023-08-10)
------------------

2.2.0 (2023-06-08)
------------------

2.1.0 (2023-06-06)
------------------
* Switch to rst changelogs (`#182 <https://github.com/open-rmf/rmf_demos/pull/182>`_)
* Version updates from latest release synced to main (`#167 <https://github.com/open-rmf/rmf_demos/pull/167>`_)
* Contributors: Esteban Martinena Guerrero, Yadunund

2.0.2 (2022-10-10)
------------------

2.0.1 (2022-09-29)
------------------

1.2.0 (2021-07-21)
------------------
* update all namings with rmf_demos as prefix (`#1 <https://github.com/open-rmf/rmf_demos/pull/1>`_)
* Add priority selection in dispatch scripts and react ui (`#5 <https://github.com/open-rmf/rmf_demos/pull/5>`_)
* Cleaning task demo in Airport terminal (`#8 <https://github.com/open-rmf/rmf_demos/pull/8>`_)

1.1.0 (2020-09-24)
------------------
* Remove ament_python dependency. (`#92 <https://github.com/osrf/rmf_demos/pull/92>`_)
* Contributors: Aaron Chong, Kevin_Skywalker, Michael X. Grey, Yadu, kevinskwk, mrushyendra

1.0.0 (2020-06-24)
------------------
* Provides scripts for sending `Loop` and `Delivery` task requests to `rmf_fleet_adapters`
* Contributors: Aaron, Aaron Chong, Charayaphan Nakorn Boon Han, Geoffrey Biggs, Yadu, Yadunund
