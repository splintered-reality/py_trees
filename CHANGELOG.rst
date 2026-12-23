Release Notes
=============

2.6.0 (2026-09-10)
------------------
* [ports] Do not raise error if a port value starts with a `/` (`#514 <https://github.com/splintered-reality/py_trees/issues/514>`_)
* [ports] Handle blackboard keys in parsing XML for built-in behaviors (`#513 <https://github.com/splintered-reality/py_trees/issues/513>`_)
* [ports] Change input/output port declarations to class attributes (`#511 <https://github.com/splintered-reality/py_trees/issues/511>`_)
* [ports] Add default values to PortInformation (`#510 <https://github.com/splintered-reality/py_trees/issues/510>`_)
* [ports] Top-level input port default values in behavior tree XML (`#509 <https://github.com/splintered-reality/py_trees/issues/509>`_)
* [ports] Support ports that are types and treat string ports conversion properly. (`#507 <https://github.com/splintered-reality/py_trees/issues/507>`_)
* [composites] Recover memory sequences after child replacement (`#505 <https://github.com/splintered-reality/py_trees/issues/505>`_)
* [infra] Use older license syntax to make ROS happy
* [infra] Fix build warnings (`#506 <https://github.com/splintered-reality/py_trees/issues/506>`_)
* [docs] Add installation and getting started instructions (`#504 <https://github.com/splintered-reality/py_trees/issues/504>`_)
* Contributors: Filip Grčar, Jennifer Buehler, Sanjay Santhanam, Sebastian Castro

2.5.0 (2026-07-13)
------------------
* [ports] Improve handling of decorator nodes in XML parser (`#498 <https://github.com/splintered-reality/py_trees/issues/498>`_)
* [ports] Add tests for including subtrees in other files (`#500 <https://github.com/splintered-reality/py_trees/issues/500>`_)
* [ports] Convert constructor kwargs to types defined in parent classes (`#496 <https://github.com/splintered-reality/py_trees/issues/496>`_)
* [infra] Update lock file to use Python 3.10 (`#501 <https://github.com/splintered-reality/py_trees/issues/501>`_)
* [infra] Fix build warnings (`#497 <https://github.com/splintered-reality/py_trees/issues/497>`_)
* [infra] Modernize dev environment to use uv, ruff, and ty (`#495 <https://github.com/splintered-reality/py_trees/issues/495>`_)
* [ports] Add auto registration of PortsMixin classes (`#493 <https://github.com/splintered-reality/py_trees/issues/493>`_)
* [ports] Split list/tuple value strings based on comma or semicolon (`#494 <https://github.com/splintered-reality/py_trees/issues/494>`_)
* [behaviours] Add input/output ports and XML parser (`#487 <https://github.com/splintered-reality/py_trees/issues/487>`_)
* Contributors: Jennifer Buehler, Sebastian Castro

2.4.0 (2025-11-13)
------------------
* [code] Replace type checks with instance checks (`#479 <https://github.com/splintered-reality/py_trees/issues/479>`_)
* [behaviours] Add behavior CompareBlackboardVariables (`#476 <https://github.com/splintered-reality/py_trees/issues/476>`_)
* [code] Use typing.Any for type hints in kwargs (`#475 <https://github.com/splintered-reality/py_trees/issues/475>`_)
* [behaviours] Add behaviour additions (`#472 <https://github.com/splintered-reality/py_trees/issues/472>`_)
* [code] use generator expression in all() for short-circuit evaluation (`#470 <https://github.com/splintered-reality/py_trees/issues/470>`_)
* [behaviours] Extend ComparisonExpression (`#468 <https://github.com/splintered-reality/py_trees/issues/468>`_)
* [code] remove unused import
* [docs] Update introduction
* [readme] Update README for version 2.3.x (`#460 <https://github.com/splintered-reality/py_trees/issues/460>`_)
* [infra] Update Python package version to 2.3.0 (`#461 <https://github.com/splintered-reality/py_trees/issues/461>`_)
* [infra] Use commas to separate multiple tox commands
* Contributors: FrankvVeelen, Jorge Santos Simón, Lei Zhang, Robert Tang-Kong, Sebastian Castro, Sid Sarasvati
