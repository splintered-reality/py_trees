Release Notes
=============

2.6.1 (2026-12-29)
------------------
* [decorators] Attach the blackboard client of ForEach (`#549 <https://github.com/splintered-reality/py_trees/issues/549>`_)
* [display] Quote colons and keywords in dot_tree node names (`#547 <https://github.com/splintered-reality/py_trees/issues/547>`_)
* [display] Show no keys for an empty blackboard filter (`#548 <https://github.com/splintered-reality/py_trees/issues/548>`_)
* [decorators] ForEach no longer ticks its child without an item (`#544 <https://github.com/splintered-reality/py_trees/issues/544>`_)
* [blackboard] Read keys named like client attributes with get (`#546 <https://github.com/splintered-reality/py_trees/issues/546>`_)
* [ports] Check the values of tuple ports (`#545 <https://github.com/splintered-reality/py_trees/issues/545>`_)
* [behaviours] Name the missing variable in the UnsetBlackboardVariable message (`#543 <https://github.com/splintered-reality/py_trees/issues/543>`_)
* [display] Fix KeyError in dot_tree with blackboard variables and hidden behaviours (`#542 <https://github.com/splintered-reality/py_trees/issues/542>`_)
* [docs] Fix examples that raise with the current API (`#541 <https://github.com/splintered-reality/py_trees/issues/541>`_)
* [decorators] Count only interrupts of a running Count (`#540 <https://github.com/splintered-reality/py_trees/issues/540>`_)
* [visitors] Report remapped keys in SnapshotVisitor (`#539 <https://github.com/splintered-reality/py_trees/issues/539>`_)
* [composites] Tick a memory selector after its running child is gone (`#538 <https://github.com/splintered-reality/py_trees/issues/538>`_)
* [decorators] ForEach no longer stops at a None item (`#537 <https://github.com/splintered-reality/py_trees/issues/537>`_)
* [utils] Keep truncate output within short display widths (`#536 <https://github.com/splintered-reality/py_trees/issues/536>`_)
* [blackboard] Set nested names of two or more levels (`#535 <https://github.com/splintered-reality/py_trees/issues/535>`_)
* [blackboard] ActivityStream keeps the newest items (`#532 <https://github.com/splintered-reality/py_trees/issues/532>`_)
* [composites] Check the parent before add_child appends (`#534 <https://github.com/splintered-reality/py_trees/issues/534>`_)
* [ports] Convert tuple[T, ...] and check fixed tuple length (`#533 <https://github.com/splintered-reality/py_trees/issues/533>`_)
* [blackboard] Clean up after garbage collected clients and port nodes (`#527 <https://github.com/splintered-reality/py_trees/issues/527>`_)
* [ports] Read each constructor's type hints only once (`#526 <https://github.com/splintered-reality/py_trees/issues/526>`_)
* [display] Write dot graphs as UTF-8 (`#437 <https://github.com/splintered-reality/py_trees/issues/437>`_) (`#524 <https://github.com/splintered-reality/py_trees/issues/524>`_)
* [ports] Fix strip_trailing_uuid4 (`#525 <https://github.com/splintered-reality/py_trees/issues/525>`_)
* [ports] Allow Any types in output ports (`#523 <https://github.com/splintered-reality/py_trees/issues/523>`_)
* [docs] Fix argument names in docstrings (`#520 <https://github.com/splintered-reality/py_trees/issues/520>`_)
* [decorators] Retry now returns INVALID when the child is INVALID (`#519 <https://github.com/splintered-reality/py_trees/issues/519>`_)
* [infra] Run CI on push as well (`#518 <https://github.com/splintered-reality/py_trees/issues/518>`_)
* [ports] Add behaviour and name to port parsing error messages (`#517 <https://github.com/splintered-reality/py_trees/issues/517>`_)
* [infra] Add CI workflow to automatically publish to PyPi (`#516 <https://github.com/splintered-reality/py_trees/issues/516>`_)
* Contributors: Erik Holum, Filip Grčar, KunyQi, Lim Jooyoung, Maidul Hasan Masum, Mark Colley, Mert Yaman, Rick, Sebastian Castro, Sidiq Moltafet, leeven6539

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
* [infra] Fix colcon build (at the expense of specifying `requires-python`) (`#497 <https://github.com/splintered-reality/py_trees/issues/497>`_)
* [infra] Use old setuptools license definition in pyproject.toml to make ROS buildfarm happy
* [infra] Modernize dev environment to use uv, ruff, and ty (`#495 <https://github.com/splintered-reality/py_trees/issues/495>`_)
* [ports] Add auto registration of PortsMixin classes (`#493 <https://github.com/splintered-reality/py_trees/issues/493>`_)
* [ports] Split list/tuple value strings based on comma or semicolon (`#494 <https://github.com/splintered-reality/py_trees/issues/494>`_)
* [behaviours] Add input/output ports and XML parser (`#487 <https://github.com/splintered-reality/py_trees/issues/487>`_)
* Contributors: Jennifer Buehler, Sebastian Castro

2.4.0 (2025-11-13)
------------------
* [code] Replace type checks with instance checks (`#479 <https://github.com/splintered-reality/py_trees/issues/479>`_)
* [behaviours] Add ForEach decorator to iterate over a list (`#476 <https://github.com/splintered-reality/py_trees/issues/476>`_)
* [code] Use typing.Any for type hints in kwargs (`#475 <https://github.com/splintered-reality/py_trees/issues/475>`_)
* [behaviours] Add behavior CompareBlackboardVariables (`#472 <https://github.com/splintered-reality/py_trees/issues/472>`_)
* [code] use generator expression in all() for short-circuit evaluation (`#470 <https://github.com/splintered-reality/py_trees/issues/470>`_)
* [behaviours] Extend ComparisonExpression so we can get the value from a callable (`#468 <https://github.com/splintered-reality/py_trees/issues/468>`_)
* [code] remove py package, no longer needed for pytest-benchmark (`#466 <https://github.com/splintered-reality/py_trees/issues/466>`_)
* [docs] Update introduction.rst -fixed typo (`#464 <https://github.com/splintered-reality/py_trees/issues/464>`_)
* [readme] Update README for version 2.3.x (`#460 <https://github.com/splintered-reality/py_trees/issues/460>`_)
* [infra] Update Python package version to 2.3.0 (`#461 <https://github.com/splintered-reality/py_trees/issues/461>`_)
* [infra] Use commas to separate multiple tox commands
* Contributors: FrankvVeelen, Jorge Santos Simón, Lei Zhang, Robert Tang-Kong, Sebastian Castro, Sid Sarasvati

2.3.0 (2025-01-11)
------------------
* [code] Fix CI and update to latest Ubuntu/Python versions (`#454 <https://github.com/splintered-reality/py_trees/issues/454>`_)
* [behaviours] Shorten line in docstring (`#450 <https://github.com/splintered-reality/py_trees/issues/450>`_)
* [docs] add ticking tree
* [composites] Reduce circulation when the parallel node policy is SuccessOnOne (`#440 <https://github.com/splintered-reality/py_trees/issues/440>`_)
* [docs] fix make target (`#430 <https://github.com/splintered-reality/py_trees/issues/430>`_)
* [composites] use typing.Sequence for children argument (`#436 <https://github.com/splintered-reality/py_trees/issues/436>`_)
* Improve timing of tick_tock() and allow stopping on terminal state (`#444 <https://github.com/splintered-reality/py_trees/issues/444>`_)
* [vscode] update extensions, set spell checking to UK
* [behaviours] add ProbabilisticBehaviour(Behaviour)
* [readme] consolidate development instructions
* [code] remove unused import
* [vscode] recommend extensions, especially devcontainers
* Contributors: Daniel Stonier, Efe Mert Demir, Nino Walker, Sebastian Castro, gitpushoriginmaster, wanfeng


2.2.3 (2023-02-08)
------------------
* [decorators] a passthrough for debugging and visualisation, `#407 <https://github.com/splintered-reality/py_trees/pull/407>`_

2.2.2 (2023-01-28)
------------------
* [docs] 2.2.x release documentation, bugfix for graphviz on read-the-docs, `#400 <https://github.com/splintered-reality/py_trees/pull/400>`_

2.2.1 (2023-01-28)
------------------
* [tox] format with black, usort and fix flake8 warnings, `#397 <https://github.com/splintered-reality/py_trees/pull/397>`_
* [docs] sphinx 1.4 -> 5.3, `#391 <https://github.com/splintered-reality/py_trees/pull/391>`_

2.2.x (2023-01-23) - Sequences and Selectors with and without Memory!
---------------------------------------------------------------------

**Headline Feature**

* [composites] sequences and selectors with and without memory (previously experimental in 2.1.6)

This can become confusing, so pay attention and let's define some terminology:

.. code-block:: python

    Without Memory - ticking starts with the **first** child
    With Memory - ticking attempts to start with the **current** child

Whether the current child exists or not, the composite will always follow the logic above. The only bearing
that the current child has on proceedings is in what happens next. Without memory, if the current child is reached,
it will tick it without re-initialising it since it is already RUNNING (all other children are not RUNNING
and subsequently will be re-initialised). With memory, if no current child is found on that first tick,
it will fall back to starting with the first child.

Previously **Selectors** operated without memory and **Sequences** with memory. Now both composites support both
paradigms. Not only does this bring a pleasing symmetry to the universe that his noodliness would approve of,
but it does unlock several practical use cases that previously required rather complex idioms
(combinations of behaviours / subtrees).

Refer to the `Eternal Guard Demo <https://py-trees.readthedocs.io/en/release-2.2.x/demos.html#py-trees-demo-eternal-guard>`_
for an example of a practically useful idiom with two Sequences, one with and the other without memory.

**Other New Features**

* [decorators] Repeat and Retry, `#371 <https://github.com/splintered-reality/py_trees/pull/371>`_
* [devenv] much improved development environment, comprehensive formatting, linting, type-checking and testing

  * [poetry] setuptools -> poetry, `#389 <https://github.com/splintered-reality/py_trees/pull/389>`_
  * [common] remove viral ramifications of Any from ComparisonExpression, `#386 <https://github.com/splintered-reality/py_trees/pull/386>`_
  * [tests] it's mypy now, by the time this ends, it'll be someone else's py , `#380 <https://github.com/splintered-reality/py_trees/pull/380>`_
  * [tests] use tox, flake8 in prem-merge `#354 <https://github.com/splintered-reality/py_trees/pull/354>`_
  * [tests] switch from deprecating nose to pytest, `#350 <https://github.com/splintered-reality/py_trees/pull/350>`_

**Breaking API**

* [behaviours, decorators] behaviours.Count -> behaviours.StatusQueue + decorators.Count (new), `#376 <https://github.com/splintered-reality/py_trees/pull/376>`_
* [behaviours] StatusSequence -> StatusQueue, `#372 <https://github.com/splintered-reality/py_trees/pull/372>`_
* [behaviours, decorators, composites] abstract base classes, `#375 <https://github.com/splintered-reality/py_trees/pull/375>`_
* [composites] use explicit composite arguments, `#370 <https://github.com/splintered-reality/py_trees/pull/370>`_

The latter is a theme adopted more liberally across (most) of the py_trees library. As this library has grown, it's
become apparent that being explicit about passing arguments to constructors is more important than the convenience
of eliminating a few characters. Not only does it prevent bugs, it eases refactoring and greatly
improves readability of the code. In fact, you'll save time in the long run.

.. code-block:: python

    # This:
    parallel = py_trees.composite.Parallel(
        name="Parallel",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll()
    )

    # Is better than:
    parallel = py_trees.composite.Parallel()

When upgrading, if you don't regularly pass in arguments with keywords, i.e. you do ``Parallel("Foo")`` instead of
``Parallel(name="Foo")``, be on the lookout for bugs created by the ordering having changed in the method signatures.
Quite often the argument for ``name`` had a default and was at the end of the line. With these changes it has moved
to the front of the line in order to adopt a consistent convention across the whole library.

**Bugfixes**

* [display] bugfix off-the-grid bb nodes and render exclusive write edges, `#383 <https://github.com/splintered-reality/py_trees/pull/383>`_
* [common] a practical inf, `#366 <https://github.com/splintered-reality/py_trees/pull/366>`_
* [composites] avoid redundant stop for non-running children `#360 <https://github.com/splintered-reality/py_trees/pull/360>`_
* [display] bugfix unicode use when no unicode for dot `#359 <https://github.com/splintered-reality/py_trees/pull/359>`_
* [composites] restart the sequence, but allow children to retain their state `#368 <https://github.com/splintered-reality/py_trees/pull/368>`_

2.1.6 (2021-05-31)
------------------
* [tests] mypy conformance,  `#327 <https://github.com/splintered-reality/py_trees/pull/327>`_
* [composites] show ghost states for sequence children,  `#330 <https://github.com/splintered-reality/py_trees/pull/330>`_ (reverts behaviour introduced in `#325 <https://github.com/splintered-reality/py_trees/pull/325>`_) 

2.1.5 (2021-05-09)
------------------
* [composites] sequences w/o memory, `#325 <https://github.com/splintered-reality/py_trees/pull/325>`_
* [composites] selectors with memory, `#324 <https://github.com/splintered-reality/py_trees/pull/324>`_
* [display] unicode trees are unicode, not ascii `#324 <https://github.com/splintered-reality/py_trees/pull/324>`_

2.1.4 (2021-02-24)
------------------
* [behaviours] added BlackboardToStatus, `#320 <https://github.com/splintered-reality/py_trees/pull/320>`_
* [idioms] bugfix lost append in blackboard names for either_or, `#319 <https://github.com/splintered-reality/py_trees/pull/319>`_
* [docs] contributing guidelines added, `#315 <https://github.com/splintered-reality/py_trees/pull/315>`_

2.1.3 (2020-12-13)
------------------
* [blackboard] convenience `absolute_name()` api for blackboard clients, `#306 <https://github.com/splintered-reality/py_trees/pull/306>`_

2.1.2 (2020-11-05)
------------------
* [sequences] bugfix current child setting whilst moving through children, `#304 <https://github.com/splintered-reality/py_trees/pull/304>`_

2.1.1 (2020-08-11)
------------------
* [behaviours] generators for variable values in SetBlackboardVariable, `#300 <https://github.com/splintered-reality/py_trees/pull/300>`_

2.1.0 (2020-07-20)
------------------
* [behaviours] CheckBlackboardVariableValue, WaitForBlackboardVariableValue use comparison expressins, `#296 <https://github.com/splintered-reality/py_trees/pull/296>`_
* [idioms] eternal_guard uses blackboard_names (previously blackboard_name_prefix), `#295 <https://github.com/splintered-reality/py_trees/pull/295>`_
* [composites] Chooser deprecated, `#293 <https://github.com/splintered-reality/py_trees/pull/293>`_
* [composites] chain-able add_children for all composites, `#290 <https://github.com/splintered-reality/py_trees/pull/290>`_

2.0.16 (2020-08-11)
-------------------
* [behaviours] generators for variable values in SetBlackboardVariable, `#300 <https://github.com/splintered-reality/py_trees/pull/300>`_

2.0.15 (2020-05-14)
-------------------
* [composites] fix current_child problems on dynamic child insertion/removal, `#289 <https://github.com/splintered-reality/py_trees/pull/289>`_

2.0.14 (2020-04-26)
-------------------
* [blackboard] bugfix metadata not created on static set, `#286 <https://github.com/splintered-reality/py_trees/pull/286>`_

2.0.13 (2020-03-24)
-------------------
* [composites] parallel bugfix to invalidate correctly, `#285 <https://github.com/splintered-reality/py_trees/pull/285>`_

2.0.12 (2020-03-10)
-------------------
* [idioms] the either_or pattern, designed to replace the Chooser, `#283 <https://github.com/splintered-reality/py_trees/pull/283>`_
* [behaviours] TickCounter, a timer based on tree ticks, `#283 <https://github.com/splintered-reality/py_trees/pull/283>`_
* [behaviours] CheckBlackboardVariableValues, logical checks across multiple values, `#283 <https://github.com/splintered-reality/py_trees/pull/283>`_
* [common] ComparisonExpression, a more concise way of storing checkers, `#283 <https://github.com/splintered-reality/py_trees/pull/283>`_
* [composites] protect against adding a child to multiple parents, `#281 <https://github.com/splintered-reality/py_trees/pull/281>`_

2.0.11 (2020-03-01)
-------------------
* [display] completely remove blackboard variables from the dot layout, `#280 <https://github.com/splintered-reality/py_trees/pull/280>`_

2.0.10 (2020-02-27)
-------------------
* [trees] setup timeout error with last behaviour name included in the error message, `#279 <https://github.com/splintered-reality/py_trees/pull/279>`_
* [blackboard] rooted variables in namespaced clients working as designed, fixed docs, `#277 <https://github.com/splintered-reality/py_trees/pull/277>`_

2.0.9 (2020-02-14)
------------------
* [demos] display modes demonstrating usage of various options, `#275 <https://github.com/splintered-reality/py_trees/pull/275>`_
* [display] enforce left to right ordering of children in dot graphs

2.0.8 (2020-02-01)
------------------
* [display] bugfix and use elipsis on ascii visited only display modes, `#273 <https://github.com/splintered-reality/py_trees/pull/273>`_

2.0.7 (2020-01-24)
------------------
* [display] option for only visited behaviours in text tree snapshot displays, `#272 <https://github.com/splintered-reality/py_trees/pull/272>`_

2.0.5 (2019-12-25)
------------------
* [display] enum agnostic display for local and remote activity view displays

2.0.4 (2019-11-25)
------------------
* [display] optional show_title in unicode_blackboard_activity_stream

2.0.3 (2019-11-24)
------------------
* [trees] revert to using user signals if available to avoid shenanigans with SIGINT, `#264 <https://github.com/splintered-reality/py_trees/pull/264>`_
* [trees] play nicely, reset signal handlers after setup, `#262 <https://github.com/splintered-reality/py_trees/pull/262>`_
* [visitors] bugfix the snapshot visitor to look for exclusive write keys as well

2.0.1 (2019-11-19)
------------------
* [blackboard] static methods have a namespace too (root), use absolute names, `#261 <https://github.com/splintered-reality/py_trees/pull/261>`_
* [blackboard] do not register keys on the client when xclusive write aborts the process, `#261 <https://github.com/splintered-reality/py_trees/pull/261>`_

2.0.x (2019-11-15) - Blackboards v2!
------------------------------------

The `2.0.x` release wraps up the experimental blackboard improvements being rolled out
in `1.3.x` and `1.4.x`. At this point, the changes to the blackboard framework are so
extensive it makes sense to release it with a major version bump and to consider the
`1.2.x` release as the official goto release for the `1.x.y` series.

**New Features**

* [blackboard] exclusive write access, `#260 <https://github.com/splintered-reality/py_trees/pull/260>`_
* [blackboard] key remappings, `#259 <https://github.com/splintered-reality/py_trees/pull/259>`_
* [blackboard] formalise namespaces with separators, `#256 <https://github.com/splintered-reality/py_trees/pull/256>`_
* [blackboard] distinguish primitives vs nested for refined read activity detection, `#255 <https://github.com/splintered-reality/py_trees/pull/255>`_

See the 1.3.x and 1.4.x changelog notes for additional details.

1.4.x (2019-11-07)
------------------

**Breaking API**

* [blackboard] fixed read/write ambiguity, now use ``py_trees.common.Access``, `#250 <https://github.com/splintered-reality/py_trees/pull/250>`_

.. code-block:: python

    # Previously
    self.blackboard.register_key(key="foo", write=True)
    # Now
    self.blackboard.register_key(key="foo", access=py_trees.common.Access.WRITE)

* [blackboard] drop ``SubBlackboard``, it has problems, `#249 <https://github.com/splintered-reality/py_trees/pull/249>`_

**New Features**

* [blackboard] namespaced blackboard clients, `#250 <https://github.com/splintered-reality/py_trees/pull/250>`_

.. code-block:: python

    # Previously, a single blackboard client exists per behaviour
    # Now, no blackboard client on construction, instead attach on demand:
    self.blackboard = self.attach_blackboard_client(name="Foo")
    self.parameters = self.attach_blackboard_client(
        name="FooParams",
        namespace="parameters_foo_"
    )
    self.state = self.attach_blackboard_client(
        name="FooState",
        namespace="state_foo_"
    )
    # create a local key 'speed' that maps to 'state_foo_speed' on the blackboard
    self.state.register_key(key="speed", access=py_trees.common.Access.WRITE)
    self.state.speed = 30.0

* [blackboard] required keys and batch verification method, `#254 <https://github.com/splintered-reality/py_trees/pull/254>`_

.. code-block:: python

    self.blackboard = self.attach_blackboard_client(name="Foo")
    self.blackboard.register_key(name="foo", access=py_trees.common.Access.READ, required=True)
    # ...
    self.verify_required_keys_exist()  # KeyError if any required keys do not yet exist on the blackboard

* [visitors] ``SnapshotVisitor`` tracking blackboards on the visited path, `#250 <https://github.com/splintered-reality/py_trees/pull/250>`_

.. code-block:: python

    # Previously tangled in DisplaySnapshotVisitor:
    display_snapshot_visitor.visited.keys()  # blackboard client uuid's (also behaviour uuid's), typing.Set[uuid.UUID]
    display_snapshot_visitor.visited_keys  # blackboard keys, typing.Set[str]
    # Now in SnapshotVisitor:
    snapshot_visitor.visited_blackboard_client_ids  # typing.Set[uuid.UUID]
    snapshot_visitor.visited_blackboard_keys  # typing.Set[str]


1.3.3 (2019-10-15)
------------------
* [blackboard] client ``Blackboard.unregister_key()`` method

1.3.2 (2019-10-15)
------------------
* [blackboard] global ``Blackboard.clear()`` method

1.3.1 (2019-10-15)
------------------
* [blackboard] don't do any copying, just pass handles around, `#239 <https://github.com/splintered-reality/py_trees/pull/239>`_
* [blackboard] client ``exists()`` method, `#238 <https://github.com/splintered-reality/py_trees/pull/238>`_
* [blackboard] global ``Blackboard.set()`` method
* [blackboard] client ``Blackboard.unset()`` method, `#239 <https://github.com/splintered-reality/py_trees/pull/239>`_

1.3.x (2019-10-03)
------------------

**Breaking API**

* [decorators] updated ``EternalGuard`` to accommodate new blackboard variable tracking mechanisms
* [behaviours] blackboard behaviours decoupled - ``CheckBlackboardVariableExists``, ``WaitForBlackboardVariable``
* [behaviours] blackboard behaviours decoupled - ``CheckBlackboardVariableValue``, ``WaitForBlackboardVariableValue``
* [behaviours] blackboard behaviours dropped use of the largely redundant ``ClearingPolicy``
* [visitors] collapsed ``SnapshotVisitor`` and ``WindsOfChangeVisitor`` functionality, `#228 <https://github.com/splintered-reality/py_trees/pull/228>`_

**New Features**

* [blackboard] read/write access configuration for clients on blackboard keys
* [blackboard] log the activity on the blackboard
* [display] dot graphs now have an option to display blackboard variables
* [display] unicode to console the entire blackboard key-value store
* [display] unicode to console the blackboard activity stream
* [visitors] new ``DisplaySnapshotVisitor`` to simplify collection/printing the tree to console, `#228 <https://github.com/splintered-reality/py_trees/pull/228>`_

**Bugfixes**

* [infra] only require test html reports on circle ci builds (saves a dependency requirement), `#229 <https://github.com/splintered-reality/py_trees/pull/229>`_

1.2.2 (2019-08-06)
------------------
* [trees] standalone ``setup()`` method with timer for use on unmanaged trees, `#198 <https://github.com/splintered-reality/py_trees/pull/198>`_
* [examples] fix api in ``skeleton_tree.py``,  `#199 <https://github.com/splintered-reality/py_trees/pull/199>`_

1.2.1 (2019-05-21)
------------------
* [decorators] ``StatusToBlackboard`` reflects the status of its child to the blackboard, `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_
* [decorators] ``EternalGuard`` decorator that continuously guards a subtree (c.f. Unreal conditions), `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_
* [idioms] ``eternal_guard`` counterpart to the decorator whose conditions are behaviours, `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_

1.2.x (2019-04-28)
------------------

**Breaking API**

* [trees] removes the curious looking and unused ``destroy()`` method, `#193 <https://github.com/splintered-reality/py_trees/pull/193>`_
* [display] ``ascii_tree`` -> ``ascii_tree``/``unicode_tree()``, no longer subverts the choice depending on your stdout, `#192 <https://github.com/splintered-reality/py_trees/pull/192>`_
* [display] ``dot_graph`` -> ``dot_tree`` for consistency with the text tree methods, `#192 <https://github.com/splintered-reality/py_trees/pull/192>`_

**New Features**

* [behaviour] ``shutdown()`` method to compliment ``setup()``, `#193 <https://github.com/splintered-reality/py_trees/pull/193>`_
* [decorators] ``StatusToBlackboard`` reflects the status of its child to the blackboard, `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_
* [decorators] ``EternalGuard`` decorator that continuously guards a subtree (c.f. Unreal conditions), `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_
* [display] ``xhtml_tree`` provides an xhtml compatible equivalent to the ``ascii_tree`` representation, `#192 <https://github.com/splintered-reality/py_trees/pull/192>`_
* [idioms] ``eternal_guard`` counterpart to the decorator whose conditions are behaviours, `#195 <https://github.com/splintered-reality/py_trees/pull/195>`_
* [trees] walks the tree calling ``shutdown()`` on each node in its own ``shutdown()`` method, `#193 <https://github.com/splintered-reality/py_trees/pull/193>`_
* [visitors] get a ``finalise()`` method called immediately prior to post tick handlers, `#191 <https://github.com/splintered-reality/py_trees/pull/191>`_

1.1.0 (2019-03-19)
------------------

**Breaking API**

* [display] print_ascii_tree -> ascii_tree, `#178 <https://github.com/splintered-reality/py_trees/pull/178>`_.
* [display] generate_pydot_graph -> dot_graph, `#178 <https://github.com/splintered-reality/py_trees/pull/178>`_.
* [trees] tick_tock(sleep_ms, ..) -> tick_tock(period_ms, ...),  `#182 <https://github.com/splintered-reality/py_trees/pull/182>`_.

**New Features**

* [trees] add missing ``add_visitor()`` method
* [trees] flexible ``setup()`` for children via kwargs
* [trees] convenience method for ascii tree debugging
* [display] highlight the tip in ascii tree snapshots

**Bugfixes**

* [trees] threaded timers for setup (avoids multiprocessing problems)
* [behaviour|composites] bugfix tip behaviour, add tests
* [display] correct first indent when non-zero in ascii_tree
* [display] apply same formatting to root as children in ascii_tree

1.0.7 (2019-xx-yy)
------------------
* [display] optional arguments for generate_pydot_graph

1.0.6 (2019-03-06)
------------------
* [decorators] fix missing root feedback message in ascii graphs

1.0.5 (2019-02-28)
------------------
* [decorators] fix timeout bug that doesn't respect a child's last tick

1.0.4 (2019-02-26)
------------------
* [display] drop spline curves, it's buggy with graphviz 2.38

1.0.3 (2019-02-13)
------------------
* [visitors] winds of change visitor and logging demo

1.0.2 (2019-02-13)
------------------
* [console] fallbacks for unicode chars when (UTF-8) encoding cannot support them

1.0.1 (2018-02-12)
------------------
* [trees] don't use multiprocess on setup if not using timeouts

1.0.0 (2019-01-18)
------------------

**Breaking API**

* [behaviour] setup() no longer returns a boolean, catch exceptions instead, `#143 <https://github.com/stonier/py_trees/issues/143>`_.
* [behaviour] setup() no longer takes timeouts, responsibility moved to BehaviourTree, `#148 <https://github.com/stonier/py_trees/issues/148>`_.
* [decorators] new-style decorators found in py_trees.decorators
* [decorators] new-style decorators stop their running child on completion (SUCCESS||FAILURE)
* [decorators] old-style decorators in py_trees.meta deprecated

**New Features**

* [blackboard] added a method for clearing the entire blackboard (useful for tests)
* [composites] raise TypeError when children's setup methods don't return a bool (common mistake)
* [composites] new parallel policies, SuccessOnAll, SuccessOnSelected
* [decorators] oneshot policies for activating on completion or *successful* completion only
* [meta] behaviours from functions can now automagically generate names

0.8.x (2018-10-18)
------------------

**Breaking API**

* Lower level namespace types no longer exist (PR117_), e.g. :code:`py_trees.Status` -> :code:`py_trees.common.Status`
* Python2 support dropped

**New Features**

* [idioms] 'Pick Up Where You Left Off'
* [idioms] 'OneShot'

0.8.0 (2018-10-18)
------------------
* [infra] shortcuts to types in __init__.py removed (PR117_)
* [bugfix] python3 rosdeps
* [idioms] pick_up_where_you_left_off added

0.7.5 (2018-10-10)
------------------
* [idioms] oneshot added
* [bugfix] properly set/reset parents when replacing/removing children in composites

0.7.0 (2018-09-27)
------------------
* [announce] python3 only support from this point forward
* [announce] now compatible for ros2 projects

0.6.5 (2018-09-19)
------------------
* [bugfix] pick up missing feedback messages in inverters
* [bugfix] eliminate costly/spammy blackboard variable check feedback message

0.6.4 (2018-09-19)
------------------
* [bugfix] replace awkward newlines with spaces in ascii trees

0.6.3 (2018-09-04)
------------------
* [bugfix] don't send the parellel's status to running children, invalidate them instead

0.6.2 (2018-08-31)
------------------
* [bugfix] oneshot now reacts to priority interrupts correctly

0.6.1 (2018-08-20)
------------------
* [bugfix] oneshot no longer permanently modifies the original class

0.6.0 (2018-05-15)
------------------
* [infra] python 2/3 compatibility

0.5.10 (2017-06-17)
-------------------
* [meta] add children monkeypatching for composite imposters
* [blackboard] check for nested variables in WaitForBlackboard

0.5.9 (2017-03-25)
------------------
* [docs] bugfix image links and rewrite the motivation

0.5.8 (2017-03-19)
------------------
* [infra] setup.py tests_require, not test_require

0.5.7 (2017-03-01)
------------------
* [infra] update maintainer email

0.5.5 (2017-03-01)
------------------
* [docs] many minor doc updates
* [meta] bugfix so that imposter now ticks over composite children
* [trees] method for getting the tip of the tree
* [programs] py-trees-render program added

0.5.4 (2017-02-22)
------------------
* [infra] handle pypi/catkin conflicts with install_requires

0.5.2 (2017-02-22)
------------------
* [docs] disable colour when building
* [docs] sidebar headings
* [docs] dont require project installation

0.5.1 (2017-02-21)
------------------
* [infra] pypi package enabled

0.5.0 (2017-02-21)
------------------
* [ros] components moved to py_trees_ros
* [timeout] bugfix to ensure timeout decorator initialises properly
* [docs] rolled over with napolean style
* [docs] sphinx documentation updated
* [imposter] make sure tip() drills down into composites
* [demos] re-organised into modules

0.4.0 (2017-01-13)
------------------
* [trees] add pre/post handlers after setup, just in case setup fails
* [introspection] do parent lookups so you can crawl back up a tree
* [blackboard] permit init of subscriber2blackboard behaviours
* [blackboard] watchers
* [timers] better feedback messages
* [imposter] ensure stop() directly calls the composited behaviour

0.3.0 (2016-08-25)
------------------
* ``failure_is_running decorator`` (meta).

0.2.0 (2016-06-01)
------------------
* do terminate properly amongst relevant classes
* blackboxes
* chooser variant of selectors
* bugfix the decorators
* blackboard updates on change only
* improved dot graph creation
* many bugfixes to composites
* subscriber behaviours
* timer behaviours

0.1.2 (2015-11-16)
------------------
* one shot sequences
* abort() renamed more appropriately to stop()

0.1.1 (2015-10-10)
------------------
* lots of bugfixing stabilising py_trees for the spain field test
* complement decorator for behaviours
* dot tree views
* ascii tree and tick views
* use generators and visitors to more efficiently walk/introspect trees
* a first implementation of behaviour trees in python

.. _PR117: https://github.com/stonier/py_trees/pull/117
