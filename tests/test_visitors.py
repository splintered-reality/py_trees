#!/usr/bin/env python
#
# License: BSD
#   https://raw.githubusercontent.com/splintered-reality/py_trees/devel/LICENSE
#

##############################################################################
# Imports
##############################################################################

import py_trees
import py_trees.console as console

##############################################################################
# Logging Level
##############################################################################

py_trees.logging.level = py_trees.logging.Level.DEBUG
logger = py_trees.logging.Logger("Tests")


##############################################################################
# Helpers
##############################################################################


def create_fffrrs_repeat_status_queue(name: str) -> py_trees.behaviours.StatusQueue:
    return py_trees.behaviours.StatusQueue(
        name=name,
        queue=[
            py_trees.common.Status.FAILURE,
            py_trees.common.Status.FAILURE,
            py_trees.common.Status.FAILURE,
            py_trees.common.Status.RUNNING,
            py_trees.common.Status.RUNNING,
            py_trees.common.Status.SUCCESS,
        ],
        eventually=None,
    )


##############################################################################
# Tests
##############################################################################


def test_snapshot_visitor() -> None:
    console.banner("Snapshot Visitor")

    root = py_trees.composites.Selector(name="Selector", memory=False)
    a = create_fffrrs_repeat_status_queue(name="A")
    b = create_fffrrs_repeat_status_queue(name="B")
    c = py_trees.behaviours.StatusQueue(
        name="C",
        queue=[
            py_trees.common.Status.RUNNING,
            py_trees.common.Status.RUNNING,
            py_trees.common.Status.RUNNING,
        ],
        eventually=py_trees.common.Status.SUCCESS,
    )
    root.add_child(a)
    root.add_child(b)
    root.add_child(c)
    print(py_trees.display.unicode_tree(root))

    debug_visitor = py_trees.visitors.DebugVisitor()
    snapshot_visitor = py_trees.visitors.SnapshotVisitor()

    for i, result in zip(range(1, 5), [True, False, False, True], strict=False):
        py_trees.tests.tick_tree(root, i, i, visitors=[debug_visitor, snapshot_visitor], print_snapshot=True)
        print("--------- Assertions ---------\n")
        print(f"snapshot_visitor.changed == {result}")
        assert snapshot_visitor.changed is result

    print("Done")


def test_snapshot_visitor_reports_remapped_keys() -> None:
    console.banner("Snapshot Visitor Remapped Keys")
    root = py_trees.behaviours.Success(name="Success")
    client = root.attach_blackboard_client()
    client.register_key(key="local", access=py_trees.common.Access.WRITE, remap_to="/global")
    client.register_key(key="plain", access=py_trees.common.Access.READ)
    tree = py_trees.trees.BehaviourTree(root)
    snapshot_visitor = py_trees.visitors.SnapshotVisitor()
    tree.visitors.append(snapshot_visitor)

    tree.tick()

    assert snapshot_visitor.visited_blackboard_keys == {"/global", "/plain"}


def test_snapshot_visitor_reports_for_each_keys() -> None:
    console.banner("Snapshot Visitor ForEach Keys")
    py_trees.blackboard.Blackboard.clear()
    py_trees.blackboard.Blackboard.set("waypoints", ["dock", "door"])
    root = py_trees.decorators.ForEach(
        name="ForEach",
        child=py_trees.behaviours.Success(name="Success"),
        source_key="waypoints",
        target_key="target",
    )
    tree = py_trees.trees.BehaviourTree(root)
    snapshot_visitor = py_trees.visitors.SnapshotVisitor()
    tree.visitors.append(snapshot_visitor)

    tree.tick()

    assert snapshot_visitor.visited_blackboard_keys == {"/waypoints", "/target"}
    assert snapshot_visitor.visited_blackboard_client_ids == {root.blackboard.id()}
