"""Offline regression tests; no ROS installation or hardware required."""
import sys
import types
import unittest
from unittest.mock import patch
from pathlib import Path
import importlib.util


def module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m


class Future:
    def __init__(self):
        self.callbacks = []
    def add_done_callback(self, cb):
        self.callbacks.append(cb)
    def result(self):
        return self.value
    def resolve(self, value):
        self.value = value
        for cb in self.callbacks:
            cb(self)


class Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result = Future()
        self.cancel = Future()
        self.cancel_calls = 0
    def get_result_async(self):
        return self.result
    def cancel_goal_async(self):
        self.cancel_calls += 1
        return self.cancel


class ActionClient:
    def __init__(self, *args):
        self.goals = []
        self.available = True
    def wait_for_server(self, **kwargs):
        return self.available
    def send_goal_async(self, goal, feedback_callback):
        future = Future()
        self.goals.append((future, feedback_callback))
        return future


class Node:
    def get_logger(self):
        return types.SimpleNamespace(error=lambda msg: None)


with patch.dict(sys.modules):
    module('rclpy.node', Node=Node)
    module('rclpy.action', ActionClient=ActionClient)
    module('okmr_msgs.action', Movement=types.SimpleNamespace(Goal=type('Goal', (), {})))
    module('okmr_msgs.msg', MovementCommand=object)
    module('action_msgs.msg', GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5))

    spec = importlib.util.spec_from_file_location('candidate_movement', Path(__file__).resolve().parents[1] / 'okmr_automated_planner' / 'movement_command_action_client.py')
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)


class Tests(unittest.TestCase):
    def setUp(self):
        self.client = mod.MovementCommandActionClient(Node())
        self.events = []
    def send(self, label):
        return self.client.send_movement_command(object(), on_success=lambda: self.events.append(label+' success'), on_failure=lambda: self.events.append(label+' failure'))
    def accept(self, index, accepted=True):
        handle = Handle(accepted)
        self.client.action_client.goals[index][0].resolve(handle)
        return handle
    def test_success(self):
        self.assertTrue(self.send('a'))
        h = self.accept(0)
        h.result.resolve(types.SimpleNamespace(status=4))
        self.assertEqual(self.events, ['a success'])
        self.assertFalse(self.client.is_active)
    def test_rejection_falls_back_to_failure(self):
        self.send('a')
        self.accept(0, False)
        self.assertEqual(self.events, ['a failure'])
    def test_stale_result_does_not_complete_new_goal(self):
        self.send('a'); a = self.accept(0)
        self.send('b'); b = self.accept(1)
        a.result.resolve(types.SimpleNamespace(status=6))
        self.assertTrue(self.client.is_active)
        self.assertEqual(self.events, [])
        b.result.resolve(types.SimpleNamespace(status=4))
        self.assertEqual(self.events, ['b success'])
    def test_cancel_pending_goal(self):
        self.send('a')
        self.assertTrue(self.client.cancel_movement())
        h = self.accept(0)
        self.assertEqual(h.cancel_calls, 1)
        h.cancel.resolve(types.SimpleNamespace(return_code=0))
        self.assertTrue(self.client.is_active)
        h.result.resolve(types.SimpleNamespace(status=5))
        self.assertEqual(self.events, [])
        self.assertFalse(self.client.is_active)
    def test_cleanup_ignores_late_callbacks(self):
        self.send('a'); h = self.accept(0)
        self.client.cleanup()
        self.assertEqual(h.cancel_calls, 1)
        h.result.resolve(types.SimpleNamespace(status=6))
        self.assertEqual(self.events, [])
    def test_feedback_registered_at_send(self):
        self.client.send_movement_command(object(), on_feedback=self.events.append)
        self.client.action_client.goals[0][1](types.SimpleNamespace(feedback='progress'))
        self.assertEqual(self.events, ['progress'])
    def test_unavailable_server(self):
        self.client.action_client.available = False
        self.assertFalse(self.send('a'))
        self.assertFalse(self.client.is_active)
    def test_late_acceptance_is_cancelled(self):
        self.send('a'); self.send('b')
        a = self.accept(0)
        self.assertEqual(a.cancel_calls, 1)
        b = self.accept(1)
        b.result.resolve(types.SimpleNamespace(status=4))
        self.assertEqual(self.events, ['b success'])

if __name__ == '__main__':
    unittest.main(verbosity=2)
