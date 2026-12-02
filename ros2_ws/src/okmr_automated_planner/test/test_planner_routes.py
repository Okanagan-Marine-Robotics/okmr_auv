"""Exercise the production factory and callbacks with simulated ROS services and goals."""
from pathlib import Path
import unittest
from unittest.mock import MagicMock, patch

from okmr_msgs.msg import BoundingBox, MissionCommand
from okmr_automated_planner.state_machine_factory import StateMachineFactory


CONFIGS = Path(__file__).resolve().parents[1] / "state_machine_configs"
ROOT_MODULE = "okmr_automated_planner.state_machines.root_state_machine"


class PlannerRoutes(unittest.TestCase):
    def build(self, folder):
        node = MagicMock()
        params = {"state_timeout_check_period": 0.1}
        node.declare_ros2_parameter.side_effect = lambda key, value, description: params.update({key: value})
        node.get_parameter.side_effect = lambda key: MagicMock(value=params[key])
        node.get_clock.return_value.now.return_value.__sub__.return_value.nanoseconds = 0
        self.node = node
        client = patch("okmr_automated_planner.base_state_machine.MovementCommandActionClient")
        self.addCleanup(client.stop)
        client.start().side_effect = lambda _: MagicMock()
        return StateMachineFactory.createMachineFromConfig("root.yaml", node, str(CONFIGS / folder))

    def begin(self, root):
        root.initialize()
        self.assertEqual(root.state, "waiting_for_mission_start")
        root.mission_command_callback(MissionCommand(command=MissionCommand.START_MISSION))
        self.assertEqual(root.state, "enabling_subsystems")
        future = MagicMock()
        future.result.return_value.success = True
        root.check_subsystem_enable_success(future)
        self.assertEqual(root.state, "sinking_start")

    def resolve(self, machine, success=True):
        callback = "on_success" if success else "on_failure"
        machine.movement_client.send_movement_command.call_args.kwargs[callback]()

    @patch(ROOT_MODULE + ".time.sleep")
    def test_competition_reaches_done(self, _sleep):
        root = self.build("competition")
        self.begin(root)
        visited = []
        while root.state != "done":
            self.assertNotIn(root.state, visited, "Competition route looped")
            visited.append(root.state)
            self.resolve(root)
        self.assertEqual(visited[-2:], ["pass_gate", "surface"])
        self.assertIn("return_home", visited)
        root.movement_client.cleanup.assert_called_once()

    def test_failed_competition_movement_aborts(self):
        root = self.build("competition")
        self.begin(root)
        self.resolve(root)
        self.assertEqual(root.state, "gate")
        self.resolve(root, success=False)
        self.assertEqual(root.state, "aborted")

    def test_dev_gate_and_surface(self):
        root = self.build("dev")
        self.begin(root)
        self.resolve(root)
        gate = root.current_sub_machine
        search = gate.current_sub_machine
        self.assertEqual(search.state, "scanning_cw")
        box = BoundingBox()
        box.x_coordinate, box.y_coordinate = 300.0, 220.0
        box.box_width, box.box_height = 40.0, 40.0
        search.detection_callback(box)
        self.assertEqual(search.state, "following_detection")
        self.resolve(search)
        self.assertEqual(gate.state, "approaching_gate")
        self.resolve(gate)
        self.assertEqual(gate.state, "passing_gate")
        self.resolve(gate)
        self.assertEqual(root.state, "surfacing")
        self.resolve(root)
        self.assertEqual(root.state, "done")

    def test_kill_during_nested_gate_search(self):
        root = self.build("dev")
        self.begin(root)
        self.resolve(root)
        gate = root.current_sub_machine
        search = gate.current_sub_machine
        root.mission_command_callback(MissionCommand(command=MissionCommand.KILL_MISSION))
        self.assertEqual([m.state for m in (root, gate, search)], ["aborted"] * 3)
        search.movement_client.cleanup.assert_called_once()


if __name__ == "__main__":
    unittest.main()
