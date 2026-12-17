"""Send planner movement goals to the navigator and track callbacks per goal."""
from rclpy.node import Node
from rclpy.action import ActionClient
from okmr_msgs.action import Movement
from okmr_msgs.msg import MovementCommand
from action_msgs.msg import GoalStatus
from dataclasses import dataclass
from typing import Callable, Optional


@dataclass
class _Request:
    success: Optional[Callable] = None
    failure: Optional[Callable] = None
    acceptance: Optional[Callable] = None
    rejection: Optional[Callable] = None
    feedback: Optional[Callable] = None
    handle: object = None
    cancel_requested: bool = False
    cancel_acceptance: Optional[Callable] = None
    cancel_rejection: Optional[Callable] = None
    cancel_sent: bool = False


class MovementCommandActionClient:
    def __init__(self, node: Node):
        self.node = node
        self.action_client = ActionClient(node, Movement, 'movement_command')
        self._request = None

    @property
    def current_goal_handle(self):
        return self._request.handle if self._request else None

    @property
    def is_active(self):
        return self._request is not None

    def is_movement_active(self):
        return self.is_active

    def _invoke(self, callback, *args):
        if callback:
            try:
                callback(*args)
            except Exception as exc:
                self.node.get_logger().error(f'Movement callback failed: {exc}')

    def send_movement_command(self, movement_command: MovementCommand,
                              on_success=None, on_failure=None, on_acceptance=None,
                              on_rejection=None, on_feedback=None):
        if not self.action_client.wait_for_server(timeout_sec=0.5):
            self.node.get_logger().error('Movement action server not available')
            return False  # caller handles synchronous send failure
        previous = self._request
        request = _Request(on_success, on_failure, on_acceptance, on_rejection, on_feedback)
        goal = Movement.Goal()
        goal.command_msg = movement_command
        self._request = request
        try:
            future = self.action_client.send_goal_async(
                goal, feedback_callback=lambda msg: self._feedback(request, msg))
        except Exception as exc:
            self._request = previous
            self.node.get_logger().error(f'Movement send failed: {exc}')
            return False
        # The navigator handles accepted-goal preemption. A previous pending
        # acceptance is cancelled when received, and its callbacks are ignored.
        if previous is not None and previous.handle is None:
            previous.cancel_requested = True
        future.add_done_callback(lambda f: self._goal_response(request, f))
        return True

    def _finish(self, request, callback):
        if self._request is not request:
            return
        self._request = None  # clear before callback, which may send next goal
        self._invoke(callback)

    def _goal_response(self, request, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.node.get_logger().error(f'Movement goal response failed: {exc}')
            self._finish(request, request.failure)
            return
        if not handle.accepted:
            self._finish(request, request.rejection or request.failure)
            return
        request.handle = handle
        if self._request is not request or request.cancel_requested:
            self._send_cancel(request)
            if self._request is not request:
                return
        else:
            self._invoke(request.acceptance)
        try:
            handle.get_result_async().add_done_callback(
                lambda f: self._result(request, f))
        except Exception as exc:
            self.node.get_logger().error(f'Movement result request failed: {exc}')
            self._send_cancel(request)
            self._finish(request, request.failure)

    def _result(self, request, future):
        if self._request is not request:
            return
        try:
            response = future.result()
            if request.cancel_requested and response.status == GoalStatus.STATUS_CANCELED:
                self._finish(request, None)
                return
            succeeded = response.status == GoalStatus.STATUS_SUCCEEDED
        except Exception as exc:
            self.node.get_logger().error(f'Movement result failed: {exc}')
            succeeded = False
        self._finish(request, request.success if succeeded else request.failure)

    def _feedback(self, request, message):
        if self._request is request and not request.cancel_requested:
            self._invoke(request.feedback, message.feedback)

    def cancel_movement(self, on_cancel_acceptance=None, on_cancel_rejection=None):
        request = self._request
        if request is None:
            return False
        request.cancel_acceptance = on_cancel_acceptance
        request.cancel_rejection = on_cancel_rejection
        request.cancel_requested = True
        if request.handle is not None:
            self._send_cancel(request)
        return True

    def _send_cancel(self, request):
        if request.cancel_sent:
            return
        request.cancel_sent = True
        try:
            request.handle.cancel_goal_async().add_done_callback(
                lambda f: self._cancel_response(request, f))
        except Exception as exc:
            self.node.get_logger().error(f'Movement cancel failed: {exc}')
            request.cancel_sent = request.cancel_requested = False
            if self._request is request:
                self._invoke(request.cancel_rejection)

    def _cancel_response(self, request, future):
        try:
            accepted = future.result().return_code == 0
        except Exception:
            accepted = False
        if self._request is not request:
            return
        if accepted:
            # Cancellation acceptance only acknowledges the request. A result ends the goal.
            self._invoke(request.cancel_acceptance)
        else:
            request.cancel_sent = request.cancel_requested = False
            self._invoke(request.cancel_rejection)

    def cleanup(self):
        request = self._request
        self._request = None  # invalidate callbacks before asynchronous cancel
        if request is not None:
            request.cancel_requested = True
            if request.handle is not None:
                self._send_cancel(request)
