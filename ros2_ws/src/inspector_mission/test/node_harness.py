# Runs a real node as its own process and acts as the action servers and the operator around it

import pathlib
import select
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

# Only reached when something is broken
TIMEOUT_S = 20.0


# condition to poll and its description -> returns once the condition is true
# Raises AssertionError after TIMEOUT_S
def wait_for(condition, what: str):
    deadline = time.monotonic() + TIMEOUT_S
    while not condition():
        assert time.monotonic() < deadline, f'timed out waiting for {what}'
        time.sleep(0.01)


# Action server where the test decides when goals are accepted and how each one ends
class FakeServer:

    def __init__(self, node, group, action, name: str):
        self.name = name
        self.action = action
        self.goals_asked = 0
        self.reply = GoalResponse.ACCEPT
        self.may_accept = threading.Event()
        self.may_accept.set()
        # Accepted goals in order, and goal index -> how it ends and its result
        self.handles = []
        self.outcomes = {}
        self.server = ActionServer(
            node, action, name, self._run, callback_group=group,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)

    # Ends goal number index with 'succeed', 'abort' or 'canceled' and the given result fields
    def end(self, index: int, how: str, **result):
        self.outcomes[index] = (how, self.action.Result(**result))

    # Waits for goal number index to start, and returns its request
    def goal(self, index: int):
        wait_for(lambda: len(self.handles) > index, f'{self.name} goal {index}')
        return self.handles[index].request

    # Lets goals the test left open return, so the executor can stop
    def release(self):
        self.may_accept.set()
        for index in range(len(self.handles)):
            if index not in self.outcomes:
                self.end(index, 'abort')

    def _on_goal(self, _):
        self.goals_asked += 1
        self.may_accept.wait(TIMEOUT_S)
        return self.reply

    def _run(self, handle):
        index = len(self.handles)
        self.handles.append(handle)
        wait_for(lambda: index in self.outcomes, f'an outcome for {self.name} goal {index}')
        how, result = self.outcomes[index]
        getattr(handle, how)()
        return result


# Action server in a process of its own, so that it can go away in the middle of a goal
class StubServer:

    # name is one that action_server_stub.py knows
    def __init__(self, name: str):
        self.process = subprocess.Popen(
            [sys.executable, str(pathlib.Path(__file__).with_name('action_server_stub.py')), name],
            stdout=subprocess.PIPE, text=True)

    def wait_for_goal(self):
        readable, _, _ = select.select([self.process.stdout], [], [], TIMEOUT_S)
        assert readable, 'timed out waiting for the stub to get a goal'
        assert self.process.stdout.readline() == 'started\n'

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.process.terminate()
        self.process.wait(TIMEOUT_S)
        self.process.stdout.close()


# Starts the node under test, and a node of its own for the fakes and the operator
class Harness:

    # executable with its parameters, and the action the operator sends goals to
    def __init__(self, executable: str, parameters: list, action, name: str):
        arguments = [part for parameter in parameters for part in ('-p', parameter)]
        # First, because if it fails close() never runs to stop the thread below
        self.process = subprocess.Popen([executable, '--ros-args', *arguments])
        rclpy.init()
        self.node = rclpy.create_node('node_under_test_harness')
        self.group = ReentrantCallbackGroup()
        self.client = ActionClient(self.node, action, name, callback_group=self.group)
        self.servers = []
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin)
        self.spinner.start()

    def serve(self, action, name: str) -> FakeServer:
        self.servers.append(FakeServer(self.node, self.group, action, name))
        return self.servers[-1]

    def wait(self, future, what: str):
        wait_for(future.done, what)
        return future.result()

    def send(self, goal):
        assert self.client.wait_for_server(TIMEOUT_S)
        return self.wait(self.client.send_goal_async(goal), 'the goal reply')

    # Repeated because the node rejects goals until it has discovered the fake servers
    def start(self, goal):
        handles = []

        def accepted():
            handles.append(self.send(goal))
            return handles[-1].accepted

        wait_for(accepted, 'an accepted goal')
        return handles[-1]

    def cancel(self, handle):
        self.wait(handle.cancel_goal_async(), 'the cancel reply')

    def result_of(self, handle):
        return self.wait(handle.get_result_async(), 'the result')

    # Raises AssertionError if the node crashed or did not stop when asked to
    def close(self):
        self.process.terminate()
        try:
            assert self.process.wait(TIMEOUT_S) == 0, 'the node did not exit cleanly'
        finally:
            # Does nothing to a process that has ended
            self.process.kill()
            for server in self.servers:
                server.release()
            self.executor.shutdown(TIMEOUT_S)
            self.spinner.join(TIMEOUT_S)
            # The node leaves these behind, where the next test's node would still find them
            for server in self.servers:
                server.server.destroy()
            self.client.destroy()
            self.node.destroy_node()
            rclpy.shutdown()
