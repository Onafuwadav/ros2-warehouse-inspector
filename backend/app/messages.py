# Messages of the robot's WebSocket /ws/robot, as JSON objects told apart by their "type"

# The robot counts its messages with seq and keeps each one until the backend answers it:
#   {"type": "ack", "seq": 7}                      stored, or already was
#   {"type": "error", "seq": 7, "detail": "..."}   will never be accepted, so drop it
# After a lost connection it sends what is unanswered again in the same order, then "ready"

# seq must not start again during a run, or new reports would look like ones sent twice

# Only after "ready" the backend sends work:
#   {"type": "task", "task": {TaskOut}}
#   {"type": "cancel_task", "task_id": 3}          may come twice for the same task

import uuid
from typing import Annotated, Literal

from pydantic import Field, TypeAdapter

from app.models import Kind, RunStatus, TaskStatus
from app.schemas import (
    BigInt,
    DeliveryData,
    EventData,
    Input,
    InspectionData,
    Int,
    PoseData,
    Stamp,
    Text,
)


class RobotMessage(Input):
    seq: BigInt


class RunStart(RobotMessage):
    type: Literal['run_start']
    run_id: uuid.UUID
    kind: Kind
    # Task that this run carries out, None if it was started on the robot itself
    task_id: Int | None
    stamp: Stamp


class RunEnd(RobotMessage):
    type: Literal['run_end']
    run_id: uuid.UUID
    status: Literal[RunStatus.SUCCEEDED, RunStatus.FAILED, RunStatus.CANCELLED]
    stamp: Stamp


class PoseReport(RobotMessage):
    type: Literal['pose']
    # None between runs, then the position is passed on but not stored
    run_id: uuid.UUID | None
    data: PoseData


class InspectionReport(RobotMessage):
    type: Literal['inspection']
    run_id: uuid.UUID
    data: InspectionData


class DeliveryReport(RobotMessage):
    type: Literal['delivery']
    run_id: uuid.UUID
    data: DeliveryData


class EventReport(RobotMessage):
    type: Literal['event']
    run_id: uuid.UUID
    data: EventData


class TaskReport(RobotMessage):
    type: Literal['task_status']
    task_id: Int
    status: Literal[
        TaskStatus.RUNNING, TaskStatus.SUCCEEDED, TaskStatus.FAILED, TaskStatus.CANCELLED
    ]
    detail: Text = ''


# Everything before this was sent, and this is what the robot is doing now
class Ready(RobotMessage):
    type: Literal['ready']
    run_id: uuid.UUID | None
    task_id: Int | None


Report = PoseReport | InspectionReport | DeliveryReport | EventReport
FromRobot = TypeAdapter(
    Annotated[RunStart | RunEnd | Report | TaskReport | Ready, Field(discriminator='type')]
)
