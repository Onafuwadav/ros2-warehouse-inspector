# Robots, and the warehouse they work in

from fastapi import APIRouter, Depends
from sqlalchemy import select

from app.dependencies import HubDep, SessionDep, WarehouseDep, get_user
from app.models import Robot
from app.schemas import RobotOut, StationOut, WarehouseOut, WaypointOut

router = APIRouter(tags=['robots'], dependencies=[Depends(get_user)])


@router.get('/robots')
async def list_robots(session: SessionDep, hub: HubDep) -> list[RobotOut]:
    robots = await session.scalars(select(Robot).order_by(Robot.id))
    return [
        RobotOut(
            id=robot.id,
            name=robot.name,
            online=hub.robot(robot.id) is not None,
            last_seen_at=robot.last_seen_at,
        )
        for robot in robots
    ]


@router.get('/warehouse')
async def get_warehouse(warehouse: WarehouseDep) -> WarehouseOut:
    return WarehouseOut(
        shelves=warehouse.shelves,
        waypoints=[WaypointOut(**waypoint) for waypoint in warehouse.waypoints],
        stations=[
            StationOut(name=name, x=x, y=y, yaw=yaw)
            for name, (x, y, yaw) in warehouse.stations.items()
        ],
        colours=warehouse.colours,
    )
