import numpy as np

from ..utils import euclidian_distance, find_first_accessible


def return_home_or_finish(robot, set_finishing_status=False):
    """Send the robot back to its initial position, or finish if it is already there."""
    init_pos = (int(robot.init_transform.x), int(robot.init_transform.y))
    if euclidian_distance((int(robot.transform.x), int(robot.transform.y)), init_pos) > robot.treshold_for_target:
        if set_finishing_status:
            robot.status = "finishing"
        robot.target = init_pos
        robot.action_to_perform = None
        robot.last_plan_time = robot.env.step
    else:
        robot.finish()


def takscheck(robot):
    """Undone task (known by the robot, and that it is able to perform) the closest to the map origin, ties broken by x then y : without exchanging anything, the robots that know the same undone tasks pick the same one, so it is used as a meeting point. None if no such task."""
    undone = []
    for art_id, art in robot.belief_space["artifacts"].items():
        if art["status"] not in ("done", "destroyed") and robot.competences.get(art["type"], {}).get("capability", 0) > 0:
            x, y = art["coordinates"][0], art["coordinates"][1]
            undone.append(((x**2 + y**2, x, y), art_id, art))
    if not undone:
        return None
    _, art_id, art = min(undone, key=lambda u: u[0])
    return {"type": art["type"], "coordinates": art["coordinates"], "id": art_id, "needed_robots": art["needed_robots"], "step": art["step"], "discovery_time": art["discovery_time"], "awared": art["awared"]}


def wait_on_task_or_finish(robot):
    """Called when the robot has nothing feasible left to do : as long as it knows an undone task, it does not finish (even if it thinks there are not enough helpers) and goes to wait on the rendezvous task (see rendezvous_task). Otherwise it goes home and finishes."""
    task = takscheck(robot)
    if task is None:
        return_home_or_finish(robot, set_finishing_status=True)
        return
    robot.status = "ready"
    robot.action_to_perform = task
    robot.target = (int(task["coordinates"][0]), int(task["coordinates"][1]))
    robot.last_plan_time = robot.env.step


def last_event_time(robot):
    """Step of the most recent event known by the robot : cell discovery (finite O_discovery), artifact discovery or artifact completion. The artifacts "step" is not used, it is refreshed at each sight."""
    discovery = robot.belief_space["O_discovery"]
    known = discovery[np.isfinite(discovery)]
    times = [float(known.max())] if known.size > 0 else []
    for art in robot.belief_space["artifacts"].values():
        times.append(art["discovery_time"])
        if art["donetime"] is not None:
            times.append(art["donetime"])
    return max(times, default=-np.inf)


def robots_missing_infos(robot):
    """Active robots (see get_active_robot_ids) that, according to the local last_infos_matrix, did not get the robot's infos since its last event. Always empty in blackboard mode (sharing is instantaneous)."""
    if robot.communication_mode != "limited":
        return []
    matrix = robot.belief_space["last_infos_matrix"]
    infos = robot.belief_space["robot_informations"]
    last_event = last_event_time(robot)
    return [r for r in robot.get_active_robot_ids() if r != robot.robot_id and r in infos and matrix[r].get(robot.robot_id, 0) < last_event]


def infos_delivery_points(robot):
    """Communication interest points towards the last known positions of the robots missing the robot's infos : used when nothing else is left to do, so that the robot does not finish with unshared infos."""
    grid = robot.belief_space["occupancy_grid"]
    points = []
    for r in robots_missing_infos(robot):
        position = robot.belief_space["robot_informations"][r]["position"]
        robot_pos = (int(position[0]), int(position[1]))
        if grid[robot_pos] not in robot.traversable_types:
            robot_pos = find_first_accessible(grid, robot_pos, robot.traversable_types)
        points.append({"type": "communication", "coordinates": robot_pos, "needed_robots": 1})
    return points
