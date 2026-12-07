// Plans one object move. The robot backs away from its start pose if it has to, drives to a staging
// pose behind the object, then pushes the object in a straight line to its target.
import {
  PLANNER_MAX_EXPANSIONS,
  ROBOT_LENGTH,
  ROBOT_START_TOP_LEFT_X_CM,
  ROBOT_START_TOP_LEFT_Y_CM,
  ROBOT_WIDTH,
  TABLE_LENGTH,
  TABLE_WIDTH,
} from '../constants';
import { distance, dot, rotate } from '../geometry';
import { DetectedObject, ObjectPosition, Point } from '../types';
import { planApproach, prepareApproachStart, waypointsForApproach } from './approachPath';
import { configurationClearance } from './configurationGrid';
import { searchHeldMove, simplifyHeldWaypoints } from './heldPush';
import { PlannedRoute, PushCandidate, RobotWaypoint } from './planTypes';
import { configurationCells, robotPolygonFree, toCm, toCmPoint } from './robotGeometry';

const START: Point = {
  x: ROBOT_START_TOP_LEFT_X_CM + ROBOT_LENGTH / 2,
  y: ROBOT_START_TOP_LEFT_Y_CM + ROBOT_WIDTH / 2,
};

export const INITIAL_ROBOT_POSE: RobotWaypoint = { xCm: START.x, yCm: START.y, headingRad: 0 };

export function planObjectMove(
  objects: DetectedObject[],
  selectedId: string,
  positions: ObjectPosition[],
  robotStart: RobotWaypoint = INITIAL_ROBOT_POSE,
  releasedObjectId?: string,
): PlannedRoute {
  const selected = objects.find((object) => object.id === selectedId);
  const destination = positions.find((position) => position.id === selectedId);
  const empty: PlannedRoute = { status: 'no-path', approach: [], robot: [], object: [] };
  if (!selected || !destination) return empty;

  const sourcePolygon = toCm(selected.polygon);
  const sourceCentroid = toCmPoint(selected.centroid);
  const goal = {
    x: sourceCentroid.x + destination.dx * TABLE_LENGTH,
    y: sourceCentroid.y + destination.dy * TABLE_WIDTH,
  };
  const selectedSpan = sourcePolygon.reduce(
    (longest, first) => Math.max(longest, ...sourcePolygon.map((second) => distance(first, second))),
    0,
  );
  const blocked = configurationCells(objects, selectedId, configurationClearance(selectedSpan));
  const otherObjects = objects.filter((object) => object.id !== selectedId);
  const otherPolygons = otherObjects.map((object) => toCm(object.polygon));
  const allPolygons = [sourcePolygon, ...otherPolygons];
  const releasedIndex = otherObjects.findIndex((object) => object.id === releasedObjectId);
  const releasedPolygon = releasedIndex >= 0 ? otherPolygons[releasedIndex] : null;
  const approachStart = prepareApproachStart(robotStart, allPolygons, releasedPolygon);
  if (!approachStart) return empty;

  const goalDirection = { x: goal.x - sourceCentroid.x, y: goal.y - sourceCentroid.y };
  const goalDistance = Math.hypot(goalDirection.x, goalDirection.y);
  if (goalDistance < 1e-8) return empty;
  // One push heading is used, straight from the object toward its target.
  const heading = Math.atan2(goalDirection.y, goalDirection.x);
  const candidate = pushCandidate(sourcePolygon, sourceCentroid, heading, allPolygons);
  if (!candidate) return empty;
  const approach = planApproach(candidate.staging, candidate.heading, allPolygons, approachStart);
  if (!approach) return empty;
  const result = searchHeldMove(candidate, goal, otherPolygons, blocked, PLANNER_MAX_EXPANSIONS);
  if (!result.poses) {
    return result.expansions >= PLANNER_MAX_EXPANSIONS
      ? { status: 'search-limit', approach: [], robot: [], object: [] }
      : empty;
  }
  const approachWaypoints = waypointsForApproach(approach, robotStart.headingRad, approachStart.length - 1);
  const originalHeldWaypoints = result.poses.map((pose) => ({
    xCm: pose.x,
    yCm: pose.y,
    headingRad: pose.heading,
  }));
  const held = simplifyHeldWaypoints(originalHeldWaypoints, candidate, otherPolygons, blocked);
  return {
    status: 'found',
    approach,
    robot: held.robot,
    object: held.object,
    waypoints: [...approachWaypoints, ...held.waypoints.slice(1)],
    captureWaypointIndex: approachWaypoints.length - 1,
  };
}

// The staging pose behind the object for a push along heading, or null when the robot front would miss
// the object's rear face or the staging pose collides.
function pushCandidate(
  sourcePolygon: Point[],
  sourceCentroid: Point,
  heading: number,
  allPolygons: Point[][],
): PushCandidate | null {
  const direction = { x: Math.cos(heading), y: Math.sin(heading) };
  const rear = Math.min(...sourcePolygon.map((point) => dot(point, direction)));
  const rearOffsets = sourcePolygon
    .filter((point) => dot(point, direction) <= rear + 1e-6)
    .map((point) => -(point.x - sourceCentroid.x) * direction.y + (point.y - sourceCentroid.y) * direction.x);
  if (Math.min(...rearOffsets) > ROBOT_WIDTH / 2 || Math.max(...rearOffsets) < -ROBOT_WIDTH / 2) return null;
  const centerProjection = dot(sourceCentroid, direction);
  const staging = {
    x: sourceCentroid.x + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.x,
    y: sourceCentroid.y + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.y,
  };
  if (!robotPolygonFree({ ...staging, heading }, allPolygons)) return null;
  const localObject = sourcePolygon.map((point) =>
    rotate({ x: point.x - staging.x, y: point.y - staging.y }, -heading),
  );
  const localCentroid = rotate({ x: sourceCentroid.x - staging.x, y: sourceCentroid.y - staging.y }, -heading);
  return { heading, staging, localObject, localCentroid };
}
