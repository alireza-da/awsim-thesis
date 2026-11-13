using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
using ROS2;
using Awsim.Common;
using Awsim.Usecase.TrafficSimulation;

namespace CavV2X
{
    /// <summary>
    /// Publishes each NPC's own short-term PLAN as autoware_perception_msgs/PredictedObjects
    /// on /awsim/ground_truth/plans: the trajectory AWSIM's NPC logic will produce over the
    /// next few seconds if nothing in its environment changes.
    ///
    /// This is the raw material for an informative HONEST intent (Wang et al. Def. 2):
    /// an NPC can truthfully announce what it intends to do, not merely its physical limits.
    ///
    /// How the plan is made. AWSIM's NPC speed logic is deterministic given one input, the
    /// distance to the nearest stop point (front vehicle, red/yellow light, yield point):
    /// NpcVehicleDecisionStep picks a speed mode from stopping-distance thresholds and
    /// NpcVehicleControlStep moves the speed towards that mode's target at that mode's rate.
    /// This component forward-simulates exactly that logic, with
    ///   * stop points FROZEN where they are now (a red light stays red, a front vehicle stays put),
    ///   * the path along the NPC's own FollowingLanes waypoints,
    ///   * IsTurning re-evaluated along the path with the cognition step's rule
    ///     (more than 45 deg of heading change within the next 40 m).
    /// The plan is therefore wrong exactly when the world changes (light turns green, the front
    /// vehicle moves off, a yield clears): honest, but not clairvoyant.
    ///
    /// AWSIM internals are read by reflection (TrafficSimulator._npcVehicleSimulator and
    /// _vehicleConfig; NpcVehicleDecisionStep's private stop-distance helpers) so upstream code
    /// stays untouched. If AWSIM renames them, this logs one error and disables itself.
    ///
    /// Message layout. object_id is encoded exactly as in ActorStatePublisher (byte 0 = kind 2,
    /// bytes 12..15 = NPC id). initial_pose/twist: the NPC's current pose and speed;
    /// initial_acceleration.x: the planned acceleration right now. predicted_paths[0]
    /// (confidence 1): poses of the NPC's FRONT-CENTRE point every time_step from the stamp to the
    /// horizon; consecutive distances / time_step give the planned speed profile.
    /// predicted_paths[1] (confidence 0.5): the RELEASED profile — the same logic with every stop
    /// point removed (light turns green, front vehicle drives off, yield clears now). It bounds the
    /// plan from above: the NPC cannot go faster than this unless its speed limit rises.
    /// </summary>
    [DefaultExecutionOrder(1000)]
    public class NpcPlanPublisher : MonoBehaviour
    {
        [SerializeField] string _topic = "/awsim/ground_truth/plans";
        [SerializeField] string _frameId = "map";
        [SerializeField, Range(0.5f, 20f)] float _publishHz = 5f;
        [SerializeField, Tooltip("Plan length in seconds.")] float _horizon = 5f;
        [SerializeField, Tooltip("Seconds between published poses.")] float _timeStep = 0.2f;
        [SerializeField, Tooltip("Internal integration step in seconds.")] float _simStep = 0.02f;

        // NpcVehicleDecisionStep constants (private const upstream; read by reflection when possible).
        float _minStopDistance = 1.5f;
        float _minFrontVehicleDistance = 4f;
        const float TurnLookahead = 40f;
        const float TurnAngleThreshold = 45f;

        readonly QosSettings _qos = new QosSettings(ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE,
                                                    DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE,
                                                    HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 5);

        IPublisher<autoware_perception_msgs.msg.PredictedObjects> _publisher;
        TrafficSimulator _trafficSimulator;
        NpcVehicleSimulator _simulator;
        NpcVehicleConfig _config;
        MethodInfo _trafficLightDistance, _yieldingDistance;
        bool _failed;
        double _nextPublish;

        void FixedUpdate()
        {
            if (_failed || !Ready())
                return;
            double now = Time.fixedTimeAsDouble;
            if (now + 0.5 * Time.fixedDeltaTime >= _nextPublish)
            {
                Publish();
                double period = 1.0 / _publishHz;
                _nextPublish += period;
                if (_nextPublish <= now)
                    _nextPublish = now + period;
            }
        }

        bool Ready()
        {
            if (_publisher != null && _simulator != null)
                return true;
            try
            {
                if (_trafficSimulator == null)
                    _trafficSimulator = FindFirstObjectByType<TrafficSimulator>();
                if (_trafficSimulator == null)
                    return false;                                      // scene without traffic
                const BindingFlags inst = BindingFlags.Instance | BindingFlags.NonPublic;
                const BindingFlags stat = BindingFlags.Static | BindingFlags.NonPublic;
                _simulator = typeof(TrafficSimulator).GetField("_npcVehicleSimulator", inst)?.GetValue(_trafficSimulator) as NpcVehicleSimulator;
                if (_simulator == null)
                    return false;                                      // not initialised yet
                _config = (NpcVehicleConfig)typeof(TrafficSimulator).GetField("_vehicleConfig", inst).GetValue(_trafficSimulator);
                _trafficLightDistance = typeof(NpcVehicleDecisionStep).GetMethod("CalculateTrafficLightDistance", stat)
                                        ?? throw new MissingMethodException("NpcVehicleDecisionStep.CalculateTrafficLightDistance");
                _yieldingDistance = typeof(NpcVehicleDecisionStep).GetMethod("CalculateYieldingDistance", stat)
                                    ?? throw new MissingMethodException("NpcVehicleDecisionStep.CalculateYieldingDistance");
                var stop = typeof(NpcVehicleDecisionStep).GetField("_minStopDistance", stat);
                var front = typeof(NpcVehicleDecisionStep).GetField("_minFrontVehicleDistance", stat);
                if (stop != null) _minStopDistance = (float)stop.GetValue(null);
                if (front != null) _minFrontVehicleDistance = (float)front.GetValue(null);

                _publisher = AwsimRos2Node.CreatePublisher<autoware_perception_msgs.msg.PredictedObjects>(_topic, _qos.GetQosProfile());
                Debug.Log($"[CavV2X] NpcPlanPublisher publishing {_topic} at {_publishHz} Hz " +
                          $"(horizon {_horizon} s, step {_timeStep} s; accel {_config.Acceleration}, decel {_config.Deceleration}/" +
                          $"{_config.SuddenDeceleration}/{_config.AbsoluteDeceleration})");
                return true;
            }
            catch (Exception e)
            {
                _failed = true;
                Debug.LogError($"[CavV2X] NpcPlanPublisher disabled: {e.Message}");
                return false;
            }
        }

        void Publish()
        {
            var mgrs = MgrsPosition.Instance != null ? MgrsPosition.Instance.Mgrs.Position : Vector3.zero;
            var objects = new List<autoware_perception_msgs.msg.PredictedObject>();
            foreach (var state in _simulator.VehicleStates)
            {
                if (state?.Vehicle == null || state.ShouldDespawn || state.FollowingLanes.Count == 0)
                    continue;
                objects.Add(ToMessage(state, mgrs));
            }
            var msg = new autoware_perception_msgs.msg.PredictedObjects
            {
                Header = new std_msgs.msg.Header { Frame_id = _frameId },
                Objects = objects.ToArray(),
            };
            AwsimRos2Node.UpdateROSClockTime(msg.Header.Stamp);
            _publisher.Publish(msg);
        }

        // ---------------------------------------------------------------- planning

        /// <summary>Front-centre path: current front centre, then the remaining waypoints of every following lane.</summary>
        static List<Vector3> PathOf(NpcVehicleInternalState s)
        {
            var path = new List<Vector3> { s.FrontCenterPosition };
            for (int li = 0; li < s.FollowingLanes.Count; li++)
            {
                var wps = s.FollowingLanes[li].Waypoints;
                for (int wi = li == 0 ? s.WaypointIndex : 0; wi < wps.Length; wi++)
                    if ((wps[wi] - path[path.Count - 1]).sqrMagnitude > 1e-4f)
                        path.Add(wps[wi]);
            }
            return path;
        }

        float StopDistance(NpcVehicleInternalState s)
        {
            float speed = s.Speed;
            float sudden = Stoppable(speed, _config.SuddenDeceleration) + 2 * _minStopDistance;
            float front = OnlyGreaterThan(s.DistanceToFrontVehicle - _minFrontVehicleDistance, -_minFrontVehicleDistance);
            float light = (float)_trafficLightDistance.Invoke(null, new object[] { s, sudden });
            float yield = (float)_yieldingDistance.Invoke(null, new object[] { s });
            return Mathf.Min(front, light, yield);
        }

        static float Stoppable(float v, float decel) => OnlyGreaterThan(v * v / 2f / decel, 0f);
        static float OnlyGreaterThan(float value, float min) => value >= min ? value : float.MaxValue;

        NpcVehicleSpeedMode Mode(float speed, float distanceToStop, bool turning)
        {
            // Same thresholds as NpcVehicleDecisionStep.UpdateSpeedMode.
            float absolute = Stoppable(speed, _config.AbsoluteDeceleration) + _minStopDistance;
            float sudden = Stoppable(speed, _config.SuddenDeceleration) + 2 * _minStopDistance;
            float stop = Stoppable(speed, _config.Deceleration) + 3 * _minStopDistance;
            float slow = stop + 4 * _minStopDistance;
            if (distanceToStop <= absolute) return NpcVehicleSpeedMode.AbsoluteStop;
            if (distanceToStop <= sudden) return NpcVehicleSpeedMode.SuddenStop;
            if (distanceToStop <= stop) return NpcVehicleSpeedMode.Stop;
            if (distanceToStop <= slow || turning) return NpcVehicleSpeedMode.Slow;
            return NpcVehicleSpeedMode.Normal;
        }

        void TargetAndRate(NpcVehicleSpeedMode mode, float speedLimit, out float target, out float rate)
        {
            // Same table as NpcVehicleControlStep.UpdateSpeed.
            switch (mode)
            {
                case NpcVehicleSpeedMode.Normal: target = speedLimit; rate = _config.Acceleration; break;
                case NpcVehicleSpeedMode.Slow: target = Mathf.Min(NpcVehicleConfig.SlowSpeed, speedLimit); rate = _config.Deceleration; break;
                case NpcVehicleSpeedMode.SuddenStop: target = 0f; rate = _config.SuddenDeceleration; break;
                case NpcVehicleSpeedMode.AbsoluteStop: target = 0f; rate = _config.AbsoluteDeceleration; break;
                default: target = 0f; rate = _config.Deceleration; break;
            }
        }

        /// <summary>Simulates the NPC's decision + control law along its path; returns front-centre poses every _timeStep.</summary>
        List<(Vector3 pos, Vector3 dir)> Plan(NpcVehicleInternalState s, bool released, out float plannedAccel)
        {
            var path = PathOf(s);
            var cum = new float[path.Count];
            for (int i = 1; i < path.Count; i++)
                cum[i] = cum[i - 1] + Vector3.Distance(path[i - 1], path[i]);
            var laneEnd = new List<(float end, float limit)>();
            {
                // arc length at which each following lane ends, for the speed limit in force
                float acc = 0f;
                var prev = s.FrontCenterPosition;
                for (int li = 0; li < s.FollowingLanes.Count; li++)
                {
                    var wps = s.FollowingLanes[li].Waypoints;
                    for (int wi = li == 0 ? s.WaypointIndex : 0; wi < wps.Length; wi++)
                    {
                        acc += Vector3.Distance(prev, wps[wi]);
                        prev = wps[wi];
                    }
                    laneEnd.Add((acc, s.FollowingLanes[li].SpeedLimit));
                }
            }

            float d0 = released ? float.MaxValue : StopDistance(s);
            float v = s.Speed, x = 0f;
            plannedAccel = 0f;
            var poses = new List<(Vector3, Vector3)>();
            int steps = Mathf.RoundToInt(_horizon / _timeStep);
            int sub = Mathf.Max(1, Mathf.RoundToInt(_timeStep / _simStep));
            float h = _timeStep / sub;
            poses.Add(PoseAt(path, cum, 0f));
            for (int k = 0; k < steps; k++)
            {
                for (int j = 0; j < sub; j++)
                {
                    float dStop = d0 >= float.MaxValue * 0.5f ? float.MaxValue : d0 - x;
                    if (dStop < -_minFrontVehicleDistance) dStop = float.MaxValue;   // passed it (OnlyGreaterThan)
                    var mode = Mode(v, dStop, Turning(path, cum, x));
                    float limit = laneEnd.Count > 0 ? laneEnd[laneEnd.Count - 1].limit : 0f;
                    foreach (var le in laneEnd)
                        if (x <= le.end) { limit = le.limit; break; }
                    TargetAndRate(mode, limit, out var target, out var rate);
                    float vNext = Mathf.MoveTowards(v, target, rate * h);
                    if (k == 0 && j == 0)
                        plannedAccel = (vNext - v) / h;
                    x += 0.5f * (v + vNext) * h;
                    v = vNext;
                }
                poses.Add(PoseAt(path, cum, x));
            }
            return poses;
        }

        static bool Turning(List<Vector3> path, float[] cum, float x)
        {
            // Cognition rule: heading change over the next 40 m of waypoints exceeds 45 deg.
            int i = Segment(cum, x);
            if (i + 1 >= path.Count) return false;
            var forward = path[i + 1] - path[i];
            float angle = 0f;
            for (int j = i + 1; j + 1 < path.Count && cum[j] - x < TurnLookahead; j++)
            {
                var next = path[j + 1] - path[j];
                angle += Vector3.Angle(forward, next);
                forward = next;
            }
            return angle > TurnAngleThreshold;
        }

        static int Segment(float[] cum, float x)
        {
            int i = 0;
            while (i + 2 < cum.Length && cum[i + 1] < x) i++;
            return i;
        }

        static (Vector3, Vector3) PoseAt(List<Vector3> path, float[] cum, float x)
        {
            if (path.Count == 1)
                return (path[0], Vector3.forward);
            int i = Segment(cum, x);
            var dir = (path[i + 1] - path[i]).normalized;
            float into = x - cum[i];                        // beyond the last waypoint: extrapolate straight
            return (path[i] + dir * into, dir);
        }

        // ---------------------------------------------------------------- message

        autoware_perception_msgs.msg.PredictedObject ToMessage(NpcVehicleInternalState s, Vector3 mgrs)
        {
            var path = ToRos(Plan(s, false, out var plannedAccel), mgrs);
            var releasedPath = ToRos(Plan(s, true, out _), mgrs);

            var initialPose = new geometry_msgs.msg.PoseWithCovariance { Pose = RosPose(s.FrontCenterPosition, Quaternion.AngleAxis(s.Yaw, Vector3.up), mgrs) };
            var twist = new geometry_msgs.msg.TwistWithCovariance();
            twist.Twist.Linear.X = s.Speed;
            var accel = new geometry_msgs.msg.AccelWithCovariance();
            accel.Accel.Linear.X = plannedAccel;

            var uuid = new unique_identifier_msgs.msg.UUID();
            uint id = s.Vehicle.Id;
            uuid.Uuid[0] = ActorStatePublisher.KindNpc;
            uuid.Uuid[12] = (byte)(id >> 24);
            uuid.Uuid[13] = (byte)(id >> 16);
            uuid.Uuid[14] = (byte)(id >> 8);
            uuid.Uuid[15] = (byte)id;

            int nanos = Mathf.RoundToInt(_timeStep * 1e9f % 1e9f);
            return new autoware_perception_msgs.msg.PredictedObject
            {
                Object_id = uuid,
                Existence_probability = 1f,
                Classification = new autoware_perception_msgs.msg.ObjectClassification[0],
                Kinematics = new autoware_perception_msgs.msg.PredictedObjectKinematics
                {
                    Initial_pose_with_covariance = initialPose,
                    Initial_twist_with_covariance = twist,
                    Initial_acceleration_with_covariance = accel,
                    Predicted_paths = new[]
                    {
                        new autoware_perception_msgs.msg.PredictedPath
                        {
                            Path = path,
                            Time_step = new builtin_interfaces.msg.Duration { Sec = (int)_timeStep, Nanosec = (uint)nanos },
                            Confidence = 1f,
                        },
                        new autoware_perception_msgs.msg.PredictedPath
                        {
                            Path = releasedPath,
                            Time_step = new builtin_interfaces.msg.Duration { Sec = (int)_timeStep, Nanosec = (uint)nanos },
                            Confidence = 0.5f,
                        },
                    },
                },
                Shape = new autoware_perception_msgs.msg.Shape
                {
                    Footprint = new geometry_msgs.msg.Polygon { Points = new geometry_msgs.msg.Point32[0] },
                    Dimensions = new geometry_msgs.msg.Vector3(),
                },
            };
        }

        static geometry_msgs.msg.Pose[] ToRos(List<(Vector3 pos, Vector3 dir)> poses, Vector3 mgrs)
        {
            var path = new geometry_msgs.msg.Pose[poses.Count];
            for (int i = 0; i < poses.Count; i++)
                path[i] = RosPose(poses[i].pos, Quaternion.LookRotation(poses[i].dir, Vector3.up), mgrs);
            return path;
        }

        static geometry_msgs.msg.Pose RosPose(Vector3 unityPos, Quaternion unityRot, Vector3 mgrs)
        {
            var p = Ros2Utility.UnityToRos2Position(unityPos);
            var q = Ros2Utility.UnityToRosRotation(unityRot);
            var pose = new geometry_msgs.msg.Pose();
            pose.Position.X = (double)p.x + mgrs.x;
            pose.Position.Y = (double)p.y + mgrs.y;
            pose.Position.Z = (double)p.z + mgrs.z;
            pose.Orientation.X = q.x;
            pose.Orientation.Y = q.y;
            pose.Orientation.Z = q.z;
            pose.Orientation.W = q.w;
            return pose;
        }
    }
}
