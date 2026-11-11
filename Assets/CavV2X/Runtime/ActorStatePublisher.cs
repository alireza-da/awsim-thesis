using System;
using System.Collections.Generic;
using UnityEngine;
using ROS2;
using Awsim.Common;
using Awsim.Entity;
using Awsim.Usecase.TrafficSimulation;

namespace CavV2X
{
    /// <summary>
    /// Publishes simulator ground truth for the ego and every NPC vehicle as
    /// autoware_perception_msgs/TrackedObjects, in Autoware's map frame, stamped
    /// with AWSIM's simulation clock. This is the raw material the Python V2X
    /// layer turns into status/intent messages; it is ground truth, never
    /// perception, so it lives outside Autoware's /perception namespace.
    ///
    /// Sampling phase. Every vehicle is moved by the physics step: the ego by
    /// wheel forces, NPCs by Rigidbody.MovePosition/MoveRotation in their fixed
    /// update. Physics integrates after all FixedUpdate callbacks, so reading
    /// Rigidbody.position/rotation in FixedUpdate yields every actor's state at
    /// the same instant. The Rigidbody is read, not the Transform: the ego's
    /// Rigidbody extrapolates, so its Transform is a rendering estimate.
    ///
    /// Derivatives. NPCs are moved kinematically, so their Rigidbody velocity is
    /// meaningless. Velocity, yaw rate and acceleration are computed by the same
    /// finite differences for every actor, ego included, so the ground truth is
    /// methodologically uniform.
    ///
    /// Reference point. Pose and velocity refer to the centre of the actor's
    /// bounding box (Autoware's object convention), not the vehicle origin; the
    /// ego's base_link (rear axle) is therefore NOT what this reports for the ego.
    ///
    /// Identity. object_id byte 0 = kind (1 ego, 2 NPC), bytes 12..15 = id as
    /// big-endian uint32, all other bytes zero. NPC ids come from AWSIM's
    /// monotonic spawn counter and are not reset by restarting traffic.
    /// </summary>
    [DefaultExecutionOrder(1000)]
    public class ActorStatePublisher : MonoBehaviour
    {
        public const byte KindEgo = 1;
        public const byte KindNpc = 2;

        // autoware_perception_msgs/ObjectClassification
        const byte LabelCar = 1;
        const byte LabelTruck = 2;
        const byte LabelBus = 3;
        // autoware_perception_msgs/TrackedObjectKinematics
        const byte OrientationAvailable = 2;
        // autoware_perception_msgs/Shape
        const byte ShapeBoundingBox = 0;

        [SerializeField] string _topic = "/awsim/ground_truth/actors";
        [SerializeField] string _frameId = "map";
        [SerializeField, Range(1f, 100f)] float _publishHz = 20f;
        [SerializeField, Tooltip("Window in seconds over which acceleration is differenced. Longer is smoother but lags.")]
        float _accelerationWindow = 0.05f;
        [SerializeField] bool _includeEgo = true;
        [SerializeField, Tooltip("Speed in m/s below which an actor is reported stationary.")]
        float _stationarySpeed = 0.1f;
        [SerializeField, Tooltip("Implied speed in m/s above which a step is treated as a teleport and derivatives restart.")]
        float _teleportSpeed = 100f;
        [SerializeField, Tooltip("Seconds between scans for spawned/despawned actors.")]
        float _discoveryInterval = 0.5f;

        readonly QosSettings _qosSettings = new QosSettings(ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE,
                                                            DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE,
                                                            HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST,
                                                            5);

        class Track
        {
            public byte Kind;
            public uint Id;
            public Rigidbody Body;
            public byte Label;
            public Vector3 LocalCenter;   // bounding-box centre in the body frame (Unity)
            public Vector3 Dimensions;    // ROS: x length, y width, z height

            public bool HasSample;
            public bool HasVelocity;
            public double Time;
            public Vector3 Center;        // world (Unity)
            public Quaternion Rotation;
            public Vector3 Velocity;      // world (Unity), m/s
            public Vector3 AngularVelocity; // world (Unity), rad/s
            public Vector3 Acceleration;  // world (Unity), m/s^2
            public readonly Queue<(double t, Vector3 v)> VelocityHistory = new Queue<(double, Vector3)>();
        }

        readonly Dictionary<(byte, uint), Track> _tracks = new Dictionary<(byte, uint), Track>();
        readonly List<(byte, uint)> _gone = new List<(byte, uint)>();
        IPublisher<autoware_perception_msgs.msg.TrackedObjects> _publisher;
        bool _failed;
        double _nextPublish;
        double _nextDiscovery;

        public int TrackedCount => _tracks.Count;

        void FixedUpdate()
        {
            if (!EnsurePublisher())
                return;

            double now = Time.fixedTimeAsDouble;

            if (now >= _nextDiscovery)
            {
                Discover();
                _nextDiscovery = now + _discoveryInterval;
            }

            _gone.Clear();
            foreach (var pair in _tracks)
            {
                if (pair.Value.Body == null)       // despawned (DestroyImmediate)
                    _gone.Add(pair.Key);
                else
                    Sample(pair.Value, now);
            }
            foreach (var key in _gone)
                _tracks.Remove(key);

            // Schedule from the previous deadline, not from `now`, with a half-step
            // tolerance. Fixed steps are a float 0.01 s (0.0099999998), so
            // `now + period` lands a hair past five steps and waits for a sixth:
            // a 20 Hz setting then publishes at 16.7 Hz.
            if (now + 0.5 * Time.fixedDeltaTime >= _nextPublish)
            {
                Publish();
                double period = 1.0 / _publishHz;
                _nextPublish += period;
                if (_nextPublish <= now)            // after a stall, resync rather than burst
                    _nextPublish = now + period;
            }
        }

        // The scene's Start() initialises the ROS node; every Start() runs before
        // the first FixedUpdate, so creating the publisher lazily here is safe.
        bool EnsurePublisher()
        {
            if (_publisher != null) return true;
            if (_failed) return false;
            try
            {
                _publisher = AwsimRos2Node.CreatePublisher<autoware_perception_msgs.msg.TrackedObjects>(
                    _topic, _qosSettings.GetQosProfile());
                Debug.Log($"[CavV2X] ActorStatePublisher publishing {_topic} at {_publishHz} Hz");
                return true;
            }
            catch (Exception e)
            {
                _failed = true;
                Debug.LogError($"[CavV2X] ActorStatePublisher could not create {_topic}: {e.Message}");
                return false;
            }
        }

        void Discover()
        {
            if (_includeEgo)
            {
                var ego = FindFirstObjectByType<AccelVehicle>();
                if (ego != null)
                    Register(KindEgo, 0, ego.GetComponent<Rigidbody>(), LabelCar);
            }

            foreach (var npc in FindObjectsByType<TrafficSimNpcVehicle>(FindObjectsSortMode.None))
                Register(KindNpc, npc.Id, npc.GetComponent<Rigidbody>(), LabelFor(npc.name));
        }

        void Register(byte kind, uint id, Rigidbody body, byte label)
        {
            if (body == null || _tracks.ContainsKey((kind, id)))
                return;

            LocalBounds(body.transform, out var localCenter, out var size);
            _tracks[(kind, id)] = new Track
            {
                Kind = kind,
                Id = id,
                Body = body,
                Label = label,
                LocalCenter = localCenter,
                // Unity local (x right, y up, z forward) -> ROS (length, width, height)
                Dimensions = new Vector3(size.z, size.x, size.y),
            };
        }

        void Sample(Track t, double now)
        {
            var rotation = t.Body.rotation;
            var center = t.Body.position + rotation * t.LocalCenter;

            if (t.HasSample)
            {
                double dt = now - t.Time;
                if (dt <= 0)
                    return;

                var velocity = (center - t.Center) / (float)dt;
                if (velocity.magnitude > _teleportSpeed)
                {
                    // Teleport or respawn: drop history rather than report a spike.
                    t.HasVelocity = false;
                    t.VelocityHistory.Clear();
                }
                else
                {
                    t.Velocity = velocity;
                    t.AngularVelocity = AngularVelocity(t.Rotation, rotation, dt);
                    t.HasVelocity = true;

                    t.VelocityHistory.Enqueue((now, velocity));
                    while (t.VelocityHistory.Count > 1 && now - t.VelocityHistory.Peek().t > _accelerationWindow)
                        t.VelocityHistory.Dequeue();
                    var oldest = t.VelocityHistory.Peek();
                    double span = now - oldest.t;
                    t.Acceleration = span > 0 ? (velocity - oldest.v) / (float)span : Vector3.zero;
                }
            }

            t.Center = center;
            t.Rotation = rotation;
            t.Time = now;
            t.HasSample = true;
        }

        // Same approach as the AccelVehicle fix: quaternion delta, shortest path.
        static Vector3 AngularVelocity(Quaternion from, Quaternion to, double dt)
        {
            var delta = to * Quaternion.Inverse(from);
            if (delta.w < 0f)
                delta = new Quaternion(-delta.x, -delta.y, -delta.z, -delta.w);
            delta.ToAngleAxis(out var deg, out var axis);
            if (deg <= 0f || float.IsNaN(axis.x) || float.IsInfinity(axis.x))
                return Vector3.zero;
            return axis * (float)(deg * Mathf.Deg2Rad / dt);
        }

        void Publish()
        {
            var mgrs = MgrsPosition.Instance != null ? MgrsPosition.Instance.Mgrs.Position : Vector3.zero;
            var objects = new List<autoware_perception_msgs.msg.TrackedObject>(_tracks.Count);

            foreach (var t in _tracks.Values)
            {
                if (!t.HasVelocity)
                    continue;
                objects.Add(ToMessage(t, mgrs));
            }

            var msg = new autoware_perception_msgs.msg.TrackedObjects
            {
                Header = new std_msgs.msg.Header { Frame_id = _frameId },
                Objects = objects.ToArray(),
            };
            AwsimRos2Node.UpdateROSClockTime(msg.Header.Stamp);
            _publisher.Publish(msg);
        }

        autoware_perception_msgs.msg.TrackedObject ToMessage(Track t, Vector3 mgrs)
        {
            var inverse = Quaternion.Inverse(t.Rotation);
            // Position: same rule as GnssSensor (Unity -> ROS axes, plus MGRS origin).
            // Linear vectors in the body frame: Unity local -> ROS base axes.
            // Angular vectors flip sign with handedness (UnityToRos2AngularVelocity).
            var position = Ros2Utility.UnityToRos2Position(t.Center);
            var orientation = Ros2Utility.UnityToRosRotation(t.Rotation);
            var vBody = Ros2Utility.UnityToRos2Position(inverse * t.Velocity);
            var wBody = Ros2Utility.UnityToRos2AngularVelocity(inverse * t.AngularVelocity);
            var aBody = Ros2Utility.UnityToRos2Position(inverse * t.Acceleration);

            var pose = new geometry_msgs.msg.PoseWithCovariance();
            pose.Pose.Position.X = (double)position.x + mgrs.x;
            pose.Pose.Position.Y = (double)position.y + mgrs.y;
            pose.Pose.Position.Z = (double)position.z + mgrs.z;
            pose.Pose.Orientation.X = orientation.x;
            pose.Pose.Orientation.Y = orientation.y;
            pose.Pose.Orientation.Z = orientation.z;
            pose.Pose.Orientation.W = orientation.w;

            var twist = new geometry_msgs.msg.TwistWithCovariance();
            twist.Twist.Linear.X = vBody.x;
            twist.Twist.Linear.Y = vBody.y;
            twist.Twist.Linear.Z = vBody.z;
            twist.Twist.Angular.X = wBody.x;
            twist.Twist.Angular.Y = wBody.y;
            twist.Twist.Angular.Z = wBody.z;

            var accel = new geometry_msgs.msg.AccelWithCovariance();
            accel.Accel.Linear.X = aBody.x;
            accel.Accel.Linear.Y = aBody.y;
            accel.Accel.Linear.Z = aBody.z;

            // Fixed-size arrays are preallocated by the generated constructor and
            // exposed read-only; write into the existing 16-byte buffer.
            var uuid = new unique_identifier_msgs.msg.UUID();
            uuid.Uuid[0] = t.Kind;
            uuid.Uuid[12] = (byte)(t.Id >> 24);
            uuid.Uuid[13] = (byte)(t.Id >> 16);
            uuid.Uuid[14] = (byte)(t.Id >> 8);
            uuid.Uuid[15] = (byte)t.Id;

            return new autoware_perception_msgs.msg.TrackedObject
            {
                Object_id = uuid,
                Existence_probability = 1f,
                Classification = new[]
                {
                    new autoware_perception_msgs.msg.ObjectClassification { Label = t.Label, Probability = 1f },
                },
                Kinematics = new autoware_perception_msgs.msg.TrackedObjectKinematics
                {
                    Pose_with_covariance = pose,
                    Twist_with_covariance = twist,
                    Acceleration_with_covariance = accel,
                    Orientation_availability = OrientationAvailable,
                    Is_stationary = t.Velocity.magnitude < _stationarySpeed,
                },
                Shape = new autoware_perception_msgs.msg.Shape
                {
                    Type = ShapeBoundingBox,
                    Footprint = new geometry_msgs.msg.Polygon { Points = new geometry_msgs.msg.Point32[0] },
                    Dimensions = new geometry_msgs.msg.Vector3 { X = t.Dimensions.x, Y = t.Dimensions.y, Z = t.Dimensions.z },
                },
            };
        }

        static byte LabelFor(string prefabName)
        {
            var n = prefabName.ToLowerInvariant();
            if (n.Contains("bus")) return LabelBus;
            if (n.Contains("truck")) return LabelTruck;
            return LabelCar;
        }

        /// <summary>Bounding box of all meshes under <paramref name="root"/>, in root's local frame.</summary>
        static void LocalBounds(Transform root, out Vector3 center, out Vector3 size)
        {
            bool any = false;
            var min = Vector3.positiveInfinity;
            var max = Vector3.negativeInfinity;

            void Add(Transform meshTransform, Bounds b)
            {
                for (int i = 0; i < 8; i++)
                {
                    var corner = b.center + Vector3.Scale(b.extents,
                        new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
                    var local = root.InverseTransformPoint(meshTransform.TransformPoint(corner));
                    min = Vector3.Min(min, local);
                    max = Vector3.Max(max, local);
                    any = true;
                }
            }

            foreach (var mf in root.GetComponentsInChildren<MeshFilter>())
                if (mf.sharedMesh != null) Add(mf.transform, mf.sharedMesh.bounds);
            foreach (var smr in root.GetComponentsInChildren<SkinnedMeshRenderer>())
                if (smr.sharedMesh != null) Add(smr.transform, smr.sharedMesh.bounds);

            if (!any)
            {
                center = Vector3.zero;
                size = new Vector3(1.8f, 1.5f, 4.5f);   // nominal passenger car
                return;
            }
            center = (min + max) * 0.5f;
            size = max - min;
        }
    }
}
