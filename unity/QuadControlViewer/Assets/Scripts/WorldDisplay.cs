using System;
using System.Collections.Generic;
using UnityEngine;

namespace QuadControl.Viewer
{
    [Serializable] public sealed class WorldBox
    { public string id, role; public double[] min_enu_m, max_enu_m, color_rgb; }
    [Serializable] public sealed class WorldPoint
    { public double[] position_enu_m; }
    [Serializable] public sealed class PatrolScene
    {
        public string phase, target_id;
        public int target_index, inspections_completed, inspections_total;
        public double[] target_enu_m;
    }
    [Serializable] public sealed class WorldScene
    {
        public string schema, world_id, map_source;
        public double[] bounds_min_enu_m, bounds_max_enu_m;
        public double body_radius_m, inflation_m, minimum_clearance_m;
        public WorldBox[] obstacles;
        public WorldPoint[] planned_path;
        public WorldPoint[] observed_points;
        public int map_revision, observed_voxel_count, local_plans;
        public double sensor_range_m, sensor_fov_deg;
        public ForestScene forest;
        public PatrolScene patrol;
    }
    [Serializable] public sealed class WorldBoxSnapshot
    { public string id; public float[] min_unity_m, max_unity_m, color_rgba; }

    // Geometry is provided by the Python authority. Rendering adds no collision physics.
    public sealed class WorldDisplay
    {
        public string LoadedSha { get; private set; } = "";
        public WorldScene Scene { get; private set; }
        private GameObject root;
        private GameObject debugRoot;
        private ForestEnvironment forest;
        public bool DebugVisible { get; private set; } = true;
        private readonly List<GameObject> boxes = new List<GameObject>();
        private readonly List<GameObject> observed = new List<GameObject>();
        private LineRenderer route;

        private static Vector3 Position(double[] enu) =>
            new Vector3((float)enu[0], (float)enu[2], (float)enu[1]);

        public void Apply(DisplayFrame frame)
        {
            string identity = frame.world_sha256 ?? "";
            if (LoadedSha == identity) return;
            if (!DisplayContract.ValidWorldIdentity(frame.world_json, identity))
                throw new InvalidOperationException("World geometry hash mismatch");
            if (string.IsNullOrEmpty(identity))
            {
                if (root != null) UnityEngine.Object.Destroy(root);
                boxes.Clear(); observed.Clear(); route = null; forest = null; debugRoot = null;
                DebugVisible = true; Scene = null; LoadedSha = identity;
                return;
            }
            WorldScene previous = Scene;
            Scene = JsonUtility.FromJson<WorldScene>(frame.world_json);
            // JsonUtility may materialize optional nested objects absent in JSON.
            // Generic authoritative maps have no forest or patrol metadata.
            if (Scene != null)
            {
                if (!System.Text.RegularExpressions.Regex.IsMatch(
                    frame.world_json, "\"forest\"\\s*:\\s*\\{")) Scene.forest = null;
                if (!System.Text.RegularExpressions.Regex.IsMatch(
                    frame.world_json, "\"patrol\"\\s*:\\s*\\{")) Scene.patrol = null;
            }
            if (Scene == null || Scene.schema != "quadcontrol.world.v1"
                || (Scene.map_source != "COMPLETE_KNOWN_AUTHORITATIVE_MAP"
                    && Scene.map_source != "SENSOR_OBSERVED_MAP_WITH_AUDIT_TRUTH")
                || Scene.obstacles == null || Scene.planned_path == null)
                throw new InvalidOperationException("Invalid authoritative world scene");
            if (!SameGeometry(previous, Scene))
            {
            if (root != null) UnityEngine.Object.Destroy(root);
            boxes.Clear(); observed.Clear(); route = null;
            root = new GameObject("Authoritative static map / " + Scene.world_id);
            debugRoot = new GameObject("Audit overlays / display only");
            debugRoot.transform.SetParent(root.transform, false);
            forest = Scene.forest == null ? null : new ForestEnvironment(root.transform, Scene);
            DebugVisible = Scene.forest == null;
            foreach (WorldBox box in Scene.obstacles)
            {
                Vector3 low = Position(box.min_enu_m), high = Position(box.max_enu_m);
                GameObject cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
                cube.name = box.id; cube.transform.SetParent(root.transform, false);
                cube.transform.position = (low + high) / 2;
                cube.transform.localScale = high - low;
                UnityEngine.Object.Destroy(cube.GetComponent<Collider>());
                cube.GetComponent<Renderer>().material.color = box.color_rgb != null && box.color_rgb.Length == 3
                    ? new Color((float)box.color_rgb[0], (float)box.color_rgb[1], (float)box.color_rgb[2])
                    : new Color(.72f, .34f, .20f);
                boxes.Add(cube);
                WireBox(low - Vector3.one * (float)Scene.inflation_m,
                        high + Vector3.one * (float)Scene.inflation_m);
            }
            route = Line("Collision-checked planned reference", new Color(1f, .75f, .36f), .035f);
            }
            route.startWidth = route.endWidth = Scene.map_source == "SENSOR_OBSERVED_MAP_WITH_AUDIT_TRUTH" ? .014f : .035f;
            route.positionCount = Scene.planned_path.Length;
            for (int i = 0; i < Scene.planned_path.Length; i++)
                route.SetPosition(i, Position(Scene.planned_path[i].position_enu_m));
            int count = Scene.observed_points == null ? 0 : Scene.observed_points.Length;
            while (observed.Count < count)
            {
                var point = GameObject.CreatePrimitive(PrimitiveType.Cube);
                point.name = "Sensor-observed voxel center";
                point.transform.SetParent(debugRoot.transform, false);
                point.transform.localScale = Vector3.one * .09f;
                UnityEngine.Object.Destroy(point.GetComponent<Collider>());
                point.GetComponent<Renderer>().material.color = new Color(.25f, .65f, 1f);
                observed.Add(point);
            }
            for (int i = 0; i < observed.Count; i++)
            {
                observed[i].SetActive(i < count);
                if (i < count) observed[i].transform.position = Position(Scene.observed_points[i].position_enu_m);
            }
            debugRoot.SetActive(DebugVisible);
            LoadedSha = identity;
        }

        private static bool SameGeometry(WorldScene a, WorldScene b)
        {
            if (a == null || a.world_id != b.world_id || a.obstacles.Length != b.obstacles.Length) return false;
            if ((a.forest == null) != (b.forest == null)
                || (a.forest != null && a.forest.spec_sha256 != b.forest.spec_sha256)) return false;
            for (int i = 0; i < a.obstacles.Length; i++)
            {
                if (a.obstacles[i].id != b.obstacles[i].id) return false;
                for (int j = 0; j < 3; j++)
                    if (a.obstacles[i].min_enu_m[j] != b.obstacles[i].min_enu_m[j]
                        || a.obstacles[i].max_enu_m[j] != b.obstacles[i].max_enu_m[j]) return false;
            }
            return true;
        }

        public Vector3[] SnapshotObserved()
        {
            var result = new List<Vector3>();
            foreach (var point in observed) if (point.activeInHierarchy) result.Add(point.transform.position);
            return result.ToArray();
        }

        private LineRenderer Line(string name, Color color, float width)
        {
            var line = new GameObject(name).AddComponent<LineRenderer>();
            line.transform.SetParent(debugRoot.transform, false);
            line.material = new Material(Shader.Find("Sprites/Default"));
            line.startColor = line.endColor = color;
            line.startWidth = line.endWidth = width;
            return line;
        }

        private void WireBox(Vector3 low, Vector3 high)
        {
            for (int axis = 0; axis < 3; axis++)
            for (int bits = 0; bits < 4; bits++)
            {
                Vector3 a = low, b = low;
                a[(axis + 1) % 3] = b[(axis + 1) % 3] = (bits & 1) == 0
                    ? low[(axis + 1) % 3] : high[(axis + 1) % 3];
                a[(axis + 2) % 3] = b[(axis + 2) % 3] = (bits & 2) == 0
                    ? low[(axis + 2) % 3] : high[(axis + 2) % 3];
                b[axis] = high[axis];
                var line = Line("Conservative planning inflation", new Color(.62f, .40f, .23f), .012f);
                line.positionCount = 2; line.SetPosition(0, a); line.SetPosition(1, b);
            }
        }

        public WorldBoxSnapshot[] SnapshotBoxes()
        {
            var result = new List<WorldBoxSnapshot>();
            foreach (GameObject box in boxes)
            {
                Bounds bounds = box.GetComponent<Renderer>().bounds;
                result.Add(new WorldBoxSnapshot { id = box.name,
                    min_unity_m = new[] { bounds.min.x, bounds.min.y, bounds.min.z },
                    max_unity_m = new[] { bounds.max.x, bounds.max.y, bounds.max.z },
                    color_rgba = new[] { box.GetComponent<Renderer>().material.color.r,
                        box.GetComponent<Renderer>().material.color.g,
                        box.GetComponent<Renderer>().material.color.b, 1f } });
            }
            return result.ToArray();
        }

        public Vector3[] SnapshotPath()
        {
            if (route == null || !DebugVisible) return new Vector3[0];
            var result = new Vector3[route.positionCount];
            route.GetPositions(result); return result;
        }

        public void SetDebugVisible(bool visible)
        { DebugVisible = visible; if (debugRoot != null) debugRoot.SetActive(visible); }

        public Vector3 ClearCameraPosition(Vector3 focus, Vector3 desired)
        {
            Vector3 offset = desired - focus;
            float distance = offset.magnitude;
            if (Scene == null || distance < .1f) return desired;
            var ray = new Ray(focus, offset / distance);
            foreach (WorldBox box in Scene.obstacles)
            {
                Vector3 low = Position(box.min_enu_m), high = Position(box.max_enu_m);
                var bounds = new Bounds((low + high) * .5f, high - low);
                bounds.Expand(.24f);
                if (bounds.IntersectRay(ray, out float hit) && hit < distance)
                    distance = Mathf.Max(.1f, hit);
            }
            return ray.GetPoint(distance);
        }

        public ForestSnapshot SnapshotForest() => forest?.Snapshot();
    }
}
