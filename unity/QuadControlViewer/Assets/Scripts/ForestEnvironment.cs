using System;
using System.Collections.Generic;
using UnityEngine;

namespace QuadControl.Viewer
{
    [Serializable] public sealed class ForestScene
    {
        public int level, tree_count, seed;
        public string style, geometry_sha256, spec_sha256, sensor_source, access;
        public string[] tree_ids, component_ids;
        public double[] takeoff_center_enu_m, landing_center_enu_m;
        public double clearing_radius_m;
    }
    [Serializable] public sealed class ForestSnapshot
    {
        public int tree_count, component_count;
        public float[] ground_min_unity_m, ground_max_unity_m;
        public Vector3[] clearing_centers;
    }

    // Display paint on the known support plane. All tree volume comes exclusively
    // from the shared authoritative boxes; this class adds no obstacle geometry.
    public sealed class ForestEnvironment
    {
        private readonly Transform root;
        private readonly Material surface;
        private readonly Renderer ground;
        private readonly ForestScene scene;
        private readonly List<Transform> pads = new List<Transform>();

        public ForestEnvironment(Transform parent, WorldScene world)
        {
            root = parent; scene = world.forest;
            Shader shader = Shader.Find("QuadControl/ForestSurface");
            if (shader == null) throw new InvalidOperationException("Forest surface shader missing");
            surface = new Material(shader);
            var rng = new System.Random(scene.seed);
            const int n = 20;
            var vertices = new Vector3[(n + 1) * (n + 1)];
            var colors = new Color[vertices.Length];
            for (int z = 0; z <= n; z++) for (int x = 0; x <= n; x++)
            {
                int i = z * (n + 1) + x;
                float px = Mathf.Lerp((float)world.bounds_min_enu_m[0], (float)world.bounds_max_enu_m[0], x / (float)n);
                float pz = Mathf.Lerp((float)world.bounds_min_enu_m[1], (float)world.bounds_max_enu_m[1], z / (float)n);
                vertices[i] = new Vector3(px, 0, pz);
                float shade = .95f + .05f * Mathf.Sin(px * .6f) + .04f * Mathf.Cos(pz * .4f)
                              + (float)rng.NextDouble() * .035f;
                colors[i] = new Color(.34f * shade, .41f * shade, .26f * shade);
            }
            var triangles = new List<int>();
            for (int z = 0; z < n; z++) for (int x = 0; x < n; x++)
            {
                int a = z * (n + 1) + x, b = a + 1, c = a + n + 1, d = c + 1;
                triangles.AddRange(new[] { a, c, b, b, c, d });
            }
            ground = Paint("Known flat forest floor", vertices, triangles.ToArray(), colors).GetComponent<Renderer>();
            Pad(scene.takeoff_center_enu_m, false);
            Pad(scene.landing_center_enu_m, true);
        }

        private GameObject Paint(string name, Vector3[] vertices, int[] triangles, Color[] colors)
        {
            var obj = new GameObject(name, typeof(MeshFilter), typeof(MeshRenderer));
            obj.transform.SetParent(root, false);
            var mesh = new Mesh { name = name + " / display paint" };
            mesh.vertices = vertices; mesh.triangles = triangles; mesh.colors = colors;
            mesh.RecalculateNormals(); mesh.RecalculateBounds();
            obj.GetComponent<MeshFilter>().sharedMesh = mesh;
            obj.GetComponent<MeshRenderer>().sharedMaterial = surface;
            return obj;
        }

        private void Pad(double[] point, bool landing)
        {
            const int n = 48;
            var vertices = new Vector3[n + 1]; var colors = new Color[n + 1];
            var indices = new int[n * 3];
            colors[0] = new Color(.68f, .63f, .45f);
            for (int i = 0; i < n; i++)
            {
                float angle = 2 * Mathf.PI * i / n;
                vertices[i + 1] = new Vector3(Mathf.Cos(angle), 0, Mathf.Sin(angle)) * (float)scene.clearing_radius_m;
                colors[i + 1] = new Color(.60f, .58f, .40f);
                indices[i * 3] = 0; indices[i * 3 + 1] = (i + 1) % n + 1; indices[i * 3 + 2] = i + 1;
            }
            var pad = Paint(landing ? "Landing clearing paint" : "Takeoff clearing paint", vertices, indices, colors);
            pad.transform.position = new Vector3((float)point[0], .004f, (float)point[1]);
            pads.Add(pad.transform);
            Strip(pad.transform, landing ? new Vector2(-.26f, 0) : Vector2.zero, new Vector2(.09f, .72f));
            Strip(pad.transform, landing ? new Vector2(.26f, 0) : Vector2.zero,
                  landing ? new Vector2(.09f, .72f) : new Vector2(.72f, .09f));
            if (landing) Strip(pad.transform, Vector2.zero, new Vector2(.52f, .09f));
        }

        private void Strip(Transform pad, Vector2 center, Vector2 size)
        {
            var v = new[] { new Vector3(-size.x/2,0,-size.y/2), new Vector3(-size.x/2,0,size.y/2),
                            new Vector3(size.x/2,0,-size.y/2), new Vector3(size.x/2,0,size.y/2) };
            var color = new Color(.91f, .89f, .70f);
            var obj = Paint("Clearing marker paint", v, new[] { 0, 1, 2, 2, 1, 3 }, new[] { color, color, color, color });
            obj.transform.SetParent(pad, false);
            obj.transform.localPosition = new Vector3(center.x, .004f, center.y);
        }

        public ForestSnapshot Snapshot()
        {
            Bounds bounds = ground.bounds;
            var centers = new Vector3[pads.Count];
            for (int i = 0; i < centers.Length; i++) centers[i] = pads[i].position;
            return new ForestSnapshot { tree_count = scene.tree_count, component_count = scene.component_ids.Length,
                ground_min_unity_m = new[] { bounds.min.x, bounds.min.y, bounds.min.z },
                ground_max_unity_m = new[] { bounds.max.x, bounds.max.y, bounds.max.z }, clearing_centers = centers };
        }
    }
}
