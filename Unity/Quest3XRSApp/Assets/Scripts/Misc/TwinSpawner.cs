using System.Collections.Generic;
using Meta.XR;
using Meta.XR.MRUtilityKit;
using TMPro;
using UnityEngine;

// VLM'in buldugu nesnelerin 3D konumunu hesaplar ve oraya sanal kopya (digital twin) koyar.
// Ayni nesne tekrar bulunursa twin silinmez, konum gozlemlerin ortalamasina gore guncellenir.
// Gozlukte kalibrasyon: SAG GRIP basili tutarken sag kumanda cubugu
//   sag/sol = yaw duzeltmesi (twin yana kayiyorsa), ileri/geri = derinlik duzeltmesi, cubuga basma = sifirla.
// VlmClient ile ayni GameObject'e eklenir.
public class TwinSpawner : MonoBehaviour
{
    [Header("Bos birakirsan ayni nesnedeki VlmClient bulunur")]
    public VlmClient vlm;

    [Header("Sadece bu etiketler icin twin olustur (bos = hepsi)")]
    public string[] allowedLabels = { "cup", "bowl", "bottle", "box" };

    [Header("Masa yuksekligi")]
    public bool useMruk = true;
    [Tooltip("MRUK masa bulamazsa kullanilir (metre, dunya y degeri)")]
    public float manualTableY = 0.75f;
    [Tooltip("MRUK degerine eklenir; twin havada/yerin altinda kalirsa ayarla (metre)")]
    public float tableYOffset = 0f;

    [Header("Goruntu ters mi? (Mac'te last_detection.jpg ters ise isaretle)")]
    public bool imageFlippedVertically = false;

    [Header("Bundan uzaktaki sonuclar atilir (metre)")]
    public float maxDistance = 3f;

    [Header("Her yeni cevapta onceki twin'leri sil")]
    public bool resetOnEachDetection = true;
    [Tooltip("Sadece Reset kapaliyken: ayni etiketli iki gozlem bu mesafeden yakinsa ayni nesne sayilir (metre)")]
    public float mergeDistance = 0.25f;
    public int maxObservations = 8;

    [Header("Kalibrasyon (gozlukte sag grip basili + sag cubuk ile de ayarlanir)")]
    [Tooltip("Derece. Pozitif = twin'i saga, negatif = sola dondurur")]
    public float calibYawDeg = 0f;
    [Tooltip("Metre. Pozitif = twin'i kameradan uzaga, negatif = yakina getirir")]
    public float calibDepthM = 0f;

    [Header("Derinlik sensoru (Environment Raycast Manager; bos birakirsan sahnede aranir)")]
    public bool useDepth = true;
    public EnvironmentRaycastManager raycastManager;
    [Tooltip("Derinlik sonucu masa-duzlemi tahminden bu kadar (m) fazla ayrisirsa guvenilmez sayilir")]
    public float depthMaxDisagreement = 0.5f;

    [Header("Hazir model (prefab) - bos birakilan etiket icin kod ile uretilen sekil kullanilir")]
    public GameObject bowlPrefab;
    public GameObject cupPrefab;
    public GameObject bottlePrefab;
    public GameObject boxPrefab;

    class Obs
    {
        public Vector3 origin;
        public Vector3 dir;
        public float tableY;
        public bool hasDepth;
        public Vector3 depthBase;
    }

    class Track
    {
        public string label;
        public float radius;
        public float height;
        public Vector3 pivotToBase;
        public Vector3 basePos;
        public readonly List<Obs> obs = new List<Obs>();
        public GameObject go;
        public GameObject labelGo;
    }

    readonly List<Track> tracks = new List<Track>();
    Material baseMat;
    float yaw0, depth0;
    string lastInfo = "";

    enum Shape { Cube, Bowl, Cup, Bottle }

    // Profil noktalari: (yaricap, yukseklik), taban merkezinden baslar, dis duvar boyunca cikar,
    // ic duvardan iner ve ic taban merkezinde biter.
    static readonly float[][] BowlProfile =
    {
        // alt cap 7 cm, ust cap 16.5 cm, yukseklik 9 cm
        new[]{0f,0f}, new[]{0.035f,0f}, new[]{0.040f,0.006f}, new[]{0.050f,0.025f}, new[]{0.064f,0.050f}, new[]{0.076f,0.072f}, new[]{0.0825f,0.090f},
        new[]{0.0775f,0.090f}, new[]{0.070f,0.072f}, new[]{0.058f,0.050f}, new[]{0.045f,0.027f}, new[]{0.032f,0.012f}, new[]{0f,0.008f}
    };
    static readonly float[][] CupProfile =
    {
        new[]{0f,0f}, new[]{0.030f,0f}, new[]{0.034f,0.03f}, new[]{0.040f,0.10f},
        new[]{0.037f,0.10f}, new[]{0.031f,0.03f}, new[]{0.028f,0.007f}, new[]{0f,0.007f}
    };
    static readonly float[][] BottleProfile =
    {
        new[]{0f,0f}, new[]{0.030f,0f}, new[]{0.035f,0.012f}, new[]{0.035f,0.130f},
        new[]{0.028f,0.160f}, new[]{0.014f,0.185f}, new[]{0.012f,0.220f}, new[]{0f,0.220f}
    };

    void Awake()
    {
        if (vlm == null) vlm = GetComponent<VlmClient>();
        if (raycastManager == null) raycastManager = FindObjectOfType<EnvironmentRaycastManager>();
        yaw0 = calibYawDeg;
        depth0 = calibDepthM;
    }

    void OnEnable() { if (vlm != null) vlm.OnDetections += Handle; }
    void OnDisable() { if (vlm != null) vlm.OnDetections -= Handle; }

    void Update()
    {
        var cam = Camera.main;
        if (cam != null)
        {
            foreach (var t in tracks)
            {
                if (t.labelGo == null) continue;
                Vector3 d = t.labelGo.transform.position - cam.transform.position;
                if (d.sqrMagnitude > 1e-6f) t.labelGo.transform.rotation = Quaternion.LookRotation(d);
            }
        }
        HandleNudge();
    }

    // Sag grip basili iken sag cubuk: yaw ve derinlik duzeltmesi
    void HandleNudge()
    {
        if (!OVRInput.Get(OVRInput.Button.SecondaryHandTrigger)) return;
        Vector2 s = OVRInput.Get(OVRInput.Axis2D.SecondaryThumbstick);
        bool changed = false;
        if (OVRInput.GetDown(OVRInput.Button.SecondaryThumbstick))
        {
            calibYawDeg = yaw0;
            calibDepthM = depth0;
            changed = true;
        }
        if (Mathf.Abs(s.x) > 0.25f) { calibYawDeg += s.x * 4f * Time.deltaTime; changed = true; }
        if (Mathf.Abs(s.y) > 0.25f) { calibDepthM += s.y * 0.15f * Time.deltaTime; changed = true; }
        if (!changed) return;
        foreach (var t in tracks) Place(t);
        PublishHud();
    }

    [ContextMenu("Twin'leri temizle")]
    public void ClearAll()
    {
        foreach (var t in tracks)
        {
            if (t.go != null) Destroy(t.go);
            if (t.labelGo != null) Destroy(t.labelGo);
        }
        tracks.Clear();
    }

    bool Allowed(string label)
    {
        if (allowedLabels == null || allowedLabels.Length == 0) return true;
        foreach (var a in allowedLabels)
            if (string.Equals(a, label, System.StringComparison.OrdinalIgnoreCase)) return true;
        return false;
    }

    // "large bowl", "Bowl", "ceramic mug" gibi cesitli adlari tek etikete indirger
    static string NormalizeLabel(string raw)
    {
        string l = (raw ?? "").ToLowerInvariant();
        if (l.Contains("bowl")) return "bowl";
        if (l.Contains("cup") || l.Contains("mug")) return "cup";
        if (l.Contains("bottle")) return "bottle";
        if (l.Contains("box")) return "box";
        return l;
    }

    float ResolveTableY(out string source)
    {
        if (useMruk && MRUK.Instance != null)
        {
            MRUKRoom room = MRUK.Instance.GetCurrentRoom();
            if (room != null)
            {
                Vector3 camPos = vlm.LastCapturePose.position;
                MRUKAnchor best = null;
                float bestDist = float.MaxValue;
                foreach (var a in room.Anchors)
                {
                    if (!a.HasAnyLabel(MRUKAnchor.SceneLabels.TABLE)) continue;
                    Vector3 d = a.transform.position - camPos; d.y = 0;
                    if (d.magnitude < bestDist) { bestDist = d.magnitude; best = a; }
                }
                if (best != null)
                {
                    source = "MRUK masa";
                    return best.transform.position.y + tableYOffset;
                }
            }
        }
        source = "elle girilen";
        return manualTableY + tableYOffset;
    }

    GameObject PrefabFor(string label)
    {
        switch (label)
        {
            case "bowl": return bowlPrefab;
            case "cup": return cupPrefab;
            case "bottle": return bottlePrefab;
            case "box": return boxPrefab;
            default: return null;
        }
    }

    static void Spec(string label, out Shape shape, out Vector3 boxSize, out Color color)
    {
        boxSize = new Vector3(0.06f, 0.06f, 0.06f);
        switch ((label ?? "").ToLowerInvariant())
        {
            case "bowl": shape = Shape.Bowl; color = new Color(0.25f, 0.75f, 0.9f); break;
            case "cup": shape = Shape.Cup; color = new Color(1f, 0.55f, 0.1f); break;
            case "bottle": shape = Shape.Bottle; color = new Color(0.2f, 0.6f, 1f); break;
            case "box": shape = Shape.Cube; boxSize = new Vector3(0.10f, 0.10f, 0.10f); color = new Color(0.9f, 0.3f, 0.8f); break;
            case "phone": shape = Shape.Cube; boxSize = new Vector3(0.07f, 0.01f, 0.15f); color = new Color(0.2f, 0.2f, 0.25f); break;
            case "keyboard": shape = Shape.Cube; boxSize = new Vector3(0.40f, 0.02f, 0.13f); color = new Color(0.4f, 0.4f, 0.45f); break;
            case "mouse": shape = Shape.Cube; boxSize = new Vector3(0.06f, 0.035f, 0.10f); color = new Color(0.5f, 0.5f, 0.55f); break;
            default: shape = Shape.Cube; color = Color.gray; break;
        }
    }

    static float[][] ProfileOf(Shape s)
    {
        return s == Shape.Bowl ? BowlProfile : (s == Shape.Cup ? CupProfile : BottleProfile);
    }

    // Nesnenin taban yaricapi ve yuksekligi (metre)
    static void Dimensions(string label, out float radius, out float height)
    {
        Spec(label, out Shape shape, out Vector3 box, out Color _);
        if (shape == Shape.Cube)
        {
            radius = Mathf.Max(box.x, box.z) * 0.5f;
            height = box.y;
        }
        else ProfileExtent(ProfileOf(shape), out radius, out height);
    }

    Material GetMat(Color c)
    {
        if (baseMat == null)
        {
            var tmp = GameObject.CreatePrimitive(PrimitiveType.Cube);
            baseMat = new Material(tmp.GetComponent<Renderer>().sharedMaterial);
            Destroy(tmp);
        }
        var m = new Material(baseMat);
        m.color = c;
        return m;
    }

    // Profili Y ekseni etrafinda dondurerek mesh uretir.
    static Mesh BuildLathe(float[][] profile, int segments = 40)
    {
        int n = profile.Length;
        var verts = new Vector3[n * (segments + 1)];
        for (int i = 0; i < n; i++)
            for (int j = 0; j <= segments; j++)
            {
                float a = 2f * Mathf.PI * j / segments;
                verts[i * (segments + 1) + j] = new Vector3(profile[i][0] * Mathf.Cos(a), profile[i][1], profile[i][0] * Mathf.Sin(a));
            }
        var tris = new List<int>();
        for (int i = 0; i < n - 1; i++)
            for (int j = 0; j < segments; j++)
            {
                int v00 = i * (segments + 1) + j;
                int v01 = v00 + 1;
                int v10 = (i + 1) * (segments + 1) + j;
                int v11 = v10 + 1;
                tris.Add(v00); tris.Add(v10); tris.Add(v01);
                tris.Add(v01); tris.Add(v10); tris.Add(v11);
            }
        var mesh = new Mesh();
        mesh.vertices = verts;
        mesh.triangles = tris.ToArray();
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        return mesh;
    }

    static void ProfileExtent(float[][] p, out float maxR, out float maxY)
    {
        maxR = 0f; maxY = 0f;
        foreach (var pt in p) { if (pt[0] > maxR) maxR = pt[0]; if (pt[1] > maxY) maxY = pt[1]; }
    }

    // Prefab'in genisligini targetWidth'e olcekler; taban merkezini basePos'a koyar.
    static void FitPrefab(GameObject go, Vector3 basePos, float targetWidth)
    {
        go.transform.position = Vector3.zero;
        go.transform.rotation = Quaternion.identity;
        if (!TryBounds(go, out Bounds b)) { go.transform.position = basePos; return; }
        float w = Mathf.Max(b.size.x, b.size.z);
        if (w > 1e-5f) go.transform.localScale *= targetWidth / w;
        if (!TryBounds(go, out b)) return;
        go.transform.position += basePos - new Vector3(b.center.x, b.min.y, b.center.z);
    }

    static bool TryBounds(GameObject go, out Bounds b)
    {
        b = new Bounds();
        bool has = false;
        foreach (var r in go.GetComponentsInChildren<Renderer>())
        {
            if (!has) { b = r.bounds; has = true; } else b.Encapsulate(r.bounds);
        }
        return has;
    }

    // Bir gozlemden (kamera isini) nesnenin taban merkezini hesaplar; guncel kalibrasyonu uygular.
    bool TryBase(Obs o, float radius, out Vector3 basePos, out float dist)
    {
        basePos = Vector3.zero;
        dist = 0f;
        if (o.hasDepth)
        {
            // Kalibrasyon derinlik yolunda da gecerli: yaw kamera etrafinda doner, calibDepthM uzaga iter
            Vector3 v = o.depthBase - o.origin;
            v = Quaternion.AngleAxis(calibYawDeg, Vector3.up) * v;
            Vector3 hAway = v; hAway.y = 0f;
            if (hAway.sqrMagnitude > 1e-8f) hAway.Normalize();
            basePos = o.origin + v + hAway * calibDepthM;
            dist = Vector3.Distance(o.origin, basePos);
            return dist <= maxDistance;
        }
        Vector3 dir = Quaternion.AngleAxis(calibYawDeg, Vector3.up) * o.dir;
        var plane = new Plane(Vector3.up, new Vector3(0f, o.tableY, 0f));
        var ray = new Ray(o.origin, dir);
        if (!plane.Raycast(ray, out dist) || dist > maxDistance) return false;
        Vector3 hit = ray.GetPoint(dist);
        Vector3 away = hit - o.origin; away.y = 0f;
        if (away.sqrMagnitude < 1e-8f) return false;
        away.Normalize();
        basePos = hit + away * (radius + calibDepthM);
        return true;
    }

    string depthNote = "";
    string tableMeasured = "-";

    // Nesnenin hemen onundeki masa noktasina isin atar; masa yuksekligini olcer.
    bool TryDepthTableY(Ray ray, out float y)
    {
        y = 0f;
        if (!useDepth || raycastManager == null) return false;
        EnvironmentRaycastHit hit;
        bool ok;
        try { ok = raycastManager.Raycast(ray, out hit, maxDistance); }
        catch (System.Exception) { return false; }
        if (!ok || hit.status != EnvironmentRaycastHitStatus.Hit) return false;
        y = hit.point.y;
        return true;
    }

    // Kutunun ortasindan gecen isini derinlik haritasina atar; nesnenin gorunen yuzeyini bulur.
    // Taban merkezi: yuzey noktasindan yariCap kadar ileride, yuksekligin yarisi kadar asagida.
    bool TryDepthBase(Ray ray, float radius, float height, out Vector3 basePos)
    {
        basePos = Vector3.zero;
        if (!useDepth || raycastManager == null) { depthNote = "derinlik: kapali/yok"; return false; }
        EnvironmentRaycastHit hit;
        bool ok;
        try { ok = raycastManager.Raycast(ray, out hit, maxDistance); }
        catch (System.Exception e) { depthNote = "derinlik hata: " + e.Message; return false; }
        if (!ok || hit.status != EnvironmentRaycastHitStatus.Hit)
        {
            depthNote = "derinlik: " + (ok ? hit.status.ToString() : "isabet yok");
            return false;
        }
        Vector3 away = hit.point - ray.origin; away.y = 0f;
        if (away.sqrMagnitude < 1e-8f) return false;
        away.Normalize();
        basePos = new Vector3(hit.point.x, hit.point.y - height * 0.5f, hit.point.z) + away * (radius * 0.9f);
        depthNote = "derinlik: tamam";
        return true;
    }

    Vector3 AverageBase(Track t)
    {
        Vector3 sum = Vector3.zero;
        int n = 0;
        foreach (var o in t.obs)
            if (TryBase(o, t.radius, out Vector3 b, out float _)) { sum += b; n++; }
        return n > 0 ? sum / n : t.basePos;
    }

    void Place(Track t)
    {
        t.basePos = AverageBase(t);
        if (t.go != null) t.go.transform.position = t.basePos - t.pivotToBase;
        if (t.labelGo != null)
            t.labelGo.transform.position = new Vector3(t.basePos.x, t.basePos.y + t.height + 0.05f, t.basePos.z);
    }

    Track Create(string label, Obs o, Vector3 basePos)
    {
        Spec(label, out Shape shape, out Vector3 box, out Color color);
        Dimensions(label, out float radius, out float height);
        var t = new Track { label = label, radius = radius, height = height, basePos = basePos };
        t.obs.Add(o);

        GameObject go;
        GameObject prefab = PrefabFor(label);
        if (prefab != null)
        {
            go = Instantiate(prefab);
            foreach (var c in go.GetComponentsInChildren<Collider>()) Destroy(c);
            // FBX ile gelmis olabilecek kamera/isik/ses dinleyicisini at (passthrough'u bozar)
            foreach (var cam2 in go.GetComponentsInChildren<Camera>(true)) Destroy(cam2.gameObject);
            foreach (var li in go.GetComponentsInChildren<Light>(true)) Destroy(li.gameObject);
            foreach (var al in go.GetComponentsInChildren<AudioListener>(true)) Destroy(al);
            // Boyutu gercek olcuye getir, tabani masaya, merkezi hedef noktaya oturt
            FitPrefab(go, basePos, radius * 2f);
            t.pivotToBase = basePos - go.transform.position;
        }
        else if (shape == Shape.Cube)
        {
            go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            var col = go.GetComponent<Collider>(); if (col != null) Destroy(col);
            go.transform.localScale = box;
            go.transform.position = basePos + Vector3.up * (height * 0.5f);
            go.GetComponent<Renderer>().material = GetMat(color);
            t.pivotToBase = basePos - go.transform.position;
        }
        else
        {
            go = new GameObject();
            go.AddComponent<MeshFilter>().sharedMesh = BuildLathe(ProfileOf(shape));
            go.AddComponent<MeshRenderer>().material = GetMat(color);
            go.transform.position = basePos; // taban merkezi masada
            t.pivotToBase = Vector3.zero;
        }
        go.name = "Twin_" + label;
        t.go = go;

        var lg = new GameObject("Label");
        lg.transform.localScale = Vector3.one * 0.002f;
        var tm = lg.AddComponent<TextMeshPro>();
        tm.rectTransform.sizeDelta = new Vector2(200, 60);
        tm.fontSize = 24;
        tm.alignment = TextAlignmentOptions.Center;
        tm.color = Color.white;
        tm.text = label;
        t.labelGo = lg;

        Place(t);
        return t;
    }

    string tableInfo = "";
    string detInfo = "";

    void PublishHud()
    {
        if (vlm == null) return;
        vlm.ExtraHud = tableInfo + detInfo +
                       "kalib: yaw=" + calibYawDeg.ToString("0.0") + " der=" + calibDepthM.ToString("0.00") + "\n";
    }

    void Handle(DetectResponse r)
    {
        if (resetOnEachDetection) ClearAll();
        if (r == null || r.detections == null) return;
        var cam = vlm.passthroughCamera;
        if (cam == null) { Debug.LogWarning("[VLM] twin: kamera bileseni yok"); return; }

        float tableY = ResolveTableY(out string src);
        Debug.Log("[VLM] twin: masa y=" + tableY.ToString("0.000") + " (" + src + ")");
        tableInfo = "Twin: masa y=" + tableY.ToString("0.00") + " (" + src + ")\n" +
                    "kamera y=" + vlm.LastCapturePose.position.y.ToString("0.00") + "\n";

        var touched = new HashSet<Track>();
        int added = 0, merged = 0, skipped = 0;
        string lines = "";
        string skipInfo = "";

        foreach (var d in r.detections)
        {
            string label = NormalizeLabel(d.label);
            if (!Allowed(label)) continue;
            if (d.bbox_norm == null || d.bbox_norm.Length != 4) continue;

            // Kutunun alt-orta noktasi (nesnenin masaya degdigi yer)
            float cx = (d.bbox_norm[0] + d.bbox_norm[2]) * 0.5f;
            float yImg = d.bbox_norm[3];
            float vy = imageFlippedVertically ? yImg : 1f - yImg; // viewport y: 0 = alt

            Ray ray = cam.ViewportPointToRay(new Vector2(cx, vy), vlm.LastCapturePose);
            var o = new Obs { origin = ray.origin, dir = ray.direction, tableY = tableY };

            Dimensions(label, out float radius, out float height);
            if (!TryBase(o, radius, out Vector3 b, out float dist))
            {
                Debug.Log("[VLM] twin atlandi (isin masaya varmiyor / uzak): " + d.label);
                skipped++;
                skipInfo += label + ": isin masaya varmiyor/uzak\n";
                continue;
            }

            // Derinlik sensoruyle dogrula: kutunun ortasindan isin at
            string method = "duzlem";
            float yC = (d.bbox_norm[1] + d.bbox_norm[3]) * 0.5f;
            float vyC = imageFlippedVertically ? yC : 1f - yC;
            Ray rayC = cam.ViewportPointToRay(new Vector2(cx, vyC), vlm.LastCapturePose);
            if (TryDepthBase(rayC, radius, height, out Vector3 bd))
            {
                // Taban yuksekligi: nesnenin onundeki masa noktasindan olc (bbox altinin biraz asagisi)
                float vyT = vy + (imageFlippedVertically ? 0.04f : -0.04f);
                Ray rayT = cam.ViewportPointToRay(new Vector2(cx, Mathf.Clamp01(vyT)), vlm.LastCapturePose);
                if (TryDepthTableY(rayT, out float measuredY) && Mathf.Abs(measuredY - tableY) < 0.25f)
                {
                    bd.y = measuredY;
                    tableMeasured = measuredY.ToString("0.00");
                }
                else bd.y = tableY;
                Vector3 diff = bd - b; diff.y = 0f;
                bool yOk = true;
                if (diff.magnitude < depthMaxDisagreement && yOk)
                {
                    o.hasDepth = true;
                    o.depthBase = bd;
                    b = bd;
                    dist = Vector3.Distance(o.origin, bd);
                    method = "derinlik";
                }
                else depthNote = "derinlik: duzlemle uyusmadi (" + diff.magnitude.ToString("0.00") + " m, y " + (bd.y - tableY).ToString("0.00") + ")";
            }

            // Ayni etiketli, yakin bir twin var mi?
            Track best = null;
            float bestD = mergeDistance;
            foreach (var t in tracks)
            {
                if (t.label != label || touched.Contains(t)) continue;
                Vector3 dd = t.basePos - b; dd.y = 0f;
                if (dd.magnitude < bestD) { bestD = dd.magnitude; best = t; }
            }

            if (best != null)
            {
                best.obs.Add(o);
                while (best.obs.Count > maxObservations) best.obs.RemoveAt(0);
                Place(best);
                touched.Add(best);
                merged++;
                lines += label + ": " + dist.ToString("0.0") + " m, " + method + ", " + best.obs.Count + " gozlem\n";
                Debug.Log("[VLM] twin guncellendi " + label + " -> " + best.basePos.ToString("F3") + " (" + best.obs.Count + " gozlem)");
            }
            else
            {
                var t = Create(label, o, b);
                tracks.Add(t);
                touched.Add(t);
                added++;
                lines += label + ": " + dist.ToString("0.0") + " m, " + method + "\n";
                Debug.Log("[VLM] twin yeni " + label + " -> " + t.basePos.ToString("F3"));
            }
        }

        detInfo = lines + added + " yeni, " + merged + " guncel, " + skipped + " atlandi\n" + skipInfo + depthNote + " | olculen masa y=" + tableMeasured + "\n";
        PublishHud();
        Debug.Log("[VLM] twin: " + added + " yeni, " + merged + " guncellendi, toplam " + tracks.Count);
    }
}