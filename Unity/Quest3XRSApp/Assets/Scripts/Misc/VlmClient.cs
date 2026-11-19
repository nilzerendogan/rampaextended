using System;
using System.Collections;
using System.Text;
using Meta.XR;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using TMPro;
using UnityEngine;
using UnityEngine.Networking;
#if UNITY_ANDROID
using UnityEngine.Android;
#endif

[Serializable] public class Detection { public string label; public float[] bbox; public float[] bbox_norm; }
[Serializable] public class DetectResponse { public int width; public int height; public Detection[] detections; public float seconds; public string error; }

public class VlmClient : MonoBehaviour
{
    const string CameraPermission = "horizonos.permission.HEADSET_CAMERA";

    [Header("Mac'in yerel IP adresi (sunucu 8000 portunda)")]
    public string serverUrl = "http://localhost:8000";

    [Header("Test fotografi (Editor'de Test Request icin)")]
    public Texture2D testImage;

    [Header("Bos birakirsan sunucunun varsayilan sorusu kullanilir")]
    public string query = "";

    [Header("Gozluk kamerasi (ayni nesnedeki Passthrough Camera Access)")]
    public PassthroughCameraAccess passthroughCamera;

    [Header("Opsiyonel: bos birakirsan gozlukte otomatik yazi olusturulur")]
    public TMP_Text statusText;

    [Header("Otomatik test")]
    public bool autoCapture = true;
    public float autoFirstDelay = 15f;
    public float autoInterval = 20f;

    [Header("ROS'a yayinla (Ubuntu terminalinde: rostopic echo /vlm_detections)")]
    public bool publishToRos = true;
    public string rosTopic = "/vlm_detections";

    public event Action<DetectResponse> OnDetections;
    public Pose LastCapturePose { get; private set; }
    public string ExtraHud = "";
    ROSConnection ros;

    string permissionState = "?";
    string cameraState = "?";
    string inputState = "henuz tusa basilmadi";
    string resultState = "henuz istek yok";
    float nextAuto;
    float nextHud;
    bool busy;

    void Awake()
    {
        if (passthroughCamera == null) passthroughCamera = GetComponent<PassthroughCameraAccess>();
    }

    void Start()
    {
        nextAuto = Time.time + autoFirstDelay;
        CreateHudIfNeeded();
        if (publishToRos)
        {
            try
            {
                ros = ROSConnection.GetOrCreateInstance();
                ros.RegisterPublisher<StringMsg>(rosTopic);
            }
            catch (Exception e) { Debug.LogWarning("[VLM] ROS yayin kurulamadi: " + e.Message); ros = null; }
        }
#if UNITY_ANDROID && !UNITY_EDITOR
        if (!Permission.HasUserAuthorizedPermission(CameraPermission))
            Permission.RequestUserPermission(CameraPermission);
        StartCoroutine(RestartCameraWhenPermitted());
#endif
    }

#if UNITY_ANDROID && !UNITY_EDITOR
    IEnumerator RestartCameraWhenPermitted()
    {
        while (!Permission.HasUserAuthorizedPermission(CameraPermission)) yield return new WaitForSeconds(0.5f);
        if (passthroughCamera != null)
        {
            passthroughCamera.enabled = false;
            yield return null;
            passthroughCamera.enabled = true;
        }
        Debug.Log("[VLM] kamera izni verildi, kamera yeniden baslatildi");
    }
#endif

    void CreateHudIfNeeded()
    {
        if (statusText != null) return;
        var rig = FindObjectOfType<OVRCameraRig>();
        Transform parent = rig != null ? rig.centerEyeAnchor : (Camera.main != null ? Camera.main.transform : null);
        if (parent == null) return;
        var go = new GameObject("VlmHud");
        go.transform.SetParent(parent, false);
        go.transform.localPosition = new Vector3(0f, 0f, 1.3f);
        go.transform.localRotation = Quaternion.identity;
        go.transform.localScale = Vector3.one * 0.004f;
        var t = go.AddComponent<TextMeshPro>();
        t.rectTransform.sizeDelta = new Vector2(380, 500);
        t.fontSize = 30;
        t.alignment = TextAlignmentOptions.Center;
        t.enableWordWrapping = true;
        t.color = Color.yellow;
        statusText = t;
    }

    void Update()
    {
        // Kumandadan herhangi bir tus
        string pressed = null;
        if (OVRInput.GetDown(OVRInput.Button.One)) pressed = "A";
        else if (OVRInput.GetDown(OVRInput.Button.Two)) pressed = "B";
        else if (OVRInput.GetDown(OVRInput.Button.Three)) pressed = "X";
        else if (OVRInput.GetDown(OVRInput.Button.Four)) pressed = "Y";
        else if (OVRInput.GetDown(OVRInput.Button.PrimaryIndexTrigger)) pressed = "sol tetik";
        else if (OVRInput.GetDown(OVRInput.Button.SecondaryIndexTrigger)) pressed = "sag tetik";
#if ENABLE_LEGACY_INPUT_MANAGER
        else if (Input.GetKeyDown(KeyCode.Space)) pressed = "Space";
#endif
        if (pressed != null)
        {
            inputState = "tus: " + pressed;
            Debug.Log("[VLM] tus algilandi: " + pressed);
            CaptureAndDetect();
        }

        if (autoCapture && Time.time >= nextAuto)
        {
            nextAuto = Time.time + autoInterval;
            Debug.Log("[VLM] otomatik cekim");
            inputState = "otomatik cekim";
            CaptureAndDetect();
        }

        if (Time.time >= nextHud)
        {
            nextHud = Time.time + 0.5f;
            RefreshHud();
        }
    }

    void RefreshHud()
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        permissionState = Permission.HasUserAuthorizedPermission(CameraPermission) ? "VAR" : "YOK";
#else
        permissionState = "editor";
#endif
        if (passthroughCamera == null) cameraState = "bilesen YOK";
        else cameraState = passthroughCamera.enabled ? (passthroughCamera.IsPlaying ? "CALISIYOR" : "calismiyor") : "kapali";

        float left = Mathf.Max(0f, nextAuto - Time.time);
        string msg = "VLM test\n" +
                     "Izin: " + permissionState + "\n" +
                     "Kamera: " + cameraState + "\n" +
                     "Giris: " + inputState + "\n" +
                     "Sonuc: " + resultState + "\n" +
                     (autoCapture ? "Otomatik: " + left.ToString("0") + " sn\n" : "") +
                     ExtraHud;
        if (statusText != null) statusText.text = msg;
    }

    [ContextMenu("Test Request")]
    void TestRequest() { RequestDetection(testImage); }

    public void CaptureAndDetect()
    {
        if (passthroughCamera == null) { SetResult("HATA: Passthrough Camera Access bileseni yok", true); return; }
        if (!passthroughCamera.IsPlaying) { SetResult("HATA: kamera calismiyor (izin?)", true); return; }
        if (busy) { SetResult("onceki istek suruyor, bekle"); return; }

        LastCapturePose = passthroughCamera.GetCameraPose();
        Vector2Int res = passthroughCamera.CurrentResolution;
        var colors = passthroughCamera.GetColors();
        var tex = new Texture2D(res.x, res.y, TextureFormat.RGBA32, false);
        tex.SetPixelData(colors, 0);
        tex.Apply();
        SetResult("kare alindi " + res.x + "x" + res.y + ", gonderiliyor...");
        RequestDetection(tex);
        Destroy(tex);
    }

    public void RequestDetection(Texture2D tex = null)
    {
        if (tex == null) tex = testImage;
        if (tex == null) { SetResult("HATA: gorsel yok", true); return; }
        byte[] jpg;
        try { jpg = tex.EncodeToJPG(90); }
        catch (Exception e) { SetResult("HATA: JPG olusmadi: " + e.Message, true); return; }
        StartCoroutine(Send(jpg));
    }

    IEnumerator Send(byte[] jpg)
    {
        busy = true;
        string url = serverUrl.TrimEnd('/') + "/detect";
        if (!string.IsNullOrEmpty(query)) url += "?q=" + UnityWebRequest.EscapeURL(query);
        Debug.Log("[VLM] POST " + url + " (" + jpg.Length + " bayt)");

        using (var req = new UnityWebRequest(url, "POST"))
        {
            req.uploadHandler = new UploadHandlerRaw(jpg);
            req.downloadHandler = new DownloadHandlerBuffer();
            req.SetRequestHeader("Content-Type", "image/jpeg");
            req.timeout = 120;
            float t0 = Time.time;
            yield return req.SendWebRequest();
            busy = false;

            if (req.result != UnityWebRequest.Result.Success)
            {
                SetResult("HATA: " + req.result + " - " + req.error, true);
                yield break;
            }

            DetectResponse resp = null;
            try { resp = JsonUtility.FromJson<DetectResponse>(req.downloadHandler.text); }
            catch (Exception e) { SetResult("HATA: JSON okunamadi: " + e.Message, true); yield break; }

            if (resp == null || !string.IsNullOrEmpty(resp.error))
            {
                SetResult("HATA: sunucu: " + (resp != null ? resp.error : "bos cevap"), true);
                yield break;
            }

            var sb = new StringBuilder();
            int n = resp.detections != null ? resp.detections.Length : 0;
            for (int i = 0; i < n; i++)
            {
                var d = resp.detections[i];
                sb.Append(d.label).Append(i < n - 1 ? ", " : "");
                if (d.bbox_norm != null && d.bbox_norm.Length == 4)
                    Debug.Log("[VLM]   " + d.label + " norm=[" + string.Join(", ", d.bbox_norm) + "]");
            }
            SetResult(n + " nesne (" + (Time.time - t0).ToString("0.0") + " sn): " + sb);
            if (publishToRos && ros != null)
            {
                try { ros.Publish(rosTopic, new StringMsg(req.downloadHandler.text)); }
                catch (Exception e) { Debug.LogWarning("[VLM] ROS publish hatasi: " + e.Message); }
            }
            OnDetections?.Invoke(resp);
        }
    }

    void SetResult(string msg, bool isError = false)
    {
        resultState = msg;
        if (isError) Debug.LogError("[VLM] " + msg); else Debug.Log("[VLM] " + msg);
        RefreshHud();
    }
}