/* Captures what Windows is playing (WASAPI loopback) and sends it to the ESP32.
 * Runs without a window: right-click its tray icon to exit. */
#define COBJMACROS
#define INITGUID
#include <windows.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <endpointvolume.h>
#include <shellapi.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "audio_protocol.h"
#include "tray_icon.h"

#define WM_TRAY   (WM_APP + 1)
#define WM_STATUS (WM_APP + 2)   /* wParam: 1 = working, 0 = waiting */
#define ID_EXIT   1

static HWND g_wnd;
static volatile LONG g_quit;
static char g_status[96] = "Starting";
static const char *g_port_arg;

static void set_status(int ok, const char *text)
{
    snprintf(g_status, sizeof(g_status), "%s", text);
    PostMessageA(g_wnd, WM_STATUS, ok, 0);
}

static void find_port(char *out, size_t n)
{
    HKEY k;
    snprintf(out, n, "COM3");
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &k)) return;
    for (DWORD i = 0;; i++) {
        char name[256]; BYTE val[64]; DWORD nl = sizeof(name), vl = sizeof(val) - 1, type;
        if (RegEnumValueA(k, i, name, &nl, NULL, &type, val, &vl)) break;
        val[vl] = 0;
        if (strstr(name, "Silabser") || strstr(name, "VCP")) { snprintf(out, n, "%s", (char *)val); break; }
    }
    RegCloseKey(k);
}

static HANDLE open_port(const char *port)
{
    char path[64];
    snprintf(path, sizeof(path), "\\\\.\\%s", port);
    HANDLE h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) return h;
    DCB d = {0}; d.DCBlength = sizeof(d);
    GetCommState(h, &d);
    d.BaudRate = AP_BAUD; d.ByteSize = 8; d.Parity = NOPARITY; d.StopBits = ONESTOPBIT;
    d.fBinary = TRUE; d.fOutxCtsFlow = FALSE; d.fOutX = d.fInX = FALSE;
    d.fDtrControl = DTR_CONTROL_DISABLE; d.fRtsControl = RTS_CONTROL_DISABLE;
    if (!SetCommState(h, &d)) { CloseHandle(h); return INVALID_HANDLE_VALUE; }
    COMMTIMEOUTS t = {MAXDWORD, 0, 0, 0, 1000};   /* reads return at once */
    SetCommTimeouts(h, &t);
    return h;
}

/* Loopback audio can arrive before Windows applies its volume, so apply it here. */
static float windows_gain(IAudioEndpointVolume *vol)
{
    BOOL mute = FALSE; float level = 1, db = 0;
    if (!vol) return 1;
    IAudioEndpointVolume_GetMute(vol, &mute);
    IAudioEndpointVolume_GetMasterVolumeLevelScalar(vol, &level);
    if (mute || level <= 0) return 0;
    if (FAILED(IAudioEndpointVolume_GetMasterVolumeLevel(vol, &db)) || db >= 0) return 1;
    return powf(10.0f, db / 20.0f);
}

static void press_media_key(char k)
{
    INPUT in[2] = {0};
    in[0].type = in[1].type = INPUT_KEYBOARD;
    in[0].ki.wVk = in[1].ki.wVk = k == 'N' ? VK_MEDIA_NEXT_TRACK : k == 'B' ? VK_MEDIA_PREV_TRACK : VK_MEDIA_PLAY_PAUSE;
    in[0].ki.dwFlags = KEYEVENTF_EXTENDEDKEY;
    in[1].ki.dwFlags = KEYEVENTF_EXTENDEDKEY | KEYEVENTF_KEYUP;
    SendInput(2, in, sizeof(INPUT));
}

/* returns 1 to restart capture (output device changed), 0 if the port is gone */
static int run(HANDLE com, FILE *log)
{
    IMMDeviceEnumerator *en = NULL; IMMDevice *dev = NULL;
    IAudioClient *ac = NULL; IAudioCaptureClient *cap = NULL;
    IAudioEndpointVolume *vol = NULL;
    static int16_t block[AP_FRAMES * 2];
    static uint8_t pkt[AP_PACKET], rx[512];
    static adpcm_t l, r;
    static ap_keys_t keys;
    int fill = 0, result = 1;
    DWORD last = GetTickCount();

    WAVEFORMATEX wf = {0};
    wf.wFormatTag = WAVE_FORMAT_PCM; wf.nChannels = 2; wf.nSamplesPerSec = AP_RATE;
    wf.wBitsPerSample = 16; wf.nBlockAlign = 4; wf.nAvgBytesPerSec = AP_RATE * 4;

    if (FAILED(CoCreateInstance(&CLSID_MMDeviceEnumerator, NULL, CLSCTX_ALL, &IID_IMMDeviceEnumerator, (void **)&en)) ||
        FAILED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(en, eRender, eConsole, &dev)) ||
        FAILED(IMMDevice_Activate(dev, &IID_IAudioClient, CLSCTX_ALL, NULL, (void **)&ac)) ||
        FAILED(IAudioClient_Initialize(ac, AUDCLNT_SHAREMODE_SHARED,
               AUDCLNT_STREAMFLAGS_LOOPBACK | 0x80000000 /* AUTOCONVERTPCM */ | 0x08000000 /* SRC_DEFAULT_QUALITY */,
               2000000 /* 200 ms */, 0, &wf, NULL)) ||
        FAILED(IAudioClient_GetService(ac, &IID_IAudioCaptureClient, (void **)&cap)) ||
        FAILED(IAudioClient_Start(ac))) {
        set_status(0, "No Windows sound output to capture");
        Sleep(2000);
        goto done;
    }
    IMMDevice_Activate(dev, &IID_IAudioEndpointVolume, CLSCTX_ALL, NULL, (void **)&vol);
    set_status(1, "Sending PC sound to the ESP32");

    while (!g_quit) {
        UINT32 next = 0;
        HRESULT hr = IAudioCaptureClient_GetNextPacketSize(cap, &next);
        if (FAILED(hr)) goto done;
        while (next) {
            BYTE *data; UINT32 frames; DWORD flags;
            if (FAILED(IAudioCaptureClient_GetBuffer(cap, &data, &frames, &flags, NULL, NULL))) goto done;
            const int16_t *in = (const int16_t *)data;
            float gain = windows_gain(vol);
            for (UINT32 i = 0; i < frames; i++) {
                int16_t a = (flags & AUDCLNT_BUFFERFLAGS_SILENT) ? 0 : in[2 * i];
                int16_t b = (flags & AUDCLNT_BUFFERFLAGS_SILENT) ? 0 : in[2 * i + 1];
                block[2 * fill] = (int16_t)(a * gain); block[2 * fill + 1] = (int16_t)(b * gain);
                if (++fill == AP_FRAMES) {
                    DWORD wrote = 0;
                    ap_build_packet(pkt, &l, &r, block);
                    if (!WriteFile(com, pkt, sizeof(pkt), &wrote, NULL)) { result = 0; goto done; }
                    fill = 0;
                }
            }
            IAudioCaptureClient_ReleaseBuffer(cap, frames);
            if (FAILED(IAudioCaptureClient_GetNextPacketSize(cap, &next))) goto done;
        }
        DWORD got = 0;
        if (!ReadFile(com, rx, sizeof(rx), &got, NULL)) { result = 0; goto done; }
        for (DWORD i = 0; i < got; i++) {
            char k = ap_key_feed(&keys, (char)rx[i]);
            if (k) press_media_key(k);
        }
        if (got && log) { fwrite(rx, 1, got, log); fflush(log); }
        if (GetTickCount() - last >= 500) {
            last = GetTickCount();
            /* notice a changed default output device */
            IMMDevice *now = NULL; LPWSTR x = NULL, y = NULL; int changed = 0;
            if (SUCCEEDED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(en, eRender, eConsole, &now))) {
                IMMDevice_GetId(now, &x); IMMDevice_GetId(dev, &y);
                changed = x && y && wcscmp(x, y) != 0;
                CoTaskMemFree(x); CoTaskMemFree(y); IMMDevice_Release(now);
            }
            if (changed) goto done;
        }
        Sleep(4);
    }
done:
    if (vol) IAudioEndpointVolume_Release(vol);
    if (cap) IAudioCaptureClient_Release(cap);
    if (ac) { IAudioClient_Stop(ac); IAudioClient_Release(ac); }
    if (dev) IMMDevice_Release(dev);
    if (en) IMMDeviceEnumerator_Release(en);
    return result;
}

static DWORD WINAPI worker(void *arg)
{
    CoInitializeEx(NULL, COINIT_MULTITHREADED);
    FILE *log = fopen("esp32-log.txt", "wb");
    while (!g_quit) {
        char port[64];
        if (g_port_arg) snprintf(port, sizeof(port), "%s", g_port_arg); else find_port(port, sizeof(port));
        HANDLE com = open_port(port);
        if (com == INVALID_HANDLE_VALUE) {
            char t[96];
            snprintf(t, sizeof(t), "Waiting for the ESP32 (%s)", port);
            set_status(0, t);
        } else {
            while (!g_quit && run(com, log)) Sleep(200);
            CloseHandle(com);
        }
        for (int i = 0; i < 20 && !g_quit; i++) Sleep(100);
    }
    if (log) fclose(log);
    CoUninitialize();
    return 0;
}

static HICON make_icon(uint32_t rgb)
{
    static uint32_t px[TRAY_N * TRAY_N];
    static const uint8_t mask[TRAY_N * TRAY_N / 8];
    tray_draw(px, rgb);
    ICONINFO ii = {TRUE, 0, 0, CreateBitmap(TRAY_N, TRAY_N, 1, 1, mask), CreateBitmap(TRAY_N, TRAY_N, 1, 32, px)};
    HICON h = CreateIconIndirect(&ii);
    DeleteObject(ii.hbmMask); DeleteObject(ii.hbmColor);
    return h;
}

static LRESULT CALLBACK wnd_proc(HWND w, UINT m, WPARAM wp, LPARAM lp)
{
    static NOTIFYICONDATAA nid;
    static HICON on, off;
    static UINT taskbar_created;
    if (m == WM_CREATE) {
        on = make_icon(0x2E9E5B); off = make_icon(0x808080);
        taskbar_created = RegisterWindowMessageA("TaskbarCreated");
        nid.cbSize = sizeof(nid); nid.hWnd = w; nid.uID = 1;
        nid.uFlags = NIF_ICON | NIF_MESSAGE | NIF_TIP;
        nid.uCallbackMessage = WM_TRAY; nid.hIcon = off;
        snprintf(nid.szTip, sizeof(nid.szTip), "AirPods sender");
        Shell_NotifyIconA(NIM_ADD, &nid);
        return 0;
    }
    if (m == WM_STATUS) {
        nid.hIcon = wp ? on : off;
        snprintf(nid.szTip, sizeof(nid.szTip), "AirPods sender: %s", g_status);
        if (!Shell_NotifyIconA(NIM_MODIFY, &nid)) Shell_NotifyIconA(NIM_ADD, &nid);
        return 0;
    }
    if (m == WM_TRAY && (LOWORD(lp) == WM_RBUTTONUP || LOWORD(lp) == WM_LBUTTONUP)) {
        POINT pt;
        HMENU menu = CreatePopupMenu();
        AppendMenuA(menu, MF_STRING | MF_GRAYED, 0, g_status);
        AppendMenuA(menu, MF_SEPARATOR, 0, NULL);
        AppendMenuA(menu, MF_STRING, ID_EXIT, "Exit");
        GetCursorPos(&pt);
        SetForegroundWindow(w);   /* so the menu closes when you click elsewhere */
        TrackPopupMenu(menu, TPM_RIGHTBUTTON, pt.x, pt.y, 0, w, NULL);
        PostMessageA(w, WM_NULL, 0, 0);
        DestroyMenu(menu);
        return 0;
    }
    if (m == WM_COMMAND && LOWORD(wp) == ID_EXIT) { DestroyWindow(w); return 0; }
    if (m == WM_DESTROY) { Shell_NotifyIconA(NIM_DELETE, &nid); PostQuitMessage(0); return 0; }
    if (taskbar_created && m == taskbar_created) { Shell_NotifyIconA(NIM_ADD, &nid); return 0; }
    return DefWindowProcA(w, m, wp, lp);
}

int WINAPI WinMain(HINSTANCE inst, HINSTANCE prev, LPSTR cmd, int show)
{
    CreateMutexA(NULL, TRUE, "airpods-sender-running");
    if (GetLastError() == ERROR_ALREADY_EXISTS) {
        MessageBoxA(NULL, "It is already running. Look for its icon near the clock (click the ^ arrow).",
                    "AirPods sender", MB_OK | MB_ICONINFORMATION);
        return 0;
    }
    if (cmd && *cmd) g_port_arg = cmd;
    WNDCLASSA wc = {0};
    wc.lpfnWndProc = wnd_proc; wc.hInstance = inst; wc.lpszClassName = "airpods-sender";
    RegisterClassA(&wc);
    /* a normal but never shown window, so it hears when Explorer restarts */
    g_wnd = CreateWindowA("airpods-sender", "AirPods sender", WS_OVERLAPPED, 0, 0, 0, 0, NULL, NULL, inst, NULL);
    if (!g_wnd) return 1;
    HANDLE th = CreateThread(NULL, 0, worker, NULL, 0, NULL);
    MSG msg;
    while (GetMessageA(&msg, NULL, 0, 0) > 0) { TranslateMessage(&msg); DispatchMessageA(&msg); }
    InterlockedExchange(&g_quit, 1);
    WaitForSingleObject(th, 3000);
    return 0;
}
