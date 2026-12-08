#include "RawKeyboard.h"

#include <cstdio>
#include <cstdlib>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

// Physical keys are tracked by their scan code (+ E0 flag), never by the virtual-key code:
// with NumLock on and Shift held Windows turns the keypad keys into arrow keys, so a keypad key
// pressed before Shift is released as an *arrow* key and its own virtual key stays "down" forever
// (GetAsyncKeyState / Qt both keep it pressed -> the kart pulls to one side on its own).
namespace
{
enum Phys
{
    PNum8, PNum5, PNum4, PNum6, PUp, PDown, PLeft, PRight, PW, PS, PA, PD, PLShift, PLCtrl, PCount
};
bool g_phys[PCount] = {};
bool g_physSeen = false;
}

bool RawKeyboard::registerWindow(void* hwnd)
{
#ifdef _WIN32
    RAWINPUTDEVICE rid;
    rid.usUsagePage = 0x01;   // generic desktop
    rid.usUsage = 0x06;       // keyboard
    rid.dwFlags = 0;          // only while our window has the focus
    rid.hwndTarget = static_cast<HWND>(hwnd);
    m_active = RegisterRawInputDevices(&rid, 1, sizeof(rid)) != FALSE;
#else
    (void)hwnd;
#endif
    return m_active;
}

void RawKeyboard::set(Key k, bool on)
{
    if (on && !m_down[k])
    {
        if (k == Left || k == Right) m_lastH = k;
        if (k == Up || k == Down) m_lastV = k;
    }
    m_down[k] = on;
}

bool RawKeyboard::nativeEventFilter(const QByteArray& eventType, void* message, qintptr*)
{
#ifdef _WIN32
    if (eventType != "windows_generic_MSG")
        return false;
    const MSG* msg = static_cast<const MSG*>(message);
    if (msg->message == WM_KILLFOCUS || (msg->message == WM_ACTIVATEAPP && msg->wParam == FALSE))
    {
        clear();
        return false;
    }
    if (msg->message != WM_INPUT)
        return false;
    RAWINPUT raw;
    UINT size = sizeof(raw);
    if (GetRawInputData(reinterpret_cast<HRAWINPUT>(msg->lParam), RID_INPUT, &raw, &size, sizeof(RAWINPUTHEADER)) == UINT(-1) ||
        raw.header.dwType != RIM_TYPEKEYBOARD)
        return false;
    const RAWKEYBOARD& kb = raw.data.keyboard;
    const bool e0 = (kb.Flags & RI_KEY_E0) != 0;
    const bool down = (kb.Flags & RI_KEY_BREAK) == 0;
    int p = -1;
    switch (kb.MakeCode)
    {
    case 0x48: p = e0 ? PUp : PNum8; break;
    case 0x4C: p = e0 ? -1 : PNum5; break;
    case 0x50: p = e0 ? PDown : -1; break;
    case 0x4B: p = e0 ? PLeft : PNum4; break;
    case 0x4D: p = e0 ? PRight : PNum6; break;
    case 0x11: p = PW; break;
    case 0x1F: p = PS; break;
    case 0x1E: p = PA; break;
    case 0x20: p = PD; break;
    case 0x2A: p = e0 ? -1 : PLShift; break;   // E0 2A = the fake shifts Windows injects around keypad keys
    case 0x1D: p = e0 ? -1 : PLCtrl; break;    // right Ctrl carries E0
    default: break;
    }
    if (p >= 0)
    {
        g_phys[p] = down;
        g_physSeen = true;
        m_rawSeen = true;
    }
    if (std::getenv("KART_KEYLOG"))
    {
        if (FILE* f = std::fopen("C:/dev/kart-racer-build/keylog.txt", "a"))
        {
            std::fprintf(f, "make=%02X e0=%d %s vkey=%02X\n", kb.MakeCode, e0 ? 1 : 0, down ? "down" : "up", kb.VKey);
            std::fclose(f);
        }
    }
#else
    (void)eventType;
    (void)message;
#endif
    return false;   // Qt still gets its key events (R, C, G, F1 ...)
}

void RawKeyboard::clear()
{
    m_down.fill(false);
    m_rawDrift = m_rawBoost = false;
    for (bool& b : g_phys)
        b = false;
}

void RawKeyboard::poll()
{
#ifdef _WIN32
    if (g_physSeen)
    {
        // physical keys (scan codes): immune to the NumLock / Shift translation
        set(Up, g_phys[PNum8] || g_phys[PUp] || g_phys[PW]);
        set(Down, g_phys[PNum5] || g_phys[PDown] || g_phys[PS]);
        set(Left, g_phys[PNum4] || g_phys[PLeft] || g_phys[PA]);
        set(Right, g_phys[PNum6] || g_phys[PRight] || g_phys[PD]);
        set(Drift, g_phys[PLShift]);
        set(Boost, g_phys[PLCtrl]);
    }
    else
    {
        // no raw input yet: virtual-key state as a fallback
        auto k = [](int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
        set(Up, k(VK_NUMPAD8) || k(VK_UP) || k('W'));
        set(Down, k(VK_NUMPAD5) || k(VK_CLEAR) || k(VK_DOWN) || k('S'));
        set(Left, k(VK_NUMPAD4) || k(VK_LEFT) || k('A'));
        set(Right, k(VK_NUMPAD6) || k(VK_RIGHT) || k('D'));
        set(Drift, k(VK_LSHIFT));
        set(Boost, k(VK_LCONTROL));
    }
    m_active = true;
#endif
}
