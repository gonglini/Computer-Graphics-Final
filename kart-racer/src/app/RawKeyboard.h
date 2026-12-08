#pragma once

#include <QAbstractNativeEventFilter>
#include <QByteArray>

#include <array>

// Physical keyboard state from Windows Raw Input (scan codes). Qt's key events depend on NumLock,
// Shift (Windows injects fake Shift up / down around numpad keys while Shift is held) and the IME,
// and releases can get lost -> keys "stuck". Raw input sees the physical keys only.
class RawKeyboard : public QAbstractNativeEventFilter
{
public:
    enum Key { Up = 0, Down, Left, Right, Drift, Boost, Count };

    bool registerWindow(void* hwnd);
    bool active() const { return m_active; }
    bool down(Key k) const { return m_down[k]; }
    // the key of the pair pressed last (for both held at once)
    int lastHorizontal() const { return m_lastH; }
    int lastVertical() const { return m_lastV; }
    void clear();

    // directions: physical state polled every frame (no missed releases); Shift / Ctrl from raw input
    void poll();

    bool nativeEventFilter(const QByteArray& eventType, void* message, qintptr* result) override;

private:
    void set(Key k, bool on);
    std::array<bool, Count> m_down{};
    bool m_active = false;
    bool m_rawSeen = false;
    bool m_rawDrift = false, m_rawBoost = false;
    int m_lastH = Left, m_lastV = Up;
};
