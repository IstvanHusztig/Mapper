#include "window_frame.h"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>

#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

#include <utility>

namespace
{
    // the program has one window
    WNDPROC next_procedure = nullptr;
    std::function<bool(float, float)> drags_window;
    std::function<void()> pressed_on_frame;

    // how far from the window's edge the mouse resizes it
    int resize_border(HWND window)
    {
        const UINT dpi = GetDpiForWindow(window);
        return GetSystemMetricsForDpi(SM_CYSIZEFRAME, dpi) + GetSystemMetricsForDpi(SM_CXPADDEDBORDER, dpi);
    }

    LRESULT CALLBACK procedure(HWND window, UINT message, WPARAM wparam, LPARAM lparam)
    {
        switch (message)
        {
        case WM_NCCALCSIZE:
            if (wparam)
            {
                // Windows' frame at the sides and the bottom, none at the top. A maximized window reaches beyond the
                // screen by its frame.
                RECT &area = reinterpret_cast<NCCALCSIZE_PARAMS *>(lparam)->rgrc[0];
                const LONG top = area.top;
                DefWindowProcW(window, message, wparam, lparam);
                area.top = top + (IsZoomed(window) ? resize_border(window) : 0);
                return 0;
            }
            break;
        case WM_NCLBUTTONDOWN:
        case WM_NCRBUTTONDOWN:
            // Windows takes this press (to move the window): the program's own menus never see it
            if (wparam == HTCAPTION && pressed_on_frame)
                pressed_on_frame();
            break;
        case WM_NCACTIVATE:
            // -1: without drawing a title bar over the content
            return DefWindowProcW(window, message, wparam, -1);
        case WM_NCHITTEST:
        {
            const LRESULT hit = DefWindowProcW(window, message, wparam, lparam);
            if (hit != HTCLIENT)
                return hit;
            POINT at{GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam)};
            ScreenToClient(window, &at);
            if (!IsZoomed(window) && at.y < resize_border(window))
            {
                RECT content;
                GetClientRect(window, &content);
                const int corner = 2 * resize_border(window);
                return at.x < corner ? HTTOPLEFT : at.x >= content.right - corner ? HTTOPRIGHT : HTTOP;
            }
            if (drags_window(static_cast<float>(at.x), static_cast<float>(at.y)))
                return HTCAPTION;
            return HTCLIENT;
        }
        }
        return CallWindowProcW(next_procedure, window, message, wparam, lparam);
    }
}

bool hide_title_bar(GLFWwindow *window, std::function<bool(float x, float y)> drags, std::function<void()> pressed)
{
    const HWND handle = glfwGetWin32Window(window);
    drags_window = std::move(drags);
    pressed_on_frame = std::move(pressed);
    next_procedure = reinterpret_cast<WNDPROC>(SetWindowLongPtrW(handle, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(&procedure)));
    SetWindowPos(handle, nullptr, 0, 0, 0, 0, SWP_FRAMECHANGED | SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE);
    return true;
}
#else
bool hide_title_bar(GLFWwindow *, std::function<bool(float x, float y)>, std::function<void()>)
{
    return false;
}
#endif
