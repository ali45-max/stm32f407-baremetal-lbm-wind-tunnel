#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>

constexpr int NX = 64;
constexpr int NY = 28;
constexpr int SCALE = 16;
constexpr const char* COM_PORT = "\\\\.\\COM7";

uint32_t pixels[NX * NY];
uint32_t lut[256];
BITMAPINFO bmi{};
HANDLE hSerial = INVALID_HANDLE_VALUE;
uint8_t last_tx_x = 22, last_tx_y = 14;
int8_t  wheel_aoa = 0;
int8_t  last_tx_aoa = 0;

void init_colormap() {
    lut[0] = 0x00121214; // NACA 0012 Kanat Kesiti
    for (int v = 1; v < 256; ++v) {
        float t = v / 255.0f;
        uint8_t r = static_cast<uint8_t>(255.0f * fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * t - 3.0f))));
        uint8_t g = static_cast<uint8_t>(255.0f * fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * t - 2.0f))));
        uint8_t b = static_cast<uint8_t>(255.0f * fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * t - 1.0f))));
        lut[v] = (r << 16) | (g << 8) | b;
    }
}

void send_control_packet() {
    if (hSerial == INVALID_HANDLE_VALUE) return;
    uint8_t cmd[5] = { 0xBB, 0x66, last_tx_x, last_tx_y, static_cast<uint8_t>(wheel_aoa) };
    DWORD written = 0;
    WriteFile(hSerial, cmd, 5, &written, nullptr);
}

void update_mouse_pos(HWND hwnd, int mx, int my) {
    RECT rc{};
    GetClientRect(hwnd, &rc);
    if (rc.right <= 0 || rc.bottom <= 0) return;

    int gx = (mx * NX) / rc.right;
    int gy = (my * NY) / rc.bottom;
    if (gx < 12) gx = 12;
    if (gx > NX - 18) gx = NX - 18;
    if (gy < 6) gy = 6;
    if (gy > NY - 6) gy = NY - 6;

    uint8_t ux = static_cast<uint8_t>(gx);
    uint8_t uy = static_cast<uint8_t>(gy);
    if (ux != last_tx_x || uy != last_tx_y) {
        last_tx_x = ux;
        last_tx_y = uy;
        send_control_packet();
    }
}

void blit(HWND hwnd, HDC hdc) {
    RECT rc{};
    GetClientRect(hwnd, &rc);
    SetStretchBltMode(hdc, HALFTONE);
    SetBrushOrgEx(hdc, 0, 0, nullptr);
    StretchDIBits(hdc, 0, 0, rc.right, rc.bottom, 0, 0, NX, NY,
                  pixels, &bmi, DIB_RGB_COLORS, SRCCOPY);
}

LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (msg == WM_MOUSEMOVE) {
        update_mouse_pos(hwnd, LOWORD(lParam), HIWORD(lParam));
        return 0;
    }
    if (msg == WM_MOUSEWHEEL) {
        int delta = GET_WHEEL_DELTA_WPARAM(wParam);
        wheel_aoa += (delta > 0) ? 2 : -2;
        if (wheel_aoa >  25) wheel_aoa =  25;
        if (wheel_aoa < -18) wheel_aoa = -18;
        if (wheel_aoa != last_tx_aoa) {
            last_tx_aoa = wheel_aoa;
            send_control_packet();
        }
        return 0;
    }
    if (msg == WM_PAINT) {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);
        blit(hwnd, hdc);
        EndPaint(hwnd, &ps);
        return 0;
    }
    if (msg == WM_DESTROY) { PostQuitMessage(0); return 0; }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

int main() {
    init_colormap();
    hSerial = CreateFileA(COM_PORT, GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                          OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (hSerial == INVALID_HANDLE_VALUE) {
        printf("COM7 acilamadi!\n");
        return 1;
    }

    SetupComm(hSerial, 65536, 4096);
    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(hSerial, &dcb);
    dcb.BaudRate = 921600;
    dcb.ByteSize = 8;
    dcb.StopBits = ONESTOPBIT;
    dcb.Parity = NOPARITY;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    SetCommState(hSerial, &dcb);

    COMMTIMEOUTS timeouts{MAXDWORD, 0, 0, 0, 0};
    SetCommTimeouts(hSerial, &timeouts);
    PurgeComm(hSerial, PURGE_RXCLEAR | PURGE_TXCLEAR);

    WNDCLASSA wc{};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleA(nullptr);
    wc.lpszClassName = "STM32NACA0012Tunnel";
    wc.hCursor = LoadCursorA(nullptr, IDC_CROSS);
    RegisterClassA(&wc);

    HWND hwnd = CreateWindowA("STM32NACA0012Tunnel", "STM32F407 NACA 0012 Wind Tunnel | MEMS + CFD",
                              WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT,
                              NX * SCALE + 16, NY * SCALE + 39, nullptr, nullptr, wc.hInstance, nullptr);

    HDC hdc = GetDC(hwnd);
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = NX;
    bmi.bmiHeader.biHeight = -NY;
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;

    std::vector<uint8_t> stream;
    stream.reserve(65536);
    uint8_t rx_chunk[16384];
    const size_t FRAME_BYTES = NX * NY;
    const size_t PKT_SIZE = 4 + FRAME_BYTES + 12;

    float aoa_deg = 0.0f, cl = 0.0f, cd = 0.0f;
    uint32_t title_div = 0;

    MSG msg{};
    while (true) {
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) return 0;
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }

        DWORD bytes_read = 0;
        if (ReadFile(hSerial, rx_chunk, sizeof(rx_chunk), &bytes_read, nullptr) && bytes_read > 0) {
            stream.insert(stream.end(), rx_chunk, rx_chunk + bytes_read);
        }

        bool got_latest = false;
        const uint8_t* latest_frame = nullptr;

        while (stream.size() >= PKT_SIZE) {
            if (stream[0] == 0xAA && stream[1] == 0x55 && stream[2] == 0xAA && stream[3] == 0x55) {
                latest_frame = stream.data() + 4;
                std::memcpy(&aoa_deg, stream.data() + 4 + FRAME_BYTES,     4);
                std::memcpy(&cl,      stream.data() + 4 + FRAME_BYTES + 4, 4);
                std::memcpy(&cd,      stream.data() + 4 + FRAME_BYTES + 8, 4);
                got_latest = true;
                stream.erase(stream.begin(), stream.begin() + PKT_SIZE);
            } else {
                stream.erase(stream.begin());
            }
        }

        if (got_latest && latest_frame) {
            for (int i = 0; i < NX * NY; ++i) pixels[i] = lut[latest_frame[i]];
            blit(hwnd, hdc);

            if (++title_div >= 6) {
                title_div = 0;
                char title[160];
                float ld = (fabsf(cd) > 0.01f) ? (cl / cd) : 0.0f;
                snprintf(title, sizeof(title),
                         "STM32F407 NACA 0012 HIL Wind Tunnel  |  AoA: %+.1f deg  |  CL: %+.3f  |  CD: %.3f  |  L/D: %+.2f",
                         aoa_deg, cl, cd, ld);
                SetWindowTextA(hwnd, title);
            }
        } else {
            SwitchToThread();
        }
    }
}
