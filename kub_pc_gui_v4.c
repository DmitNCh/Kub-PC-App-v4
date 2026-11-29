#define __USE_MINGW_ANSI_STDIO 1
#define _WIN32_WINNT 0x0601
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define PORT_KUB    7777
#define PACKET_SIZE 61
#define SIG_KUB     0x4B554233u

typedef struct { double lat, lon; } Pt;
static Pt g_trk[25000];
static int g_pts = 0, g_rx_cnt = 0, g_lock_cnt = 0;
static int g_neuro_pc = 1, g_neuro_sm = 0, g_gps_ok = 0;
static int g_phase_sm = 0, g_phase_pc = 0, g_load_sm = 0;
static int32_t g_lat_mk = 55487947, g_lon_mk = 37294501, g_dist_m = 0;
static uint16_t g_acc_m = 100;

static uint8_t g_plita[25][25], g_neuro[25][25], g_gran_pc[25], g_gran_sm[25];
static uint32_t g_ep = 0, g_ep_sm = 0;
static int64_t g_qpc_freq = 1000000, g_qpc_start = 0;
static int64_t g_last_sm_tx = 0, g_recv_sm_us = 0, g_shift_us = 0, g_rtt_us = 0, g_last_pkt_us = 0;

static char g_ts[64] = "100.83.40.39", g_lan[64] = "0.0.0.0", g_ph[64] = "100.67.82.51";
static int g_bind_ok = 0;
static SOCKET g_sock = INVALID_SOCKET;
static HWND hEd;
static HBRUSH hBrBg, hBrEdit;
static HFONT hFm, hFu;
static wchar_t g_board_txt[2048] = L"Запуск ядра КУБ ПК v4...";

static int64_t now_us(void) {
    LARGE_INTEGER c; QueryPerformanceCounter(&c);
    return (int64_t)((double)(c.QuadPart - g_qpc_start) * 1000000.0 / (double)g_qpc_freq);
}

static void wr32(uint8_t *b, uint32_t v) { memcpy(b, &v, 4); }
static void wr64(uint8_t *b, int64_t v)  { memcpy(b, &v, 8); }
static void wr16(uint8_t *b, uint16_t v) { memcpy(b, &v, 2); }
static uint32_t rd32(const uint8_t *b)   { uint32_t v; memcpy(&v, b, 4); return v; }
static int32_t  rds32(const uint8_t *b)  { int32_t v;  memcpy(&v, b, 4); return v; }
static int64_t  rd64(const uint8_t *b)   { int64_t v;  memcpy(&v, b, 8); return v; }
static uint16_t rd16(const uint8_t *b)   { uint16_t v; memcpy(&v, b, 2); return v; }

static double dist_m(double a1, double o1, double a2, double o2) {
    double p = 3.141592653589793 / 180.0, da = (a2-a1)*p, do_ = (o2-o1)*p;
    double a = sin(da/2)*sin(da/2) + cos(a1*p)*cos(a2*p)*sin(do_/2)*sin(do_/2);
    return 12742000.0 * atan2(sqrt(a), sqrt(1.0-a));
}

static void add_pt(int32_t lat_mk, int32_t lon_mk) {
    if (lat_mk == 0 || lon_mk == 0) return;
    double la = lat_mk / 1000000.0, lo = lon_mk / 1000000.0;
    if (la < 10.0 || la > 85.0 || lo < 10.0 || lo > 180.0) return;
    if (g_pts > 0) {
        double d = dist_m(g_trk[g_pts-1].lat, g_trk[g_pts-1].lon, la, lo);
        if (d >= 1.5 && d < 500.0 && g_pts < 24999) g_trk[g_pts++] = (Pt){la, lo};
    } else g_trk[g_pts++] = (Pt){la, lo};
}

static void save_gpx(HWND hw) {
    FILE *f = fopen("маршрут_пк_v4.gpx", "w");
    if (!f) f = fopen("kub_route_v4.gpx", "w");
    if (!f) return;
    fprintf(f, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"KUB-PC-v4\"><trk><name>KUB Run</name><trkseg>\n");
    for (int i=0; i<g_pts; i++) fprintf(f, "<trkpt lat=\"%.6f\" lon=\"%.6f\"/>\n", g_trk[i].lat, g_trk[i].lon);
    fprintf(f, "</trkseg></trk></gpx>\n");
    fclose(f);
    if (hw) MessageBoxW(hw, L"Маршрут сохранён в файл маршрут_пк_v4.gpx!", L"КУБ-КООРДИНАТОР ПК v4", MB_OK | MB_ICONINFORMATION);
}

static void find_ips(void) {
    char h[256];
    if (gethostname(h, sizeof(h)) == 0) {
        struct hostent *he = gethostbyname(h);
        if (he) for (int i=0; he->h_addr_list[i]; i++) {
            struct in_addr a; memcpy(&a, he->h_addr_list[i], sizeof(a));
            char *ip = inet_ntoa(a);
            if (!ip) continue;
            if (!strncmp(ip, "100.", 4)) strncpy(g_ts, ip, 63);
            else if (!strncmp(ip, "192.168.", 8) || !strncmp(ip, "10.", 3)) strncpy(g_lan, ip, 63);
        }
    }
}
static void step_neuro_cube(void) {
    int sumW = 0, maxW = 0;
    int gx = (abs(g_lat_mk) % 25), gy = (abs(g_lon_mk) % 25);
    if (g_last_pkt_us > 0 && g_neuro[gy][gx] < 250) g_neuro[gy][gx] += 2;
    for (int y=0; y<25; y++) {
        int acc = 0;
        for (int x=0; x<25; x++) {
            uint8_t nb = g_plita[(y+24)%25][x] + g_plita[y][(x+1)%25] + (g_gran_sm[x] & 3);
            g_plita[y][x] = (uint8_t)((g_plita[y][x] + nb + 1) % 7);
            if (g_ep % 20 == 0 && g_neuro[y][x] > 1 && !(x==gx && y==gy)) g_neuro[y][x]--;
            sumW += g_neuro[y][x];
            if (g_neuro[y][x] > maxW) maxW = g_neuro[y][x];
            acc += g_plita[y][x];
        }
        g_gran_pc[y] = (uint8_t)(acc / 25);
    }
    int w = (maxW >> 1) + (sumW / 625);
    g_neuro_pc = w > 255 ? 255 : (w < 1 ? 1 : w);
}

static void parse_sm_pkt(const uint8_t *b, int64_t rx_us) {
    if (rd32(b) != SIG_KUB) return;
    if (b[35] != 0x55) return;
    g_ep_sm = rd32(b + 4);
    int64_t tx_sm = rd64(b + 8);
    int64_t echo_pc = rd64(b + 16);
    g_shift_us = rd64(b + 24);
    g_load_sm = rd16(b + 32);
    g_phase_sm = b[34];

    int32_t la = rds32(b + 36), lo = rds32(b + 40);
    int32_t dm = rds32(b + 44);
    uint16_t ac = rd16(b + 48);
    g_gps_ok = b[50];
    g_neuro_sm = b[51];
    memcpy(g_gran_sm, b + 52, 9);

    if (la != 0 && lo != 0) { g_lat_mk = la; g_lon_mk = lo; add_pt(la, lo); }
    if (dm >= 0) g_dist_m = dm;
    if (ac > 0) g_acc_m = ac;

    if (echo_pc > 0 && rx_us > echo_pc) g_rtt_us = rx_us - echo_pc;
    g_last_sm_tx = tx_sm;
    g_recv_sm_us = rx_us;
    g_last_pkt_us = rx_us;
    g_rx_cnt++;
    g_lock_cnt++;
    g_phase_pc = (g_lock_cnt >= 3) ? 2 : 1;
}

static void send_pc_pkt(struct sockaddr_in *dst) {
    if (g_sock == INVALID_SOCKET) return;
    uint8_t tx[PACKET_SIZE];
    memset(tx, 0, PACKET_SIZE);
    int64_t t_now = now_us();
    int64_t echo_out = (g_last_sm_tx > 0 && t_now >= g_recv_sm_us) ? (g_last_sm_tx + (t_now - g_recv_sm_us)) : 0;

    MEMORYSTATUSEX ms = {sizeof(ms)}; GlobalMemoryStatusEx(&ms);
    uint16_t load_pc = (uint16_t)(ms.dwMemoryLoad * 10);

    wr32(tx + 0,  SIG_KUB);
    wr32(tx + 4,  g_ep);
    wr64(tx + 8,  t_now);
    wr64(tx + 16, echo_out);
    wr64(tx + 24, g_shift_us);
    wr16(tx + 32, load_pc);
    tx[34] = (uint8_t)g_phase_pc;
    tx[35] = 0xAA;
    wr32(tx + 36, (uint32_t)g_lat_mk);
    wr32(tx + 40, (uint32_t)g_lon_mk);
    wr32(tx + 44, (uint32_t)g_dist_m);
    wr16(tx + 48, g_acc_m);
    tx[50] = (uint8_t)g_gps_ok;
    tx[51] = (uint8_t)g_neuro_pc;
    memcpy(tx + 52, g_gran_pc, 9);

    sendto(g_sock, (const char*)tx, PACKET_SIZE, 0, (struct sockaddr*)dst, sizeof(*dst));
}

static void build_text(void) {
    char sl[26];
    for (int i=0; i<25; i++) sl[i] = ((g_gran_pc[i] + g_plita[24][i]) & 1) ? '#' : '+';
    sl[25] = 0;

    int64_t t = now_us();
    int online = (g_last_pkt_us > 0 && (t - g_last_pkt_us) < 4000000LL);
    if (!online && g_phase_pc != 0) { g_phase_pc = 0; g_lock_cnt = 0; }

    MEMORYSTATUSEX ms = {sizeof(ms)}; GlobalMemoryStatusEx(&ms);
    wchar_t wt[64], wl[64], wp[64], ws[32];
    MultiByteToWideChar(CP_UTF8,0,g_ts,-1,wt,64);
    MultiByteToWideChar(CP_UTF8,0,g_lan,-1,wl,64);
    MultiByteToWideChar(CP_UTF8,0,g_ph,-1,wp,64);
    MultiByteToWideChar(CP_UTF8,0,sl,-1,ws,32);

    const wchar_t *st = !g_bind_ok ? L"ОШИБКА: ЗАКРОЙТЕ СТАРЫЙ ПК v3 (ПОРТ 7777 ЗАНЯТ!)" :
        (online ? ((g_phase_sm==2 || g_phase_pc==2) ? L"ФАЗОВЫЙ ЗАМОК [OK]" : L"КАЛИБРОВКА НУЛЯ...") : L"АВТОНОМНЫЙ ХОД (ПОИСК УЗЛА)");

    swprintf(g_board_txt, 2048,
        L"=======================================================\r\n"
        L" КУБ-КООРДИНАТОР ПК v4 (БЕЗ МИГАНИЯ | TAILSCALE 7777)\r\n"
        L"=======================================================\r\n"
        L" Мой TS IP  : %-15ls (LAN: %ls)\r\n"
        L" Цель Смарт : %-15ls (Порт: 7777 | Пакет: 61Б)\r\n"
        L"-------------------------------------------------------\r\n"
        L" Эпоха ПК: %-8u | %ls\r\n"
        L" Смартфон: %ls (пакетов: %d | RTT: %.1f мс)\r\n"
        L" Сдвиг нуля: %lld мкс | Память ПК: %lu%% (Смарт: %d‰)\r\n"
        L"-------------------------------------------------------\r\n"
        L" [БЕГОВОЙ МАРШРУТ + НЕЙРОМАТРИЦА]\r\n"
        L" Координаты : %.6f, %.6f (±%u м)\r\n"
        L" ДИСТАНЦИЯ  : %d м | Точек на ПК: %d\r\n"
        L" Нейровес матрицы: %d (Смартфон: %d)\r\n"
        L"-------------------------------------------------------\r\n"
        L" Грань ПК [25]: %ls\r\n"
        L"=======================================================",
        wt, wl, wp, g_ep, st,
        online ? L"НА СВЯЗИ [СИНХРОН]" : L"ожидание пакета...", g_rx_cnt, (double)g_rtt_us / 1000.0,
        (long long)g_shift_us, (unsigned long)ms.dwMemoryLoad, g_load_sm,
        g_lat_mk / 1000000.0, g_lon_mk / 1000000.0, (unsigned)g_acc_m,
        (int)g_dist_m, g_pts, g_neuro_pc, g_neuro_sm, ws);
}

static void tick_engine(HWND hw) {
    g_ep++;
    step_neuro_cube();

    if (g_sock != INVALID_SOCKET) {
        uint8_t rx[128]; struct sockaddr_in fr; int fl = sizeof(fr);
        while (1) {
            fl = sizeof(fr);
            int n = recvfrom(g_sock, (char*)rx, sizeof(rx), 0, (struct sockaddr*)&fr, &fl);
            if (n <= 0) break;
            if (n == PACKET_SIZE) {
                char *sip = inet_ntoa(fr.sin_addr);
                if (sip && strcmp(sip, g_ts) != 0 && strcmp(sip, "127.0.0.1") != 0) {
                    strncpy(g_ph, sip, 63);
                    parse_sm_pkt(rx, now_us());
                    send_pc_pkt(&fr);
                }
            }
        }
        unsigned long ipb = inet_addr(g_ph);
        if (ipb != INADDR_NONE) {
            struct sockaddr_in ds = {0};
            ds.sin_family = AF_INET; ds.sin_addr.s_addr = ipb; ds.sin_port = htons(PORT_KUB);
            send_pc_pkt(&ds);
        }
    }
    if (g_ep % 2 == 0) {
        build_text();
        RECT rc = {0, 62, 660, 500};
        InvalidateRect(hw, &rc, FALSE);
    }
}

LRESULT CALLBACK WndProc(HWND hw, UINT m, WPARAM wp, LPARAM lp) {
    if (m == WM_CREATE) {
        hBrBg = CreateSolidBrush(RGB(12, 15, 18));
        hBrEdit = CreateSolidBrush(RGB(22, 27, 33));
        hFm = CreateFontW(18,0,0,0,FW_SEMIBOLD,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,FIXED_PITCH,L"Consolas");
        hFu = CreateFontW(15,0,0,0,FW_BOLD,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Segoe UI");
        hEd = CreateWindowExW(WS_EX_CLIENTEDGE,L"EDIT",L"100.67.82.51",WS_CHILD|WS_VISIBLE|ES_AUTOHSCROLL,16,15,180,34,hw,(HMENU)101,0,0);
        HWND b1 = CreateWindowW(L"BUTTON",L"IP СМАРТФОНА",WS_CHILD|WS_VISIBLE,206,15,150,34,hw,(HMENU)102,0,0);
        HWND b2 = CreateWindowW(L"BUTTON",L"СБРОС",WS_CHILD|WS_VISIBLE,366,15,110,34,hw,(HMENU)103,0,0);
        HWND b3 = CreateWindowW(L"BUTTON",L"GPX ФАЙЛ",WS_CHILD|WS_VISIBLE,486,15,125,34,hw,(HMENU)104,0,0);
        SendMessageW(hEd,WM_SETFONT,(WPARAM)hFm,1);
        SendMessageW(b1,WM_SETFONT,(WPARAM)hFu,1); SendMessageW(b2,WM_SETFONT,(WPARAM)hFu,1); SendMessageW(b3,WM_SETFONT,(WPARAM)hFu,1);
        build_text();
        SetTimer(hw, 1, 50, 0);
        return 0;
    }
    if (m == WM_COMMAND) {
        if (LOWORD(wp)==102) { char t[64]={0}; GetWindowTextA(hEd,t,63); if(strlen(t)>=7) strncpy(g_ph,t,63); }
        if (LOWORD(wp)==103) { g_pts=0; g_dist_m=0; g_rx_cnt=0; g_lock_cnt=0; }
        if (LOWORD(wp)==104) save_gpx(hw);
        build_text(); InvalidateRect(hw, NULL, FALSE); return 0;
    }
    if (m == WM_TIMER) { tick_engine(hw); return 0; }
    if (m == WM_CTLCOLOREDIT) {
        SetTextColor((HDC)wp, RGB(46, 235, 115)); SetBkColor((HDC)wp, RGB(22, 27, 33)); return (LRESULT)hBrEdit;
    }
    if (m == WM_ERASEBKGND) return 1;
    if (m == WM_PAINT) {
        PAINTSTRUCT ps; HDC hdc = BeginPaint(hw, &ps);
        RECT rc; GetClientRect(hw, &rc);
        HDC memDC = CreateCompatibleDC(hdc);
        HBITMAP memBM = CreateCompatibleBitmap(hdc, rc.right, rc.bottom);
        HBITMAP oldBM = (HBITMAP)SelectObject(memDC, memBM);

        FillRect(memDC, &rc, hBrBg);
        SelectObject(memDC, hFm);
        SetBkMode(memDC, TRANSPARENT);
        SetTextColor(memDC, RGB(46, 235, 115));
        RECT tr = {16, 66, rc.right - 16, rc.bottom - 12};
        DrawTextW(memDC, g_board_txt, -1, &tr, DT_LEFT | DT_TOP | DT_NOPREFIX);

        BitBlt(hdc, 0, 62, rc.right, rc.bottom - 62, memDC, 0, 62, SRCCOPY);
        HDC topDC = memDC;
        BitBlt(hdc, 0, 0, rc.right, 62, topDC, 0, 0, SRCCOPY);

        SelectObject(memDC, oldBM);
        DeleteObject(memBM);
        DeleteDC(memDC);
        EndPaint(hw, &ps);
        InvalidateRect(hEd, NULL, FALSE);
        return 0;
    }
    if (m == WM_DESTROY) { save_gpx(0); if(g_sock!=INVALID_SOCKET) closesocket(g_sock); PostQuitMessage(0); return 0; }
    return DefWindowProcW(hw, m, wp, lp);
}

int WINAPI WinMain(HINSTANCE hI, HINSTANCE hP, LPSTR cmd, int sh) {
    LARGE_INTEGER fq, st; QueryPerformanceFrequency(&fq); QueryPerformanceCounter(&st);
    g_qpc_freq = fq.QuadPart; g_qpc_start = st.QuadPart;

    WSADATA w; WSAStartup(MAKEWORD(2,2), &w); find_ips();
    for (int y=0; y<25; y++) for (int x=0; x<25; x++) { g_plita[y][x] = (y+x)%5; g_neuro[y][x] = 1; }
    add_pt(55486579, 37296233);

    g_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_sock != INVALID_SOCKET) {
        BOOL reuse = TRUE; setsockopt(g_sock, SOL_SOCKET, SO_REUSEADDR, (const char*)&reuse, sizeof(reuse));
        u_long nb = 1; ioctlsocket(g_sock, FIONBIO, &nb);
        struct sockaddr_in lc = {0}; lc.sin_family = AF_INET; lc.sin_addr.s_addr = INADDR_ANY; lc.sin_port = htons(PORT_KUB);
        if (bind(g_sock, (struct sockaddr*)&lc, sizeof(lc)) == 0) g_bind_ok = 1;
    }

    WNDCLASSW wc = {0}; wc.lpfnWndProc = WndProc; wc.hInstance = hI; wc.hCursor = LoadCursor(0, IDC_ARROW); wc.lpszClassName = L"KubPcNoFlickerV4";
    RegisterClassW(&wc);
    CreateWindowExW(WS_EX_COMPOSITED, L"KubPcNoFlickerV4", L"КУБ-КООРДИНАТОР ПК v4 (Без мигания | Tailscale)",
        WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX | WS_VISIBLE, 120, 120, 645, 485, 0, 0, hI, 0);

    MSG mg; while (GetMessageW(&mg, 0, 0, 0)) { TranslateMessage(&mg); DispatchMessageW(&mg); }
    WSACleanup(); return 0;
}
