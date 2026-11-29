#define __USE_MINGW_ANSI_STDIO 1
#define _WIN32_WINNT 0x0601
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define PORTS_N 18
static const uint16_t PORTS[PORTS_N] = {5555,5556,7777,7778,8888,9999,15625,2525,4444,5000,5005,6666,9000,25000,44444,45678,50005,54321};
typedef struct { double lat, lon; } Pt;
static Pt g_trk[20000];
static int g_pts=0, g_npc=1, g_nph=0, g_rx=0;
static double g_dist=0, g_lat=55.487947, g_lon=37.294501, g_acc=100;
static uint8_t g_cube[15625];
static uint32_t g_ep=0;
static char g_ts[64]="100.83.40.39", g_lan[64]="0.0.0.0", g_ph[64]="100.67.82.51";
static uint16_t g_lport=0;
static DWORD g_last_rx=0;
static SOCKET g_sk[PORTS_N];
static HWND hEd, hBd;
static HBRUSH hBr;
static HFONT hFm, hFu;

static double dist_m(double a1, double o1, double a2, double o2) {
    double p = 3.141592653589793 / 180.0, da=(a2-a1)*p, do_=(o2-o1)*p;
    double a = sin(da/2)*sin(da/2) + cos(a1*p)*cos(a2*p)*sin(do_/2)*sin(do_/2);
    return 12742000.0 * atan2(sqrt(a), sqrt(1.0-a));
}

static void add_pt(double la, double lo) {
    if (la < 10 || la > 85 || lo < 10 || lo > 180) return;
    if (g_pts > 0) {
        double d = dist_m(g_trk[g_pts-1].lat, g_trk[g_pts-1].lon, la, lo);
        if (d >= 1.5 && d < 500.0) {
            g_dist += d;
            if (g_pts < 19999) g_trk[g_pts++] = (Pt){la, lo};
            g_npc++;
        }
    } else g_trk[g_pts++] = (Pt){la, lo};
    g_lat = la; g_lon = lo;
}

static void save_gpx(HWND hw) {
    FILE *f = fopen("kub_route_v4.gpx", "w");
    if (!f) return;
    fprintf(f, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\"><trk><trkseg>\n");
    for (int i=0; i<g_pts; i++) fprintf(f, "<trkpt lat=\"%.6f\" lon=\"%.6f\"/>\n", g_trk[i].lat, g_trk[i].lon);
    fprintf(f, "</trkseg></trk></gpx>\n");
    fclose(f);
    if (hw) MessageBoxW(hw, L"Маршрут сохранён в kub_route_v4.gpx!", L"КУБ v4", MB_OK);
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
static void parse_pkt(const uint8_t *b, int n) {
    char t[512]; int c = n < 511 ? n : 511;
    memcpy(t, b, c); t[c] = 0;
    int ok = 0; double v1=0, v2=0;
    for (int i=0; i < c-4; i++) {
        if (t[i]>='1' && t[i]<='8' && t[i+2]=='.') {
            if (sscanf(&t[i],"%lf,%lf",&v1,&v2)==2 || sscanf(&t[i],"%lf %lf",&v1,&v2)==2 || sscanf(&t[i],"%lf|%lf",&v1,&v2)==2)
                if (v1>30 && v1<80 && v2>15 && v2<180) { ok=1; break; }
        }
    }
    if (!ok && n >= 16) for (int o=0; o <= n-16; o+=4) {
        memcpy(&v1, b+o, 8); memcpy(&v2, b+o+8, 8);
        if (isfinite(v1) && isfinite(v2) && v1>40 && v1<75 && v2>20 && v2<170) { ok=1; break; }
    }
    if (ok) { add_pt(v1, v2); g_acc = 4.0; }
    g_nph++; if (g_ep % 4 == 0) g_npc++;
}

static void tick_all(void) {
    for (int s=0; s<8; s++) {
        g_ep++;
        uint32_t x = (g_ep * 2654435761u) % 15625;
        g_cube[x] = (uint8_t)((g_cube[x] + g_cube[(x+15624)%15625] + g_cube[(x+1)%15625] + 1) % 7);
    }
    uint8_t rx[1024]; struct sockaddr_in fr; int fl = sizeof(fr);
    for (int i=0; i<PORTS_N; i++) {
        if (g_sk[i] == INVALID_SOCKET) continue;
        while (1) {
            fl = sizeof(fr);
            int n = recvfrom(g_sk[i], (char*)rx, sizeof(rx), 0, (struct sockaddr*)&fr, &fl);
            if (n <= 0) break;
            char *sip = inet_ntoa(fr.sin_addr);
            if (!sip || !strcmp(sip, g_ts) || !strcmp(sip, g_lan) || !strcmp(sip, "127.0.0.1")) continue;
            strncpy(g_ph, sip, 63); g_lport = ntohs(fr.sin_port);
            g_last_rx = GetTickCount(); g_rx++;
            parse_pkt(rx, n);
            char rp[256]; int rl = snprintf(rp, 256, "KUB4|PC|%s|%u|%d|%.6f,%.6f", g_ts, g_ep, g_npc, g_lat, g_lon);
            sendto(g_sk[i], rp, rl, 0, (struct sockaddr*)&fr, fl);
        }
    }
    static int dv = 0;
    if (++dv >= 5 && strlen(g_ph) >= 7) {
        dv = 0; unsigned long ipb = inet_addr(g_ph);
        if (ipb != INADDR_NONE) {
            char pr[256]; int pl = snprintf(pr, 256, "KUB4|PC|%s|%u|%d|%.6f,%.6f", g_ts, g_ep, g_npc, g_lat, g_lon);
            for (int i=0; i<PORTS_N; i++) {
                if (g_sk[i] == INVALID_SOCKET) continue;
                struct sockaddr_in ds = {0}; ds.sin_family = AF_INET; ds.sin_addr.s_addr = ipb; ds.sin_port = htons(PORTS[i]);
                sendto(g_sk[i], pr, pl, 0, (struct sockaddr*)&ds, sizeof(ds));
            }
            if (g_lport && g_sk[0] != INVALID_SOCKET) {
                struct sockaddr_in ds = {0}; ds.sin_family = AF_INET; ds.sin_addr.s_addr = ipb; ds.sin_port = htons(g_lport);
                sendto(g_sk[0], pr, pl, 0, (struct sockaddr*)&ds, sizeof(ds));
            }
        }
    }
}

static void draw_board(void) {
    char sl[26]; for (int i=0; i<25; i++) sl[i] = (g_cube[15600+i]&1) ? '#' : '+'; sl[25]=0;
    int ok = (g_last_rx != 0 && (GetTickCount() - g_last_rx) < 5000);
    MEMORYSTATUSEX ms = {sizeof(ms)}; GlobalMemoryStatusEx(&ms);
    wchar_t wb[2048], wt[64], wl[64], wp[64], ws[32];
    MultiByteToWideChar(CP_UTF8,0,g_ts,-1,wt,64); MultiByteToWideChar(CP_UTF8,0,g_lan,-1,wl,64);
    MultiByteToWideChar(CP_UTF8,0,g_ph,-1,wp,64); MultiByteToWideChar(CP_UTF8,0,sl,-1,ws,32);
    swprintf(wb, 2048,
        L"====================================================\r\n"
        L" КУБ-КООРДИНАТОР ПК v4 (ОКНО WINDOWS + TAILSCALE)\r\n"
        L"====================================================\r\n"
        L" Мой TS IP  : %ls   (LAN: %ls)\r\n"
        L" Цель Смарт : %ls   (порт: %u)\r\n"
        L"----------------------------------------------------\r\n"
        L" Эпоха: %-8u | %ls\r\n"
        L" Связь со смартфоном: %ls (пакетов: %d)\r\n"
        L" Загрузка памяти ПК : %lu%%\r\n"
        L"----------------------------------------------------\r\n"
        L" [БЕГОВОЙ КОНТУР + НЕЙРОМАТРИЦА]\r\n"
        L" Координаты : %.6f, %.6f (±%.0f м)\r\n"
        L" ДИСТАНЦИЯ  : %.1f м | Точек GPX: %d\r\n"
        L" Нейровес   : %d (Смартфон: %d)\r\n"
        L"----------------------------------------------------\r\n"
        L" Грань Z=25 : %ls\r\n"
        L"====================================================",
        wt, wl, wp, (unsigned)(g_lport ? g_lport : 5555), g_ep,
        ok ? L"ФАЗОВЫЙ ЗАМОК (СИНХРОН)" : L"АКТИВНЫЙ ПОИСК СМАРТФОНА",
        ok ? L"СЦЕПЛЕНО [OK]" : L"пробой UDP...", g_rx, (unsigned long)ms.dwMemoryLoad,
        g_lat, g_lon, g_acc, g_dist, g_pts, g_npc, g_nph, ws);
    SetWindowTextW(hBd, wb);
}

LRESULT CALLBACK WndProc(HWND hw, UINT m, WPARAM wp, LPARAM lp) {
    if (m == WM_CREATE) {
        hBr = CreateSolidBrush(RGB(14,17,20));
        hFm = CreateFontW(19,0,0,0,FW_SEMIBOLD,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,FIXED_PITCH,L"Consolas");
        hFu = CreateFontW(16,0,0,0,FW_BOLD,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Segoe UI");
        hEd = CreateWindowExW(WS_EX_CLIENTEDGE,L"EDIT",L"100.67.82.51",WS_CHILD|WS_VISIBLE|ES_AUTOHSCROLL,16,16,175,36,hw,(HMENU)101,0,0);
        HWND b1 = CreateWindowW(L"BUTTON",L"IP СМАРТФОНА",WS_CHILD|WS_VISIBLE,202,16,145,36,hw,(HMENU)102,0,0);
        HWND b2 = CreateWindowW(L"BUTTON",L"СБРОС",WS_CHILD|WS_VISIBLE,357,16,105,36,hw,(HMENU)103,0,0);
        HWND b3 = CreateWindowW(L"BUTTON",L"GPX ФАЙЛ",WS_CHILD|WS_VISIBLE,472,16,115,36,hw,(HMENU)104,0,0);
        hBd = CreateWindowW(L"STATIC",L"",WS_CHILD|WS_VISIBLE,16,68,580,390,hw,0,0,0);
        SendMessageW(hEd,WM_SETFONT,(WPARAM)hFm,1); SendMessageW(hBd,WM_SETFONT,(WPARAM)hFm,1);
        SendMessageW(b1,WM_SETFONT,(WPARAM)hFu,1); SendMessageW(b2,WM_SETFONT,(WPARAM)hFu,1); SendMessageW(b3,WM_SETFONT,(WPARAM)hFu,1);
        SetTimer(hw, 1, 100, 0); draw_board(); return 0;
    }
    if (m == WM_COMMAND) {
        if (LOWORD(wp)==102) { char t[64]={0}; GetWindowTextA(hEd,t,63); if(strlen(t)>=7) strncpy(g_ph,t,63); }
        if (LOWORD(wp)==103) { g_pts=0; g_dist=0; g_rx=0; g_npc=1; g_nph=0; }
        if (LOWORD(wp)==104) save_gpx(hw);
        draw_board(); return 0;
    }
    if (m == WM_TIMER) { tick_all(); draw_board(); return 0; }
    if (m == WM_CTLCOLORSTATIC || m == WM_CTLCOLOREDIT) {
        SetTextColor((HDC)wp, RGB(46,235,115)); SetBkColor((HDC)wp, RGB(14,17,20)); return (LRESULT)hBr;
    }
    if (m == WM_ERASEBKGND) { RECT r; GetClientRect(hw,&r); FillRect((HDC)wp,&r,hBr); return 1; }
    if (m == WM_DESTROY) { save_gpx(0); PostQuitMessage(0); return 0; }
    return DefWindowProcW(hw, m, wp, lp);
}

int WINAPI WinMain(HINSTANCE hI, HINSTANCE hP, LPSTR cmd, int sh) {
    WSADATA w; WSAStartup(MAKEWORD(2,2), &w); find_ips();
    for (int i=0; i<15625; i++) g_cube[i] = (uint8_t)(i % 5);
    add_pt(55.486579, 37.296233);
    for (int i=0; i<PORTS_N; i++) {
        g_sk[i] = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (g_sk[i] != INVALID_SOCKET) {
            u_long nb=1; ioctlsocket(g_sk[i], FIONBIO, &nb);
            struct sockaddr_in lc={0}; lc.sin_family=AF_INET; lc.sin_addr.s_addr=INADDR_ANY; lc.sin_port=htons(PORTS[i]);
            bind(g_sk[i], (struct sockaddr*)&lc, sizeof(lc));
        }
    }
    WNDCLASSW wc={0}; wc.lpfnWndProc=WndProc; wc.hInstance=hI; wc.hCursor=LoadCursor(0,IDC_ARROW); wc.lpszClassName=L"KubV4";
    RegisterClassW(&wc);
    CreateWindowExW(0,L"KubV4",L"КУБ-КООРДИНАТОР ПК v4 (Приложение Windows)",WS_OVERLAPPED|WS_CAPTION|WS_SYSMENU|WS_MINIMIZEBOX|WS_VISIBLE,100,100,620,500,0,0,hI,0);
    MSG mg; while (GetMessageW(&mg,0,0,0)) { TranslateMessage(&mg); DispatchMessageW(&mg); }
    WSACleanup(); return 0;
}
